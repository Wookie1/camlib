//! A program run again for the next part.
//!
//! A mill's finds the axes where the last run left them, with the last
//! run's last tool in the spindle and a new blank on the table. Its first
//! blocks name X and Y at the height the tool stands at (`first_descent`), so
//! the first tool goes level from there to the start: through the blank or a
//! clamp where the last run ended low. That way is no move of the plan. It is
//! followed here, from the program's own words, and held to the next blank,
//! the declared fixtures and the avoid areas with the tool and its holder.
//!
//! [`Opening`] keeps the program's opening blocks: what each names, until
//! every axis has been named or a cut begins. From there on the second run is
//! the first, which the checks of every move have been over. The way itself
//! is worked out from where the last run ends:
//!
//! - with a declared machine (`Machine.crash_model`) by its check
//!   (`machine::Session`), in machine axes: with the program end and tool
//!   change routes, the rapid mode and every body of the machine;
//! - without one here ([`Unmodelled`]), in work coordinates. What M30 moves
//!   and whether rapids run straight is then not known (they are taken as
//!   lines, as by every check without a model), so what is found is part of
//!   the `unchecked_machine` report and accepted with it.
//!
//! A lathe's first tool is checked by its planner (`TurningJob::run_again`)
//! against the next bar, the part and the chuck. A declared machine follows
//! the lathe's program too, for its own bodies: the turret with its other
//! tools, the tailstock and what else stands there.
//! A beam table is exempt: its head runs above the sheet between cuts, at a
//! height that is its controller's, and finds the sheet anew at every pierce.
use crate::{
    limits::AvoidArea,
    motion::{AxisLaw, Curve, Event, Motion, MoveKind, Plane, Vec3, WorkFrame},
    planar::{ConstructionOptions, PreparedRegion},
    post::{AxisMove, Checked, Line, RotaryWay, RotaryWays},
    stock::{CancelSignal, HeightBounds, Stock},
    stream::{StreamManifest, StreamProducer, ToolChangePose},
    tool::{CutterShape, PreparedAssembly},
    verification::{Part, Prism, Representation, Scene, Status, ToolPart},
};
use serde_json::{Value, json};

/// Numeric safety: two positions are one.
const SAME_MM: f64 = 1e-6;
/// Numeric safety: what is closer than this touches.
const TOUCH_MM: f64 = 1e-6;
/// How deep a certain contact is, at least.
const DEEP_MM: f64 = 1e-4;
/// The smallest piece of a way that is looked at.
const FINE_MM: f64 = 0.005;
/// Work limit of one obstacle on one way.
const MAX_PIECES: usize = 20_000;
/// A machine position written in the program is where the plan has the tool,
/// up to the last digit of its word (two decimals at least, `Machine`).
const WORD_MM: f64 = 0.01;

/// The kind and the route of what is found on a second run.
pub(crate) const KIND: &str = "second_run";

pub(crate) fn near(a: Vec3, b: Vec3) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() <= SAME_MM)
}

/// Where a block that names the axes `named` takes a machine that stands at
/// `from`, when it took the first run to `to`: along those axes' `ways`.
pub(crate) fn go(from: Vec3, to: Vec3, named: [bool; 3], ways: &[Vec3; 3]) -> Vec3 {
    if named == [true; 3] {
        return to;
    }
    let by: Vec3 = std::array::from_fn(|k| to[k] - from[k]);
    let mut at = from;
    for (way, _) in ways.iter().zip(named).filter(|(_, named)| *named) {
        let along: f64 = (0..3).map(|k| way[k] * by[k]).sum();
        for (v, w) in at.iter_mut().zip(way) {
            *v += along * w;
        }
    }
    at
}

/// Where words that name rotary joints take them from `now`, when they took the
/// first run to `then`: by the way the control turns each. Two places where it
/// is half a turn off and the control may go either way. A place may be whole
/// turns from `then`, which is the same angle of the machine.
pub(crate) fn landings(now: [f64; 2], then: [Option<f64>; 2], ways: &RotaryWays) -> Vec<[f64; 2]> {
    use std::f64::consts::{PI, TAU};
    // Numeric safety: two joints stand at one angle.
    const SAME_RAD: f64 = 1e-9;
    // How near half a turn a control's own rounding may decide the way: a
    // word's last digit (0.001 degrees).
    const HALF_RAD: f64 = 2e-5;
    let mut out = vec![now];
    for (k, (to, way)) in then.into_iter().zip(ways).enumerate() {
        let Some(to) = to else { continue };
        let on = (to - now[k]).rem_euclid(TAU);
        let there = on <= SAME_RAD || TAU - on <= SAME_RAD;
        let ends = match way.unwrap_or(RotaryWay::To) {
            RotaryWay::To => vec![to],
            _ if there => vec![now[k]],
            RotaryWay::Up => vec![now[k] + on],
            RotaryWay::Down => vec![now[k] + on - TAU],
            RotaryWay::Shortest if (on - PI).abs() <= HALF_RAD => {
                vec![now[k] + on, now[k] + on - TAU]
            }
            RotaryWay::Shortest if on > PI => vec![now[k] + on - TAU],
            RotaryWay::Shortest => vec![now[k] + on],
        };
        out = (out.iter())
            .flat_map(|at| {
                ends.iter().map(move |end| {
                    let mut at = *at;
                    at[k] = *end;
                    at
                })
            })
            .collect();
    }
    out
}

/// One opening block, as the first run ran it.
#[derive(Clone, Debug)]
pub(crate) struct Way {
    /// The axes it names; the others stay where they are.
    pub named: [bool; 3],
    /// Where the first run's tip was after it.
    pub to: Vec3,
    /// A feed, whose axes run together whatever the rapids do.
    pub straight: bool,
    /// It goes down in a canned cycle that returns to the height it began at.
    pub keeps_level: bool,
    /// The rotary joints it names, and where the first run's were after it,
    /// where it turned one.
    pub joints: [bool; 2],
    pub turned: Option<[f64; 2]>,
    /// Which way the control turns those it names.
    pub ways: RotaryWays,
    /// The machine positions it names (G53), which no work offset has a part
    /// in.
    pub placed: [Option<f64>; 3],
    /// Whether the control turns the work offset with the table as it reads
    /// the block (`Checked::offset_turns`); none where that is not known.
    pub offset_turns: Option<bool>,
}

/// A program's opening blocks and where it ends, read from its checked
/// blocks as they come.
#[derive(Clone, Debug)]
pub struct Opening {
    letters: [u8; 3],
    /// The rotary joints' letters, in their declared order.
    joints: Vec<u8>,
    comments: bool,
    /// What a unit of the program's words is in mm.
    unit: f64,
    /// The codes of a feed, of any straight move, and of the canned cycles'
    /// return to the height they began at.
    feeds: Vec<String>,
    straight: Vec<String>,
    initial: Vec<String>,
    /// Moves to machine positions before there is a tool, each with the axes
    /// its blocks name alone, and which way they turn those that are rotary.
    pub(crate) axes: Vec<(AxisMove, RotaryWays)>,
    first: Option<(String, Vec3)>,
    pub(crate) ways: Vec<Way>,
    /// A turning run, which moves X and Z.
    turning: bool,
    named: [bool; 3],
    /// The tool went down in a cut before every axis was named.
    pub(crate) cut_down: bool,
    settled: bool,
    at: Vec3,
    stood: Option<f64>,
    /// The X and Y of a canned cycle's block, for its first move.
    cycle: Option<[bool; 3]>,
    returns: bool,
    end: Option<(Vec3, String)>,
    /// The machine Z a block of the program itself (G53) sends the spindle to
    /// before its first tool change, and after its last move. Its decoder
    /// reads it as no move of the plan. (With rotary joints a G53 is one.)
    pub(crate) raised: Option<f64>,
    pub(crate) parked: Option<f64>,
}

impl Opening {
    /// None where there is nothing to follow: a beam table, or a definition
    /// that does not say how its blocks name an axis.
    pub fn new(definition: &Value, manifest: &StreamManifest) -> Option<Self> {
        let machine = definition.get("machine")?;
        let dialect = machine.get("dialect")?;
        let beam =
            (manifest.tools.iter()).any(|t| matches!(t.cutter.shape, CutterShape::Beam { .. }));
        if beam {
            return None;
        }
        let turning = manifest.turning.is_some();
        let axes = dialect.get("axes")?.as_array()?;
        let letter = |i: usize| -> Option<u8> {
            let name = axes.get(i)?.as_str()?.as_bytes();
            (name.len() == 1).then(|| name[0].to_ascii_uppercase())
        };
        let commands = dialect.get("commands").and_then(Value::as_array);
        let codes = |effects: &[&str]| -> Vec<String> {
            (commands.into_iter().flatten())
                .filter(|c| {
                    let effect = c.get("effect").and_then(Value::as_str);
                    effect.is_some_and(|e| effects.contains(&e))
                })
                .filter_map(|c| Some(c.get("code")?.as_str()?.to_ascii_uppercase()))
                .collect()
        };
        let joints = (machine.get("kinematics"))
            .and_then(|k| k.get("joints")?.as_array())
            .into_iter()
            .flatten()
            .filter_map(|j| j.get("word")?.as_str()?.bytes().next())
            .collect();
        Some(Self {
            letters: [letter(0)?, letter(1)?, letter(2)?],
            joints,
            comments: dialect.get("parentheses_comments") == Some(&Value::Bool(true)),
            unit: match machine.get("output_units").and_then(Value::as_str) {
                Some("inch") => 25.4,
                _ => 1.,
            },
            feeds: codes(&["linear"]),
            straight: codes(&["rapid", "linear"]),
            initial: codes(&["cycle_return_initial"]),
            axes: vec![],
            first: None,
            ways: vec![],
            turning,
            // A turning move has no Y to name.
            named: [false, turning, false],
            cut_down: false,
            settled: false,
            at: manifest.initial_position_mm,
            stood: None,
            cycle: None,
            returns: false,
            end: None,
            raised: None,
            parked: None,
        })
    }
    /// The program's first tool, and where its change leaves the tip on the
    /// first run.
    pub(crate) fn first(&self) -> Option<(String, Vec3)> {
        self.first.clone()
    }
    /// Whether the program names X and Y before it first goes down: a second
    /// run then goes over at the height the last one ended at. If not, it
    /// goes down where that one ended, and across from there.
    pub(crate) fn goes_over_first(&self) -> bool {
        let mut height = self.first.as_ref().map_or(f64::INFINITY, |(_, tip)| tip[2]);
        let mut named = [false; 2];
        for way in &self.ways {
            if named == [true; 2] {
                break;
            }
            if way.to[2] < height - SAME_MM {
                return false;
            }
            height = way.to[2];
            named = [named[0] || way.named[0], named[1] || way.named[1]];
        }
        named == [true; 2]
    }
    /// Where the first run's tip was once X and Y were both named: a run that
    /// ends over it has no way over the work to go.
    pub(crate) fn goes_to(&self) -> Option<Vec3> {
        let mut named = [false; 2];
        let there = |way: &&Way| {
            named = [named[0] || way.named[0], named[1] || way.named[1]];
            named == [true; 2]
        };
        self.ways.iter().find(there).map(|way| way.to)
    }
    /// Whether the opening is known: only where the program ends is still
    /// to come.
    pub fn settled(&self) -> bool {
        self.settled
    }
    /// The program goes on in another setup, in coordinates of its own.
    pub(crate) fn settle(&mut self) {
        self.settled = true;
    }

    /// A block's words, without its comments.
    fn words(&self, text: &str) -> String {
        let mut depth = 0usize;
        let mut words = String::new();
        for c in text.split(';').next().unwrap_or("").chars() {
            match c {
                '(' if self.comments => depth += 1,
                ')' if self.comments => depth = depth.saturating_sub(1),
                c if depth == 0 => words.push(c.to_ascii_uppercase()),
                _ => {}
            }
        }
        words
    }
    /// Whether a block sends the axis `letter` to a position: the letter with
    /// a value. A letter in the name of something else (the Y of `CYCLE81`,
    /// the A of `A3=`) names none, nor does a block the decoder read as
    /// moving no axis.
    fn sends(&self, line: &Line, letter: u8) -> bool {
        if line.holds_axes {
            return false;
        }
        let words = self.words(&line.text);
        let bytes = words.as_bytes();
        (0..bytes.len()).any(|i| {
            let inside = i > 0 && bytes[i - 1].is_ascii_alphabetic();
            let rest = &bytes[i + 1..];
            let digits = rest.iter().take_while(|c| c.is_ascii_digit()).count();
            let value = match rest.get(digits) {
                Some(b'=') => digits == 0,
                Some(b'+' | b'-' | b'.' | b'[' | b'#') => true,
                _ => digits > 0,
            };
            bytes[i] == letter && !inside && value
        })
    }
    fn names(&self, line: &Line) -> [bool; 3] {
        self.letters.map(|letter| self.sends(line, letter))
    }
    fn turns(&self, line: &Line) -> [bool; 2] {
        std::array::from_fn(|k| (self.joints.get(k)).is_some_and(|l| self.sends(line, *l)))
    }
    /// The machine Z a G53 block sends the spindle to, on a machine without
    /// rotary joints.
    fn machine_z(&self, line: &Line) -> Option<f64> {
        if line.holds_axes || !self.joints.is_empty() {
            return None;
        }
        let words = self.words(&line.text);
        if !words.split_whitespace().any(|w| w == "G53") {
            return None;
        }
        let z = char::from(self.letters[2]);
        let value = words.split_whitespace().find_map(|w| w.strip_prefix(z))?;
        value.parse::<f64>().ok().map(|v| v * self.unit)
    }
    /// Blocks outside the plan's moves that send the spindle to a machine Z.
    fn stand(&mut self, lines: &[Line]) {
        let raised: Vec<f64> = lines
            .iter()
            .filter_map(|line| self.machine_z(line))
            .collect();
        for z in raised {
            if self.first.is_none() {
                self.raised = Some(z);
            } else {
                self.parked = Some(z);
            }
        }
    }
    fn has(&self, line: &Line, codes: &[String]) -> bool {
        let words = self.words(&line.text);
        words
            .split_whitespace()
            .any(|w| codes.iter().any(|c| c == w))
    }
    fn push(&mut self, way: Way) {
        if self.settled || way.named == [false; 3] && way.joints == [false; 2] {
            return;
        }
        for (all, named) in self.named.iter_mut().zip(way.named) {
            *all |= named;
        }
        self.settled = self.named == [true; 3];
        self.ways.push(way);
    }
    /// Blocks that name axes where the program already is, read with the
    /// work offset turned as `offset_turns` says.
    fn name(&mut self, lines: &[Line], offset_turns: Option<bool>) {
        if self.settled || self.first.is_none() {
            return;
        }
        for line in lines {
            if self.machine_z(line).is_some() {
                continue;
            }
            let way = Way {
                named: self.names(line),
                to: self.at,
                straight: self.has(line, &self.feeds),
                keeps_level: false,
                joints: self.turns(line),
                turned: None,
                ways: Default::default(),
                placed: [None; 3],
                offset_turns,
            };
            self.push(way);
        }
    }

    /// The next checked records of the program and the blocks they came from.
    /// Once `settled`, what is between here and the program's last move or
    /// tool change need not be given.
    pub fn take(&mut self, lines: &[Line], checked: &[Checked]) {
        let mut next = 0;
        for check in checked {
            let [start, end] = check.line_interval;
            let mut own: &[Line] = &[];
            if check.cycle_event_index.is_none() && start <= end {
                let rest = &lines[next..];
                let from = next + rest.iter().take_while(|l| l.number < start).count();
                let to = next + rest.iter().take_while(|l| l.number <= end).count();
                self.stand(&lines[next..from]);
                self.name(&lines[next..from], None);
                own = &lines[from..to];
                next = to;
            }
            self.record(check, own);
        }
        self.stand(&lines[next..]);
        self.name(&lines[next..], None);
    }
    fn record(&mut self, check: &Checked, own: &[Line]) {
        let effects = check.control_effects.as_deref().unwrap_or_default();
        let change = effects.iter().find_map(|e| match e {
            Event::ToolChange {
                tool,
                position_after_mm,
                ..
            } => Some((tool.clone(), *position_after_mm)),
            _ => None,
        });
        if let Some((tool, tip)) = change {
            self.at = tip;
            self.end = Some((tip, tool.clone()));
            if self.first.is_none() {
                self.stand(own);
            }
            self.parked = None;
            if self.first.is_some() {
                self.settled = true;
            } else {
                self.first = Some((tool, tip));
                self.name(own, check.offset_turns);
            }
            return;
        }
        if let Some(to) = &check.axis_move {
            let (mut named, mut turns) = ([false; 3], [false; 2]);
            for line in own {
                let (n, t) = (self.names(line), self.turns(line));
                named = std::array::from_fn(|k| named[k] | n[k]);
                turns = std::array::from_fn(|k| turns[k] | t[k]);
            }
            let ways = check.rotary_ways.unwrap_or_default();
            if self.first.is_none() {
                let go = AxisMove {
                    linear_mm: std::array::from_fn(|k| to.linear_mm[k].filter(|_| named[k])),
                    rotary_rad: std::array::from_fn(|k| to.rotary_rad[k].filter(|_| turns[k])),
                    independent: to.independent,
                };
                self.axes.push((go, ways));
            } else if to.linear_mm == [None; 3] {
                // The joints named where they stood, with the first tool.
                self.push(Way {
                    named,
                    to: self.at,
                    straight: false,
                    keeps_level: false,
                    joints: turns,
                    turned: Some(to.rotary_rad.map(|v| v.unwrap_or(0.))),
                    ways,
                    placed: [None; 3],
                    offset_turns: check.offset_turns,
                });
            }
            return;
        }
        if let Some(motion) = &check.motion {
            self.motion(check, motion, own);
            self.at = motion.curve.end();
            self.end = Some((self.at, motion.tool.clone()));
            self.parked = None;
            return;
        }
        self.stand(own);
        if self.settled {
            // Nothing more to follow but where the program ends.
        } else if check.opens_cycle {
            // Its Z is the hole's: only X and Y are where its first move goes.
            let mut words = [false; 3];
            for line in own {
                let named = self.names(line);
                words = [words[0] | named[0], words[1] | named[1], false];
                self.returns |= self.has(line, &self.initial);
            }
            self.cycle = Some(words);
        } else if effects.iter().any(|e| matches!(e, Event::Probe { .. })) {
            // A probing cycle's blocks are its moves, which come after them:
            // only those that go over first name X and Y before they begin.
            let over = (own.iter())
                .take_while(|l| !self.names(l)[2] && self.has(l, &self.straight))
                .count();
            self.name(&own[..over], check.offset_turns);
        } else {
            self.name(own, check.offset_turns);
        }
    }
    fn motion(&mut self, check: &Checked, motion: &Motion, own: &[Line]) {
        if self.settled || self.first.is_none() {
            return;
        }
        let (start, end) = (motion.curve.start(), motion.curve.end());
        // A move's own block is its last.
        let (mut named, mut joints) = ([false; 3], [false; 2]);
        if let Some((block, before)) = own.split_last() {
            self.name(before, check.offset_turns);
            (named, joints) = (self.names(block), self.turns(block));
        }
        if let Some(words) = self.cycle.take() {
            self.push(Way {
                named: words,
                to: [end[0], end[1], start[2]],
                straight: false,
                keeps_level: false,
                joints: [false; 2],
                turned: None,
                ways: Default::default(),
                placed: [None; 3],
                offset_turns: check.offset_turns,
            });
        }
        let stood = self.stood.map_or(start[2], |z| z.max(start[2]));
        self.stood = Some(stood);
        let turns = match &motion.axis {
            AxisLaw::Fixed => Some(None),
            AxisLaw::Joints { from_rad, to_rad } => Some(Some([*from_rad, *to_rad])),
            _ => None,
        };
        let over = matches!(motion.curve, Curve::Line { .. })
            && matches!(
                motion.kind,
                MoveKind::Rapid | MoveKind::Shift | MoveKind::Retract
            );
        let Some(turns) = turns.filter(|_| over) else {
            let dips = matches!(motion.curve,
                Curve::Arc { plane, .. } | Curve::Helix { plane, .. } if plane != Plane::Xy);
            self.cut_down = !self.settled && (self.turning || dips || end[2] < stood - SAME_MM);
            self.settled = true;
            return;
        };
        let placed = check.machine_mm.unwrap_or_default();
        self.push(Way {
            named: std::array::from_fn(|k| {
                named[k] || (end[k] - start[k]).abs() > 1e-9 || placed[k].is_some()
            }),
            to: end,
            straight: motion.feed_mm_min.is_some(),
            keeps_level: check.cycle_event_index.is_some()
                && self.returns
                && end[2] < start[2] - SAME_MM,
            joints: turns.map_or(joints, |[from, to]| {
                std::array::from_fn(|k| joints[k] || (to[k] - from[k]).abs() > 1e-12)
            }),
            turned: turns.map(|[_, to]| to),
            ways: check.rotary_ways.unwrap_or_default(),
            placed,
            offset_turns: check.offset_turns,
        });
    }
}

/// A stretch of the way, tip positions in the setup's coordinates.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Passage {
    pub from: Vec3,
    pub to: Vec3,
    /// The XY directions of two axes that each run at their own rate: the tip
    /// may be anywhere in the box between the ends along them.
    pub own: Option<[[f64; 2]; 2]>,
    /// How far, in XY and in Z, the tip may be from where it is said to be.
    pub slack: [f64; 2],
}
impl Passage {
    pub fn still(at: Vec3, slack: [f64; 2]) -> Self {
        Self {
            from: at,
            to: at,
            own: None,
            slack,
        }
    }
}

/// What the tool meets, or is not shown to miss.
#[derive(Clone, Debug)]
pub(crate) struct Met {
    /// The body's id: `@stock`, a fixture's, `avoid_area_1`.
    pub id: String,
    pub what: String,
    pub certain: bool,
    pub part: ToolPart,
    pub tip: Vec3,
}

/// A region from `low` to `high`, and the heights it is solid between for
/// certain.
struct Body {
    id: String,
    what: String,
    region: PreparedRegion,
    low: f64,
    high: f64,
    sure: Option<[f64; 2]>,
    /// An avoid area: it keeps the cutter out, whose whole disk counts, and no
    /// other part of the tool, as over the moves of the plan (`limits`). What
    /// the holder has to miss is a fixture.
    avoid: bool,
}
impl Body {
    fn prism(b: &Prism) -> Result<Self, String> {
        let target = b.role == crate::verification::BodyRole::ProtectedTarget;
        Ok(Self {
            id: b.id.clone(),
            what: format!("{} {}", if target { "the part" } else { "fixture" }, b.id),
            region: b.footprint.prepare(ConstructionOptions::default())?,
            low: b.z_min_mm - b.z_error_mm,
            high: b.z_max_mm + b.z_error_mm,
            sure: (b.representation == Representation::SolidPrism)
                .then_some([b.z_min_mm + b.z_error_mm, b.z_max_mm - b.z_error_mm]),
            avoid: false,
        })
    }
}

/// The declared fixtures and avoid areas round the work.
#[derive(Default)]
pub(crate) struct Around(Vec<Body>);

enum Look {
    Clear,
    Near(ToolPart),
    Hit(ToolPart),
}
/// A piece of a way: its middle, how far XY is from there at most, and its
/// lowest and highest tip.
struct Piece {
    tip: Vec3,
    half: f64,
    low: f64,
    high: f64,
}

/// The first of a way's pieces that touches something, as `look` sees one:
/// its tip, the tool's part, and whether the tool certainly passes there.
fn search(
    way: &Passage,
    cancel: &impl CancelSignal,
    mut look: impl FnMut(&Piece) -> Result<Look, String>,
) -> Result<Option<(Vec3, ToolPart, bool)>, String> {
    let (a, b) = (way.from, way.to);
    let by: Vec3 = std::array::from_fn(|k| b[k] - a[k]);
    let legs = way.own.map(|axes| {
        axes.map(|e| {
            let along = by[0] * e[0] + by[1] * e[1];
            [along * e[0], along * e[1]]
        })
    });
    // One axis alone runs a line.
    let legs = legs.filter(|[e, f]| {
        let moves = [e[0].hypot(e[1]), f[0].hypot(f[1]), by[2].abs()];
        moves.iter().filter(|v| **v > SAME_MM).count() > 1
    });
    let mut near = None;
    let mut pieces = 0usize;
    let mut open = vec![([0., 1.], [0., 1.])];
    while let Some((u, v)) = open.pop() {
        if cancel.is_cancelled() {
            return Err("the check of a second run was cancelled".into());
        }
        let ([mu, mv], [hu, hv]) = (
            [u, v].map(|s: [f64; 2]| (s[0] + s[1]) / 2.),
            [u, v].map(|s: [f64; 2]| (s[1] - s[0]) / 2.),
        );
        let (piece, longer) = match legs {
            None => {
                let z = a[2] + by[2] * mu;
                let dz = by[2].abs() * hu;
                let piece = Piece {
                    tip: [a[0] + by[0] * mu, a[1] + by[1] * mu, z],
                    half: by[0].hypot(by[1]) * hu,
                    low: z - dz,
                    high: z + dz,
                };
                (piece, true)
            }
            // Z goes at its own rate too: any height goes with any place.
            Some([e, f]) => {
                let (hu, hv) = (e[0].hypot(e[1]) * hu, f[0].hypot(f[1]) * hv);
                let piece = Piece {
                    tip: [
                        a[0] + e[0] * mu + f[0] * mv,
                        a[1] + e[1] * mu + f[1] * mv,
                        (a[2] + b[2]) / 2.,
                    ],
                    half: hu.hypot(hv),
                    low: a[2].min(b[2]),
                    high: a[2].max(b[2]),
                };
                (piece, hu >= hv)
            }
        };
        let (part, hit) = match look(&piece)? {
            Look::Clear => continue,
            Look::Near(part) => (part, false),
            Look::Hit(part) => (part, true),
        };
        if hit {
            return Ok(Some((piece.tip, part, legs.is_none())));
        }
        pieces += 1;
        let fine =
            piece.half <= FINE_MM && (legs.is_some() || piece.high - piece.low <= 2. * FINE_MM);
        if fine || pieces > MAX_PIECES {
            near.get_or_insert((piece.tip, part, false));
            if legs.is_some() || pieces > MAX_PIECES {
                break;
            }
        } else if longer {
            open.push(([mu, u[1]], v));
            open.push(([u[0], mu], v));
        } else {
            open.push((u, [mv, v[1]]));
            open.push((u, [v[0], mv]));
        }
    }
    Ok(near)
}

/// The radius the part certainly fills at a height above the tip.
fn solid(part: &Part, height: f64) -> f64 {
    match part.certain_band(height, height) {
        Some([inner, outer]) if inner <= 0. => outer,
        _ => 0.,
    }
}
/// The part's radius where it may be beside material between `low` and
/// `high`; none where it is above or below it.
fn reach(part: &Part, piece: &Piece, low: f64, high: f64, slack: f64) -> Option<f64> {
    let top = part.max.min(high - (piece.low - slack));
    let base = part.min.max(low - (piece.high + slack));
    (top + TOUCH_MM >= base).then(|| part.radius.max_over(base.min(top), base.max(top)))
}
/// Whether the part, in the middle of the piece, is certainly in material
/// between `low` and `high` that is `away` from the tool's axis.
fn within(part: &Part, piece: &Piece, low: f64, high: f64, away: f64, slack: [f64; 2]) -> bool {
    let top = part.max.min(high - piece.tip[2] - slack[1]) - DEEP_MM;
    let base = part.min.max(low - piece.tip[2] + slack[1]);
    top > base && away + slack[0] + DEEP_MM < solid(part, top)
}

/// The first answer `ask` gives about a cell of the stock within `pad` of the
/// axis at `tip`: of its bounds and its distance from the axis.
fn ask_cells(
    stock: &Stock,
    tip: Vec3,
    pad: f64,
    ask: impl Fn(HeightBounds, f64) -> Option<ToolPart>,
) -> Option<ToolPart> {
    let spec = stock.spec();
    let widths = stock.cell_widths_mm();
    let counts = stock.dimensions();
    let index = |v: f64, k: usize| ((v - spec.min_mm[k]) / widths[k]).floor();
    let first = |k: usize| (index(tip[k] - pad, k).max(0.) as usize).min(counts[k]);
    let last = |k: usize| ((index(tip[k] + pad, k) + 1.).max(0.) as usize).min(counts[k]);
    let gap = |k: usize, i: usize| {
        let low = spec.min_mm[k] + i as f64 * widths[k];
        let high = (low + widths[k]).min(spec.max_mm[k]);
        (low - tip[k]).max(tip[k] - high).max(0.)
    };
    for y in first(1)..last(1) {
        let across = gap(1, y);
        for x in first(0)..last(0) {
            let cell = stock.cells()[y * counts[0] + x];
            if cell.upper_mm <= spec.min_mm[2] {
                continue;
            }
            let away = gap(0, x).hypot(across);
            if away > pad {
                continue;
            }
            if let Some(part) = ask(cell, away) {
                return Some(part);
            }
        }
    }
    None
}
fn look_at_stock(stock: &Stock, parts: &[Part], piece: &Piece, slack: [f64; 2]) -> Look {
    let bottom = stock.spec().min_mm[2];
    let widest = (parts.iter())
        .map(|p| p.radius.max_over(p.min, p.max))
        .fold(0., f64::max);
    let room = piece.half + slack[0] + TOUCH_MM;
    let near = ask_cells(stock, piece.tip, widest + room, |cell, away| {
        let beside = |p: &&Part| {
            reach(p, piece, bottom, cell.upper_mm, slack[1]).is_some_and(|r| away <= r + room)
        };
        parts.iter().find(beside).map(|p| p.kind)
    });
    let Some(near) = near else {
        return Look::Clear;
    };
    let hit = ask_cells(stock, piece.tip, widest, |cell, away| {
        let inside = |p: &&Part| within(p, piece, bottom, cell.lower_mm, away, slack);
        parts.iter().find(inside).map(|p| p.kind)
    });
    hit.map_or(Look::Near(near), Look::Hit)
}

fn look_at_body(
    body: &Body,
    parts: &[Part],
    cutter_radius: f64,
    piece: &Piece,
    slack: [f64; 2],
) -> Result<Look, String> {
    let q = body.region.query([piece.tip[0], piece.tip[1]])?;
    let Some(signed) = q.signed_clearance_mm else {
        return Ok(Look::Clear);
    };
    let away = -signed;
    let room = piece.half + slack[0] + q.uncertainty_mm + TOUCH_MM;
    let mut near = None;
    for part in parts {
        if body.avoid && part.kind != ToolPart::Cutter {
            continue;
        }
        let whole = Part {
            radius: crate::verification::Radius::Constant(cutter_radius),
            profile: None,
            ..part.clone()
        };
        let part = if body.avoid { &whole } else { part };
        if reach(part, piece, body.low, body.high, slack[1]).is_none_or(|r| away > r + room) {
            continue;
        }
        if body.sure.is_some_and(|[low, high]| {
            within(part, piece, low, high, away + q.uncertainty_mm, slack)
        }) {
            return Ok(Look::Hit(part.kind));
        }
        near.get_or_insert(part.kind);
    }
    Ok(near.map_or(Look::Clear, Look::Near))
}

impl Around {
    pub fn new(scene: Option<&Scene>, avoid: &[AvoidArea]) -> Result<Self, String> {
        let bodies = scene.map_or(&[][..], |s| s.bodies.as_slice());
        let mut around: Vec<Body> = bodies.iter().map(Body::prism).collect::<Result<_, _>>()?;
        for (i, area) in avoid.iter().enumerate() {
            around.push(Body {
                id: format!("avoid_area_{}", i + 1),
                what: format!("avoid area {} (below Z {})", i + 1, number(area.top_z_mm)),
                region: area.region.prepare(ConstructionOptions::default())?,
                low: f64::NEG_INFINITY,
                // A tip at the top is above the area (`limits`).
                high: area.top_z_mm - 2. * TOUCH_MM,
                sure: Some([f64::NEG_INFINITY, area.top_z_mm]),
                avoid: true,
            });
        }
        Ok(Self(around))
    }
    /// The height above which nothing of all this is, the stock included.
    pub fn top(&self, stock: Option<&Stock>) -> Option<f64> {
        let stock = stock.and_then(|s| s.cells().iter().map(|c| c.upper_mm).reduce(f64::max));
        self.0.iter().map(|b| b.high).chain(stock).reduce(f64::max)
    }
    /// What the tool meets on a way: the stock where given, and each body.
    pub fn met(
        &self,
        stock: Option<&Stock>,
        tool: &PreparedAssembly,
        way: &Passage,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<Met>, String> {
        let parts = crate::verification::parts(tool)?;
        let mut out = vec![];
        let mut keep = |id: &str, what: &str, found: Option<(Vec3, ToolPart, bool)>| {
            out.extend(found.map(|(tip, part, certain)| Met {
                id: id.into(),
                what: what.into(),
                certain,
                part,
                tip,
            }));
        };
        if let Some(stock) = stock {
            let found = search(way, cancel, |piece| {
                Ok(look_at_stock(stock, &parts, piece, way.slack))
            })?;
            keep("@stock", "the next blank", found);
        }
        let radius = tool.definition().cutter.diameter_mm / 2.;
        for body in &self.0 {
            let found = search(way, cancel, |piece| {
                look_at_body(body, &parts, radius, piece, way.slack)
            })?;
            keep(&body.id, &body.what, found);
        }
        Ok(out)
    }
}

fn number(v: f64) -> String {
    let text = format!("{v:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    String::from(if text == "-0" { "0" } else { text })
}
/// A position as its words.
pub(crate) fn spot(p: Vec3) -> String {
    format!("X{} Y{} Z{}", number(p[0]), number(p[1]), number(p[2]))
}

/// Why a program has to end over its start.
pub(crate) const GOES_DOWN: &str = "The program goes down before it names X and Y";
pub(crate) const NO_ROOM: &str =
    "The spindle's travel ends below the height that is clear of everything declared";

/// What keeps a lathe's second run clear.
pub(crate) const PUT_AWAY: &str = "Put the tools away further from the work: they are parked at the setup's initial_position_mm, or where a machine_position tool change has them";

/// What keeps the turn back of rotary axes clear.
pub(crate) const TURN_CLEAR: &str = "Turn them back clear of it: a first setup whose index_position_mm is higher, or further from what stands on the table, or another place for it (RotarySetup.opening)";

/// What keeps a second run clear. `gauge_mm`: a spindle gauge height above
/// everything declared, where one is known and can be reached. `over`: the
/// program's start, and why it has to end over it, where it has to.
pub(crate) fn remedy(gauge_mm: Option<f64>, over: Option<(Vec3, &str)>) -> String {
    let height = gauge_mm.map_or(String::new(), |z| {
        format!(
            "; a gauge_z_mm above {} is above everything declared",
            number(z)
        )
    });
    let end = "Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=";
    match over {
        None => format!(
            "End the program clear of the next blank and of what holds it: {end}...)){height}"
        ),
        Some((p, why)) => format!(
            "{why}, so end it over its start, clear of the next blank: {end}({}, {}))){height}",
            number(p[0]),
            number(p[1])
        ),
    }
}

/// How a second run comes to where something was found.
pub(crate) struct Story<'a> {
    /// The program's first and last tool.
    pub first: &'a str,
    pub last: &'a str,
    /// Where the run before ends, and where the first tool stands after its
    /// change (`work X1 Y2 Z3`).
    pub end: String,
    pub start: String,
    /// The change was left out, and would have moved the spindle.
    pub skipped: bool,
    /// What to change (`remedy`).
    pub remedy: String,
    /// What holds the tool: `spindle` or `turret`.
    pub holder: &'static str,
}
impl Story<'_> {
    fn begins(&self) -> String {
        let Self {
            first,
            last,
            end,
            start,
            holder,
            ..
        } = self;
        if self.skipped {
            format!(
                "the run before ends with {last} at {end}, and a control that skips the change to a tool it already has in the {holder}, and that change's moves, leaves it there"
            )
        } else if first != last {
            format!(
                "the run before ends with {last} at {end}, and the change puts {first} at {start}"
            )
        } else {
            format!("the run before ends with {last} at {end}")
        }
    }
    /// The first tool on its way from `from` to `to`.
    pub fn way(&self, met: &Met, from: &str, to: &str, own: bool) -> String {
        format!(
            "run again for the next part, {} {} {} on its way to where the program starts: {}. From {from} to {to}{}, its {} {} with the tip at {}. {}",
            self.first,
            if met.certain {
                "runs into"
            } else {
                "is not shown clear of"
            },
            met.what,
            self.begins(),
            if own {
                ", each axis at its own rate,"
            } else {
                ""
            },
            part_name(met.part),
            if met.certain {
                "is in it"
            } else {
                "may be in it"
            },
            spot(met.tip),
            self.remedy
        )
    }
    /// What a check of the machine's bodies found on the way, or `turning`
    /// the rotary joints back.
    pub fn route(&self, bodies: &[String; 2], detail: &str, turning: bool) -> String {
        format!(
            "run again for the next part, {} / {} {}: {}. {detail}. {}",
            bodies[0],
            bodies[1],
            if turning {
                "as the rotary axes turn back to where the program starts"
            } else {
                "on the way to where the program starts"
            },
            self.begins(),
            if turning { TURN_CLEAR } else { &self.remedy }
        )
    }
    /// The last tool where the run before left it, or on its way up from
    /// there to its change.
    pub fn standing(&self, met: &Met) -> String {
        format!(
            "run again for the next part, {} {} in the next blank where the run before leaves it, at {}: its {} with the tip at {}. {}",
            self.last,
            if met.certain { "stands" } else { "may stand" },
            self.end,
            part_name(met.part),
            spot(met.tip),
            self.remedy
        )
    }
    /// The tool comes down for a cut over an X or Y no block has named.
    pub fn astray(&self, at: &str, start: &str) -> String {
        format!(
            "run again for the next part, {} comes down over {at} and not over {start}: {}, and no block names X and Y before that cut. Start each run at {start}, end the program over it (Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=...))), or declare the axis travel and the work offset's error that let the program name them (Machine.crash_model)",
            self.first,
            self.begins()
        )
    }
    /// A canned cycle begins lower than on the first run, and returns there.
    pub fn sunk(&self, low: &str, high: &str) -> String {
        format!(
            "run again for the next part, the first canned cycle begins at {low} and not at {high}: {}. It returns to the height it began at, so {} goes from hole to hole at that height, which no check has been over. {}",
            self.begins(),
            self.first,
            self.remedy
        )
    }
    /// A lathe tool cuts before the program has named X and Z.
    pub fn off_start(&self, at: &str, start: &str) -> String {
        format!(
            "run again for the next part, {} begins to cut from {at} and not from {start}: {}, and no block names X and Z before that cut. Write the rapid of X and Z to the start after the first tool's change",
            self.first,
            self.begins()
        )
    }
}
pub(crate) fn part_name(part: ToolPart) -> &'static str {
    match part {
        ToolPart::Cutter => "cutter",
        ToolPart::Neck => "neck",
        ToolPart::Shank => "shank",
        ToolPart::Holder => "holder",
    }
}

/// The words' own directions in the setup's coordinates.
const WORDS: [Vec3; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

/// The second run of a program for a machine without a crash model.
pub struct Unmodelled {
    opening: Option<Opening>,
    manifest: StreamManifest,
    avoid: Vec<AvoidArea>,
    /// Machine Z of the work's zero, where the work's Z is the machine's.
    zero_z_mm: Option<f64>,
}
impl Unmodelled {
    /// `manifest`: the run that replays the posted program. `avoid`: the
    /// first operation's avoid areas, which that run does not have.
    pub fn new(definition: &Value, manifest: StreamManifest, avoid: Vec<AvoidArea>) -> Self {
        // With rotary joints the program is a machine's, and only its model
        // says what turns with them.
        let rotary = (definition.get("machine"))
            .and_then(|m| m.get("kinematics"))
            .is_some_and(|k| !k.is_null());
        // A lathe's planner has been over its first tool's way.
        let lathe = manifest.turning.is_some()
            || (definition.get("machine"))
                .and_then(|m| m.get("dialect"))
                .is_some_and(crate::first_descent::is_lathe);
        let zero_z_mm = (definition.get("machine"))
            .and_then(|m| m.get("work_to_machine"))
            .and_then(|f| serde_json::from_value::<WorkFrame>(f.clone()).ok())
            .filter(|f| f.z == [0., 0., 1.])
            .map(|f| f.origin_mm[2]);
        Self {
            opening: Opening::new(definition, &manifest).filter(|_| !rotary && !lathe),
            manifest,
            avoid,
            zero_z_mm,
        }
    }
    /// Whether there is anything to follow.
    pub fn follows(&self) -> bool {
        self.opening.is_some()
    }
    /// The next records of the program. True once only its end is still to
    /// be given (`Opening::take`).
    pub fn take(&mut self, lines: &[Line], checked: &[Checked]) -> bool {
        self.opening.as_mut().is_none_or(|o| {
            o.take(lines, checked);
            o.settled()
        })
    }
    /// What is found, in the form of the machine check's findings, with the
    /// status of a machine that is not declared.
    pub fn findings(self, cancel: &impl CancelSignal) -> Vec<Value> {
        self.follow(cancel).unwrap_or_else(|error| {
            let detail = format!(
                "the way to the start when the program is run again is not checked: {error}"
            );
            vec![finding("program", detail)]
        })
    }
    fn follow(self, cancel: &impl CancelSignal) -> Result<Vec<Value>, String> {
        let Some(opening) = self.opening else {
            return Ok(vec![]);
        };
        let (Some((first, start)), Some((end, last))) = (opening.first(), opening.end.clone())
        else {
            return Ok(vec![]);
        };
        let scene = (self.manifest.verification.as_ref()).and_then(|v| v.scene.as_ref());
        let around = Around::new(scene.map(|s| &s.scene), &self.avoid)?;
        // The next blank is the stock the run began with.
        let producer = StreamProducer::new(StreamManifest {
            verification: None,
            ..self.manifest
        })?;
        let manifest = producer.manifest();
        let stock = Some(producer.stock()?);
        let prepared = |id: &str| -> Result<PreparedAssembly, String> {
            (manifest.tools.iter())
                .find(|t| t.id == id)
                .ok_or("the program's tool is not among the setup's")?
                .prepare()
        };
        let (new, old) = (prepared(&first)?, prepared(&last)?);
        let old_gauge = old.definition().gauge_length_mm;
        // A program that ends with a machine position of its own stands
        // there, and not where its last move left the tool. Where that is
        // beside the work only the machine's model says for sure.
        let zero_z_mm = self.zero_z_mm;
        let tip_z = |machine_z: f64| zero_z_mm.map(|zero| machine_z - zero - old_gauge);
        if let Some(z) = opening.parked
            && tip_z(z).is_none_or(|z| (z - end[2]).abs() > WORD_MM)
        {
            return Ok(vec![]);
        }
        let longest = old_gauge.max(new.definition().gauge_length_mm);
        let mut story = Story {
            first: &first,
            last: &last,
            end: format!("work {}", spot(end)),
            start: String::new(),
            skipped: false,
            remedy: remedy(
                around.top(stock).map(|top| top + longest),
                (!opening.goes_over_first()).then_some((start, GOES_DOWN)),
            ),
            holder: "spindle",
        };
        let mut found = vec![];

        let changed = manifest
            .tool_change_tip(&first, end, Some(&last))?
            .unwrap_or(end);
        // A change that sends Z home takes the last tool straight up first;
        // what any other one does on its way is not declared.
        let mut stands = Passage::still(end, [0.; 2]);
        if let Some(ToolChangePose::Gauge(g)) = &manifest.tool_change {
            stands.to[2] = (g.gauge_z_mm - old_gauge).max(end[2]);
        }
        for met in Around::default().met(stock, &old, &stands, cancel)? {
            found.push((met.id.clone(), story.standing(&met)));
        }
        // A control that has the tool in the spindle may skip its change, and
        // not a way up the program itself writes before it.
        let mut begins = vec![(changed, false)];
        if first == last && !near(changed, end) {
            let up = opening.raised.and_then(tip_z).unwrap_or(end[2]);
            begins.push(([end[0], end[1], up.max(end[2])], true));
        }
        let meets = |story: &Story<'_>, from: Vec3, to: Vec3| {
            let way = Passage {
                from,
                to,
                own: None,
                slack: [0.; 2],
            };
            let met = around.met(stock, &new, &way, cancel)?;
            Ok::<Vec<(String, String)>, String>(
                met.iter()
                    .map(|m| {
                        let detail = story.way(m, &spot(from), &spot(to), false);
                        (m.id.clone(), detail)
                    })
                    .collect(),
            )
        };
        for (from, skipped) in begins {
            story.start = format!("work {}", spot(from));
            story.skipped = skipped;
            let (mut at, mut was) = (from, start);
            // Without a change it stands where the run before ended.
            if !(near(at, was) || first == last && near(at, end)) {
                found.extend(meets(&story, at, at)?);
            }
            for way in &opening.ways {
                let next = go(at, way.to, way.named, &WORDS);
                if !near(at, next) && !(near(at, was) && near(next, way.to)) {
                    found.extend(meets(&story, at, next)?);
                }
                if way.keeps_level && at[2] < was[2] - SAME_MM {
                    let height = |z: f64| format!("work Z{}", number(z));
                    let detail = story.sunk(&height(at[2]), &height(was[2]));
                    found.push(("program".into(), detail));
                }
                (at, was) = (next, way.to);
            }
            if opening.cut_down && (0..2).any(|k| (at[k] - was[k]).abs() > SAME_MM) {
                let over = |p: Vec3| format!("work X{} Y{}", number(p[0]), number(p[1]));
                found.push(("program".into(), story.astray(&over(at), &over(was))));
            }
        }
        // One finding for each thing met: the first.
        let mut out: Vec<Value> = vec![];
        for (id, detail) in found {
            if !out.iter().any(|f| f["bodies"][1] == id) {
                out.push(finding(&id, detail));
            }
        }
        Ok(out)
    }
}

/// A finding without a machine model, as `machine::Finding` is written.
fn finding(with: &str, detail: String) -> Value {
    json!({
        "status": "unchecked_machine",
        "kind": KIND,
        "bodies": ["@tool", with],
        "motion_id": null,
        "event_index": null,
        "route": KIND,
        "fraction": 0.,
        "detail": detail,
    })
}
/// The status of something met on a way the machine is declared to take.
pub(crate) fn status(met: &Met, sure: bool) -> Status {
    if met.certain && sure {
        Status::Violation
    } else {
        Status::Uncertain
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        planar::{Boundary, Component, PlanarRegion},
        stock::{InitialStock, StockSpec, SweepOptions},
        stream::{GaugePose, InPlacePose, RunIdentity},
        tool::{Cutter, HolderSection, ToolAssembly},
    };

    const NEVER: fn() -> bool = || false;
    /// The first hole, and the last one behind the rib.
    const START: Vec3 = [45., 8., 12.];

    fn tool(id: &str, gauge_length_mm: f64) -> ToolAssembly {
        ToolAssembly {
            id: id.into(),
            cutter: Cutter {
                id: format!("{id}-cutter"),
                name: "synthetic".into(),
                shape: CutterShape::Flat,
                diameter_mm: 4.,
                cutting_length_mm: 6.,
                overall_length_mm: 40.,
                shank_diameter_mm: 3.,
                flutes: 2,
                center_cutting: true,
                material: "carbide".into(),
                neck: None,
            },
            stickout_mm: 9.,
            gauge_length_mm,
            holders: vec![HolderSection {
                z_min_mm: 9.,
                z_max_mm: gauge_length_mm,
                radius_min_mm: 8.,
                radius_max_mm: 8.,
            }],
        }
    }
    /// A blank 10 mm high with a rib 30 mm high over X 20 to 30, Y 0 to 20.
    fn manifest(rib: f64, change: Option<ToolChangePose>) -> StreamManifest {
        let bounds = (0..40 * 50)
            .map(|i| {
                let (x, y) = (i % 50, i / 50);
                let top = if (20..30).contains(&x) && y < 20 {
                    rib
                } else {
                    10.
                };
                json!({"lower_mm": top, "upper_mm": top})
            })
            .collect::<Vec<_>>();
        let initial: InitialStock = serde_json::from_value(json!({
            "source_id": "blank", "revision": "1", "source_sha256": "a".repeat(64),
            "source_to_setup": crate::motion::WorkFrame::identity(), "uncertainty_mm": 0.,
            "representation": "whole_cell_top_down", "bounds": bounds,
        }))
        .unwrap();
        StreamManifest {
            initial_stock: Some(initial),
            version: 1,
            run: RunIdentity {
                id: "again".into(),
                revision: "1".into(),
            },
            stock: StockSpec {
                version: 1,
                units: "mm".into(),
                min_mm: [0.; 3],
                max_mm: [50., 40., 30.],
                cell_size_mm: 1.,
                max_cells: 10_000,
            }
            .into(),
            tools: vec![tool("t1", 40.), tool("t2", 60.)],
            initial_position_mm: START,
            sweep: SweepOptions::default(),
            operations: vec![],
            verification: None,
            tool_change: change,
            rapid_retracts: true,
            turning: None,
            end_position: None,
            indexed: None,
        }
    }
    fn definition() -> Value {
        json!({"machine": {"dialect": {
            "axes": ["X", "Y", "Z"], "parentheses_comments": true, "x_diameter": false,
            "tool_change": "m6", "commands": [
                {"effect": "rapid", "code": "G0"}, {"effect": "linear", "code": "G1"},
                {"effect": "cycle_return_initial", "code": "G98"},
            ],
        }}})
    }
    fn change(tool: &str, tip: Vec3) -> Event {
        Event::ToolChange {
            tool: tool.into(),
            number: 1,
            length_register: 1,
            position_after_mm: tip,
        }
    }
    fn went(tool: &str, kind: MoveKind, start: Vec3, end: Vec3) -> Event {
        Event::Motion {
            motion: Motion {
                id: 1,
                operation: "holes".into(),
                tool: tool.into(),
                kind,
                curve: Curve::Line { start, end },
                feed_mm_min: (kind != MoveKind::Rapid).then_some(100.),
                axis: Default::default(),
            },
        }
    }
    /// Each event with the blocks it was read from.
    fn records(blocks: &[(&str, Event)]) -> (Vec<Line>, Vec<Checked>) {
        let (mut lines, mut checked) = (vec![], vec![]);
        for (event_index, (text, event)) in blocks.iter().enumerate() {
            let first = lines.len() + 1;
            lines.extend(text.lines().enumerate().map(|(k, text)| Line {
                number: first + k,
                event_index: Some(event_index),
                operation: None,
                motion_id: None,
                text: text.into(),
                holds_axes: false,
            }));
            let motion = match event {
                Event::Motion { motion } => Some(motion.clone()),
                _ => None,
            };
            checked.push(Checked {
                event_index,
                line_interval: [first, lines.len()],
                control_effects: motion.is_none().then(|| vec![event.clone()]),
                motion,
                deviation_bound_mm: None,
                cycle_event_index: None,
                opens_cycle: false,
                seconds: None,
                axis_move: None,
                machine_mm: None,
                offset_turns: None,
                rotary_ways: None,
            });
        }
        (lines, checked)
    }
    /// A hole at the start, then the way round the rib to `end`, with the
    /// last tool. `named`: the program names X and Y before it goes down.
    fn program(first: &str, last: &str, end: Vec3, named: bool) -> (Vec<Line>, Vec<Checked>) {
        let [x, y, _] = START;
        let down = if named {
            "G0 X45 Y8\nG0 X45 Y8 Z11"
        } else {
            "G0 Z11"
        };
        let mut blocks = vec![
            ("T1 M6\nG43 H1 (X Y)", change(first, START)),
            (down, went(first, MoveKind::Rapid, START, [x, y, 11.])),
            (
                "G1 X45 Y8 F100\nG1 X45 Y8 Z4 F100",
                went(first, MoveKind::Plunge, [x, y, 11.], [x, y, 4.]),
            ),
            (
                "G1 X45 Y8 Z12 F100",
                went(first, MoveKind::Retract, [x, y, 4.], START),
            ),
        ];
        if first != last {
            blocks.push(("T2 M6\nG43 H2", change(last, START)));
        }
        blocks.push(("G0 X5 Y8", went(last, MoveKind::Rapid, START, end)));
        records(&blocks)
    }
    fn found(
        manifest: StreamManifest,
        avoid: Vec<AvoidArea>,
        (lines, checked): (Vec<Line>, Vec<Checked>),
    ) -> Vec<Value> {
        let mut run = Unmodelled::new(&definition(), manifest, avoid);
        assert!(run.follows());
        run.take(&lines, &checked);
        run.findings(&NEVER)
    }
    fn detail(found: &[Value]) -> &str {
        found[0]["detail"].as_str().unwrap()
    }
    fn rectangle(low: [f64; 2], high: [f64; 2]) -> PlanarRegion {
        PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "clamp".into(),
            boundary_error_mm: 0.,
            components: vec![Component {
                outer: Boundary {
                    vertices: vec![
                        [low[0], low[1], 0.],
                        [high[0], low[1], 0.],
                        [high[0], high[1], 0.],
                        [low[0], high[1], 0.],
                    ],
                },
                holes: vec![],
            }],
            source: Value::Null,
        }
    }

    #[test]
    fn a_rotary_word_turns_the_way_its_control_reads_it() {
        use std::f64::consts::{PI, TAU};
        let to = |now: f64, then: f64, way| {
            let ends = landings([now, 0.5], [Some(then), None], &[way, None]);
            assert!(
                ends.iter().all(|end| end[1] == 0.5),
                "a joint no word names stays"
            );
            ends.iter().map(|end| end[0]).collect::<Vec<_>>()
        };
        let near = |found: Vec<f64>, want: &[f64]| {
            assert_eq!(found.len(), want.len(), "{found:?} {want:?}");
            assert!(
                found.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-12),
                "{found:?} {want:?}"
            );
        };
        // Three turns on: unwound on an endless scale, nothing to turn on one that is read within a turn.
        near(to(3. * TAU, 0., Some(RotaryWay::To)), &[0.]);
        near(to(3. * TAU, 0., None), &[0.]);
        for way in [RotaryWay::Shortest, RotaryWay::Up, RotaryWay::Down] {
            near(to(3. * TAU, 0., Some(way)), &[3. * TAU]);
        }
        // From 312 degrees to 0.
        let now = 312f64.to_radians();
        near(to(now, 0., Some(RotaryWay::To)), &[0.]);
        near(to(now, 0., Some(RotaryWay::Shortest)), &[TAU]);
        near(to(now, 0., Some(RotaryWay::Up)), &[TAU]);
        near(to(now, 0., Some(RotaryWay::Down)), &[0.]);
        near(to(-now, 0., Some(RotaryWay::Shortest)), &[-TAU]);
        // Half a turn off, the control may go either way.
        near(to(PI, 0., Some(RotaryWay::Shortest)), &[TAU, 0.]);
        near(to(PI, 0., Some(RotaryWay::Up)), &[TAU]);
        // Both joints named: every pair.
        let ways = [Some(RotaryWay::Shortest); 2];
        assert_eq!(landings([PI, PI], [Some(0.), Some(0.)], &ways).len(), 4);
    }

    #[test]
    fn a_program_that_ends_low_beside_a_taller_blank_is_found() {
        let low = found(
            manifest(30., None),
            vec![],
            program("t1", "t1", [5., 8., 12.], true),
        );
        assert_eq!(low.len(), 1, "{low:?}");
        assert_eq!(low[0]["bodies"], json!(["@tool", "@stock"]));
        assert_eq!(low[0]["status"], "unchecked_machine");
        assert_eq!(low[0]["route"], "second_run");
        let text = detail(&low);
        assert!(text.contains("runs into the next blank"), "{text}");
        assert!(text.contains("From X5 Y8 Z12 to X45 Y8 Z12"), "{text}");
        assert!(text.contains("tip at X25 Y8 Z12"), "{text}");
        // The rib's 30 mm and the tool's 40.
        assert!(text.contains("gauge_z_mm above 70 "), "{text}");
        // Above the rib, or without one, the way is clear.
        let high = program("t1", "t1", [5., 8., 31.], true);
        assert!(found(manifest(30., None), vec![], high).is_empty());
        let flat = program("t1", "t1", [5., 8., 12.], true);
        assert!(found(manifest(10., None), vec![], flat).is_empty());
    }

    #[test]
    fn a_program_that_goes_down_first_goes_across_from_there() {
        // Its Z alone is named: the tool goes down where the last run ended
        // and then across at Z 11, however high that run ended.
        let high = found(
            manifest(30., None),
            vec![],
            program("t1", "t1", [5., 8., 60.], false),
        );
        assert_eq!(high.len(), 1, "{high:?}");
        let text = detail(&high);
        assert!(text.contains("From X5 Y8 Z11 to X45 Y8 Z11"), "{text}");
        assert!(text.contains("xy_mm=(45, 8)"), "{text}");
        let over = program("t1", "t1", [45., 8., 60.], false);
        assert!(found(manifest(30., None), vec![], over).is_empty());
    }

    #[test]
    fn the_tool_change_says_where_the_first_tool_stands() {
        let low = || program("t1", "t2", [5., 8., 12.], true);
        // Changed where the spindle stands, the first tool is 20 mm shorter:
        // Z 32, over the rib. The other way round it is longer.
        let stay = || Some(ToolChangePose::InPlace(InPlacePose::stay()));
        assert!(found(manifest(30., stay()), vec![], low()).is_empty());
        let long = found(
            manifest(30., stay()),
            vec![],
            program("t2", "t1", [5., 8., 40.], true),
        );
        assert_eq!(long.len(), 1, "{long:?}");
        assert!(detail(&long).contains("the change puts t2 at work X5 Y8 Z20"));
        // With Z home at 120 it starts from there, over everything.
        let home = || {
            Some(ToolChangePose::Gauge(GaugePose {
                gauge_z_mm: 120.,
                xy_mm: None,
            }))
        };
        assert!(found(manifest(30., home()), vec![], low()).is_empty());
        // The tip kept, it is as low as the last one.
        assert_eq!(found(manifest(30., None), vec![], low()).len(), 1);
        // One tool throughout: a control may leave the change out.
        let same = found(
            manifest(30., home()),
            vec![],
            program("t1", "t1", [5., 8., 12.], true),
        );
        assert_eq!(same.len(), 1, "{same:?}");
        assert!(detail(&same).contains("a control that skips the change"));
    }

    #[test]
    fn the_last_tool_may_not_stand_in_the_next_blank() {
        let end = [15., 8., 12.];
        // The holder's 8 mm reach the rib at X 20, at 9 mm above the tip.
        let found = found(manifest(30., None), vec![], program("t1", "t1", end, false));
        let text = detail(&found);
        assert!(text.contains("t1 stands in the next blank"), "{text}");
        assert!(text.contains("its holder"), "{text}");
    }

    #[test]
    fn a_program_that_ends_at_a_machine_position_stands_there() {
        let count = |last: &str, zero_z: f64| {
            let mut definition = definition();
            definition["machine"]["work_to_machine"] = json!({
                "origin_mm": [0., 0., zero_z],
                "x": [1., 0., 0.], "y": [0., 1., 0.], "z": [0., 0., 1.],
            });
            let mut run = Unmodelled::new(&definition, manifest(30., None), vec![]);
            let (mut lines, checked) = program("t1", "t1", [5., 8., 12.], true);
            lines.push(Line {
                number: lines.len() + 1,
                event_index: None,
                operation: None,
                motion_id: None,
                text: last.into(),
                holds_axes: false,
            });
            run.take(&lines, &checked);
            run.findings(&NEVER).len()
        };
        // The tip at Z 12 and the tool 40 long: the spindle is at work Z 52.
        // A block that names that place is where the last move ended, and one
        // that names the top of the machine is above the rib.
        assert_eq!(count("G53 G0 Z0.", -52.), 1);
        assert_eq!(count("G53 G0 Z0.", -200.), 0);
        assert_eq!(count("M30", -200.), 1);
    }

    #[test]
    fn avoid_areas_and_fixtures_are_kept_clear_of() {
        let region = rectangle([20., 0.], [30., 20.]);
        let area = |top_z_mm| {
            vec![AvoidArea {
                region: region.clone(),
                top_z_mm,
            }]
        };
        let low = || program("t1", "t1", [5., 8., 12.], true);
        let hit = found(manifest(10., None), area(25.), low());
        assert_eq!(hit.len(), 1, "{hit:?}");
        assert_eq!(hit[0]["bodies"], json!(["@tool", "avoid_area_1"]));
        assert!(detail(&hit).contains("runs into avoid area 1 (below Z 25)"));
        // At its top the tool is above it.
        assert!(found(manifest(10., None), area(12.), low()).is_empty());
        // Beside it the cutter is out, and the holder, 8 mm in radius, may
        // reach over it as it may in the plan.
        let beside = vec![AvoidArea {
            region: rectangle([20., 14.], [30., 20.]),
            top_z_mm: 25.,
        }];
        assert!(found(manifest(10., None), beside, low()).is_empty());
        let scene = Scene {
            version: 1,
            units: "mm".into(),
            id: "set-up".into(),
            revision: "1".into(),
            work_to_machine: crate::motion::WorkFrame::identity(),
            bodies: vec![Prism {
                id: "clamp".into(),
                role: crate::verification::BodyRole::Fixture,
                footprint: region.clone(),
                z_min_mm: 24.,
                z_max_mm: 28.,
                z_error_mm: 0.,
                representation: Representation::SolidPrism,
            }],
            machine: None,
        };
        // The cutter and the shank go under it, and the holder does not.
        let around = Around::new(Some(&scene), &[]).unwrap();
        let tool = tool("t1", 40.).prepare().unwrap();
        let way = Passage {
            from: [5., 8., 14.],
            to: [45., 8., 14.],
            own: None,
            slack: [0.; 2],
        };
        let met = around.met(None, &tool, &way, &NEVER).unwrap();
        assert_eq!(met.len(), 1, "{met:?}");
        assert_eq!(
            (met[0].id.as_str(), met[0].part),
            ("clamp", ToolPart::Holder)
        );
        assert!(met[0].certain);
    }

    #[test]
    fn axes_that_run_on_their_own_may_be_anywhere_between() {
        // The straight way passes 16 mm from the area, which is in the box
        // between its ends.
        let area = AvoidArea {
            region: rectangle([38., 30.], [44., 36.]),
            top_z_mm: 40.,
        };
        let around = Around::new(None, &[area]).unwrap();
        let tool = tool("t1", 40.).prepare().unwrap();
        let mut way = Passage {
            from: [5., 38., 12.],
            to: [45., 2., 12.],
            own: None,
            slack: [0.; 2],
        };
        assert!(around.met(None, &tool, &way, &NEVER).unwrap().is_empty());
        way.own = Some([[1., 0.], [0., 1.]]);
        let met = around.met(None, &tool, &way, &NEVER).unwrap();
        assert_eq!(met.len(), 1);
        assert!(!met[0].certain);
        // Slack counts against a way that passes close by.
        way.own = None;
        way.to = [45., 27.5, 12.];
        way.from = [5., 27.5, 12.];
        assert!(around.met(None, &tool, &way, &NEVER).unwrap().is_empty());
        way.slack = [2., 0.];
        assert!(!around.met(None, &tool, &way, &NEVER).unwrap()[0].certain);
    }

    #[test]
    fn a_letter_in_another_word_names_no_axis() {
        let opening = Opening::new(&definition(), &manifest(10., None)).unwrap();
        let names = |text: &str| {
            opening.names(&Line {
                number: 1,
                event_index: None,
                operation: None,
                motion_id: None,
                text: text.into(),
                holds_axes: false,
            })
        };
        assert_eq!(names("G0 X1 Y-2.5 Z.5"), [true; 3]);
        assert_eq!(names("G0X1Y2"), [true, true, false]);
        assert_eq!(names("MCALL CYCLE81(5, 0, 1, -8)"), [false; 3]);
        assert_eq!(names("G0 (X1 Y2) ; Z3"), [false; 3]);
        assert_eq!(names("X=IC(4) Z1=3"), [true, false, false]);
    }

    #[test]
    fn a_canned_cycle_names_x_and_y_and_returns_to_its_own_height() {
        let (lines, mut checked) = records(&[
            ("T1 M6", change("t1", [45., 8., 40.])),
            ("G98\nG81 X40 Y30 Z4 R11 F100", Event::Dwell { seconds: 1. }),
            (
                "",
                went("t1", MoveKind::Rapid, [45., 8., 40.], [40., 30., 40.]),
            ),
            (
                "",
                went("t1", MoveKind::Rapid, [40., 30., 40.], [40., 30., 11.]),
            ),
            (
                "",
                went("t1", MoveKind::Plunge, [40., 30., 11.], [40., 30., 4.]),
            ),
            (
                "",
                went("t1", MoveKind::Rapid, [40., 30., 4.], [40., 30., 40.]),
            ),
            (
                "G80\nG0 X45 Y30 Z12",
                went("t1", MoveKind::Rapid, [40., 30., 40.], [45., 30., 12.]),
            ),
        ]);
        checked[1].opens_cycle = true;
        checked[1].control_effects = None;
        for check in &mut checked[2..6] {
            check.cycle_event_index = Some(1);
        }
        let mut opening = Opening::new(&definition(), &manifest(10., None)).unwrap();
        opening.take(&lines, &checked);
        assert!(opening.settled());
        assert_eq!(opening.ways.len(), 3);
        assert_eq!(opening.ways[0].named, [true, true, false]);
        assert_eq!(opening.ways[0].to, [40., 30., 40.]);
        assert!(opening.ways[2].keeps_level);
        let sunk = found(manifest(10., None), vec![], (lines, checked));
        assert_eq!(sunk.len(), 1, "{sunk:?}");
        assert!(detail(&sunk).contains("begins at work Z12 and not at work Z40"));
    }
}
