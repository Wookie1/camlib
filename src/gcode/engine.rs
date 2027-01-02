//! One posting run: a port of the Python `PostEngine` for the default post
//! and decoder. Every hook's blocks are decoded by `super::decode` and the
//! native intent checker (`crate::post_intent`) compares the decoded events
//! with the source events before a chunk is accepted.
use super::decode::{Context, Decoder};
use super::machine::Machine;
use super::post::{DefaultPost, Hook};
use super::rotary::Indexed;
use crate::first_descent::StartRoom;
use crate::motion::{Curve, Event, Program};
use crate::post_intent::{IntentChecker, Output, Settings};
use crate::stock::CancelSignal;
use serde::Serialize;
use std::collections::{BTreeSet, VecDeque};

pub use crate::post_lowering::Options as LoweringOptions;

/// How lowered source arcs and helices were written (`PostEngine.arc_output`).
#[derive(Clone, Debug, Default, Serialize)]
pub struct ArcOutput {
    pub native: u64,
    pub lines_policy: u64,
    pub lines_machine: u64,
    pub lines_precision: u64,
}

/// Each event's written blocks, their decoded events and the blocks the
/// decoder held (`Decoder::held`).
type Formatted = (Vec<Vec<String>>, Vec<Vec<Event>>, Vec<Vec<bool>>);

pub struct Engine {
    machine: Machine,
    lowering: Option<LoweringOptions>,
    post: DefaultPost,
    decoder: Decoder,
    session: IntentChecker,
    /// Started source events not yet fully checked, oldest first.
    sources: VecDeque<Event>,
    /// Word-frame decoded start for each pending closed curve (for exact
    /// closure on the closing piece of a split native arc/helix).
    source_starts: VecDeque<Option<crate::motion::Vec3>>,
    pub arc_output: ArcOutput,
    /// The posting definition recorded with the run (machine, post, decoder).
    pub definition: serde_json::Value,
    /// The setup held at its angles on a machine with rotary axes: the post
    /// and the decoder then work in the program's words, everything else in
    /// the setup's coordinates.
    indexed: Option<Indexed>,
    finished: bool,
}

fn is_curve(event: &Event) -> bool {
    matches!(
        event,
        Event::Motion { motion } if matches!(motion.curve, Curve::Arc { .. } | Curve::Helix { .. })
    )
}
fn is_closed_curve(event: &Event) -> bool {
    let Event::Motion { motion } = event else {
        return false;
    };
    match motion.curve {
        Curve::Arc {
            start, end, plane, ..
        }
        | Curve::Helix {
            start, end, plane, ..
        } => {
            let [u, v, _] = plane.axes();
            start[u] == end[u] && start[v] == end[v]
        }
        Curve::Line { .. } => false,
    }
}
fn cycle_covers(event: &Event) -> Option<u32> {
    match event {
        Event::Cycle { covers, .. } => Some(*covers),
        _ => None,
    }
}
fn context(event: &Event) -> Option<Context> {
    match event {
        Event::Motion { motion } => Some(Context {
            id: motion.id,
            operation: motion.operation.clone(),
            kind: motion.kind,
        }),
        _ => None,
    }
}
fn is_stop_or_off(events: &[Event]) -> bool {
    events.iter().all(|a| match a {
        Event::Spindle { rpm, .. } => *rpm == 0.,
        Event::Coolant { mode } => *mode == crate::motion::Coolant::Off,
        _ => false,
    })
}

impl Engine {
    /// `PostEngine.begin`: the initialization blocks, checked.
    pub fn begin(
        header: &Program,
        machine: Machine,
        lowering: Option<LoweringOptions>,
        run_id: String,
        cancel: &impl CancelSignal,
    ) -> Result<(Self, Output), String> {
        Self::begin_with_setup_tolerance(header, machine, lowering, None, run_id, cancel)
    }
    /// Begin a checked post with the turning setup's accuracy requirement.
    ///
    /// `setup_tolerance_mm`, when given (for turning setups, the setup's
    /// `tolerance_mm`), bounds circular word selection and chord lowering to
    /// `min(machine.tolerance_mm, setup_tolerance_mm)` without changing
    /// `machine.tolerance_mm` for position matching, output comparison or
    /// other machine checks.
    pub fn begin_with_setup_tolerance(
        header: &Program,
        machine: Machine,
        lowering: Option<LoweringOptions>,
        setup_tolerance_mm: Option<f64>,
        run_id: String,
        cancel: &impl CancelSignal,
    ) -> Result<(Self, Output), String> {
        Self::begin_with_lookahead(
            header,
            machine,
            lowering,
            setup_tolerance_mm,
            None,
            run_id,
            cancel,
        )
    }

    pub(crate) fn begin_with_lookahead(
        header: &Program,
        machine: Machine,
        lowering: Option<LoweringOptions>,
        setup_tolerance_mm: Option<f64>,
        lnc_x7_lookahead: Option<super::lnc_x7::X7Lookahead>,
        run_id: String,
        cancel: &impl CancelSignal,
    ) -> Result<(Self, Output), String> {
        let m = &machine;
        if let Some(t) = setup_tolerance_mm
            && (!t.is_finite() || !(1e-9..=0.1).contains(&t))
        {
            return Err("setup_tolerance_mm must be finite and in 1e-9..=0.1".into());
        }
        let lowering = match lowering {
            Some(mut options) => {
                if let Some(setup) = setup_tolerance_mm
                    && setup < m.tolerance_mm
                {
                    options.validate(m.tolerance_mm)?;
                    let cap = setup / 2.;
                    if options.chord_tolerance_mm > cap {
                        options.chord_tolerance_mm = cap;
                    }
                }
                Some(options)
            }
            None => None,
        };
        if m.schedule_post_feeds {
            return Err(
                "schedule_post_feeds is not supported by the Rust post yet: post without it, or with the Python post"
                    .into(),
            );
        }
        // One machine posts setups at any angle when it has rotary axes to
        // turn them to.
        if m.kinematics.is_none() && header.frame != m.frame {
            return Err("program and machine work frame differ".into());
        }
        if header.tools.iter().any(|t| {
            !m.tools
                .iter()
                .any(|s| s.tool == t.id && s.gauge_length_mm == t.gauge_length_mm)
        }) {
            return Err(tool_table_mismatch(m, &header.tools));
        }
        let beams: BTreeSet<String> = header
            .tools
            .iter()
            .filter(|t| matches!(t.cutter.shape, crate::tool::CutterShape::Beam { .. }))
            .map(|t| t.id.clone())
            .collect();
        let indexed = Indexed::new(header, m)?;
        let mut bare = Indexed::bare(m);
        // Neither the post nor the decoder reads the machine's bodies, and
        // both are copied for every batch (`checked_format`).
        bare.crash_model = None;
        let mut post = DefaultPost::new(bare.clone());
        if matches!(
            bare.controller,
            Some(super::controller::Controller::LncX7(_))
        ) {
            // The tool list, the names and the spindle starts come before the
            // events that give them: without them the program would be another.
            let lookahead = lnc_x7_lookahead.ok_or(
                "an lnc_x7 program needs its events before it begins (each tool's lowest Z, operation name and \
                 spindle start): post it with camlib::gcode::post_program or camlib::post_job, not Engine::begin",
            )?;
            post.set_lnc_x7_context(header.tools.clone(), lookahead);
        }
        // Cutter radii (a probe's stylus ball): probing cycles are laid out
        // from them, and the decoder reads them back with them.
        post.radii = header
            .tools
            .iter()
            .map(|t| (t.id.clone(), t.cutter.diameter_mm / 2.))
            .collect();
        let start = header.initial_position_mm;
        let start = indexed.as_ref().map_or(start, |i| i.point_to_words(start));
        let beam = !beams.is_empty();
        let mut decoder = Decoder::new(&bare, start, beams)?;
        decoder.set_probing_tools(&header.tools);
        post.geometry_tolerance_mm = header.tolerance_mm;
        post.setup_tolerance_mm = setup_tolerance_mm;
        let mut lines = post.call(
            Hook::Begin {
                tolerance_mm: header.tolerance_mm,
            },
            // A post may list the program's tools at its start.
            32 + header.tools.len(),
        )?;
        let actions = decoder.read(&lines, None)?;
        if decoder.ended || !is_stop_or_off(&actions) {
            return Err("initialization must not move/select tools or change source setup".into());
        }
        decoder.validate_initialized()?;
        let identity = super::controller::identity(m.controller.as_ref());
        let definition = serde_json::json!({
            "machine": serde_json::to_value(m).map_err(|e| e.to_string())?,
            "post": identity.post,
            "post_version": identity.post_version,
            "decoder": identity.decoder,
            "decoder_version": identity.decoder_version,
        });
        // X and Y are named before the tool first comes down, unless the
        // blocks that turn the table have sent them to machine positions.
        if !beam {
            let room = StartRoom::new(&definition["machine"], None);
            let opening: &[String] = indexed.as_ref().map_or(&[], |i| i.lines.as_slice());
            if !m.dialect.is_lathe() && !opening.iter().any(|l| l.starts_with("G53")) {
                decoder.stand_at_start(room.clone())?;
            }
            post.name_the_start(room, opening);
        }
        let settings = Settings {
            capabilities: m.capabilities(),
            tolerance_mm: m.tolerance_mm,
            feed_tolerance_mm_min: m.feed_tolerance_mm_min,
            traverse_feed_mm_min: m.traverse_feed_mm_min,
            max_normal_accel_mm_s2: m.max_normal_accel_mm_s2,
            max_axis_feed_mm_min: m.max_axis_feed_mm_min,
            work_to_machine: indexed
                .as_ref()
                .map_or_else(|| m.work_to_machine.clone(), |i| i.place.clone()),
            tip_travel_mm: m.tip_travel_mm,
            gauge_travel_mm: m.gauge_travel_mm,
            definition: definition.clone(),
            run_id,
            decoded_initial_position_mm: indexed
                .as_ref()
                .map_or(decoder.position, |i| i.point_to_setup(decoder.position)),
            lowering: lowering.clone(),
            motion_scheduling: None,
            compensation_unwritten: false,
            // The control's own place to change tools is within its travel:
            // only where the program goes on from there is checked.
            tool_change_tip_within_mm: m
                .tool_change_tip_within_mm
                .filter(|_| m.tool_change_tip_at_mm.is_none()),
            beam_power_delay_s: m.dialect.beam_power_delay_s,
            rotary: None,
        };
        let mut held = decoder.held.clone();
        let mut checked = header.clone();
        if let Some(i) = &indexed {
            // The index blocks were read back when they were made; they
            // command every axis they name.
            lines.extend(i.lines.iter().cloned());
            if !held.is_empty() {
                held.resize(lines.len(), false);
            }
            // The checker compares in the setup's own coordinates, where the
            // tool is along +Z and `work_to_machine` says where they are.
            checked.frame = crate::motion::WorkFrame::identity();
        }
        let (session, first) = IntentChecker::begin_held_with_setup_tolerance(
            &checked,
            settings,
            &lines,
            &held,
            setup_tolerance_mm,
        )?;
        if cancel.is_cancelled() {
            return Err("post cancelled; batch not committed".into());
        }
        Ok((
            Self {
                machine,
                lowering,
                post,
                decoder,
                session,
                sources: VecDeque::new(),
                source_starts: VecDeque::new(),
                arc_output: ArcOutput::default(),
                definition,
                indexed,
                finished: false,
            },
            first,
        ))
    }

    /// What the program rests on besides the machine's declaration, one
    /// sentence each (`PostEngine.premises`).
    pub fn premises(&self) -> Vec<String> {
        self.post.start_premise.iter().cloned().collect()
    }

    /// The decoded position, where the controller is, in the setup's
    /// coordinates.
    pub fn position_mm(&self) -> crate::motion::Vec3 {
        let words = self.decoder.position;
        self.indexed
            .as_ref()
            .map_or(words, |i| i.point_to_setup(words))
    }

    /// Write and decode events (motion ids renumbered after the decoded
    /// motions when `renumber`). Returns the blocks and decoded events.
    fn format(
        &mut self,
        events: &[Event],
        originals: &[Event],
        ranges: &[[f64; 2]],
        source_starts: &[Option<crate::motion::Vec3>],
        renumber: bool,
        cancel: &impl CancelSignal,
    ) -> Result<Formatted, String> {
        let mut blocks = Vec::with_capacity(events.len());
        let mut actual = Vec::with_capacity(events.len());
        let mut held = Vec::with_capacity(events.len());
        let mut next_id: Option<u64> = None;
        for (idx, (event, original)) in events.iter().zip(originals).enumerate() {
            if cancel.is_cancelled() {
                return Err("post cancelled; batch not committed".into());
            }
            let mut typed = event.clone();
            if let Event::Motion { motion } = &mut typed {
                if renumber {
                    let id = *next_id.get_or_insert(motion.id);
                    motion.id = id;
                }
                if motion.kind.is_rapid()
                    && motion.feed_mm_min.is_none()
                    && let Some(feed) = self.machine.traverse_feed_mm_min
                {
                    motion.feed_mm_min = Some(feed);
                }
            }
            match &typed {
                Event::Motion { motion } => {
                    self.post.operation = Some(motion.operation.clone());
                }
                // A cycle, and the spindle start before an operation's
                // first move, belong to the operation whose motion comes
                // next (a refusal of the spindle's direction names it, #582).
                Event::Cycle { .. } | Event::Spindle { .. } => {
                    if let Some(op) = events[idx + 1..].iter().find_map(|e| match e {
                        Event::Motion { motion } => Some(motion.operation.clone()),
                        _ => None,
                    }) {
                        self.post.operation = Some(op);
                    }
                }
                Event::Dwell { .. } => {
                    if self.post.operation.is_none()
                        && let Some(op) = events[idx + 1..].iter().find_map(|e| match e {
                            Event::Motion { motion } => Some(motion.operation.clone()),
                            _ => None,
                        })
                    {
                        self.post.operation = Some(op);
                    }
                }
                _ => {}
            }
            let mut source = original.clone();
            if let Some(i) = &self.indexed {
                typed = i.to_words(&typed)?;
                // An arc lowered to lines may have no plane in the words;
                // the post asks its source only whether it is a line.
                if let Ok(mapped) = i.to_words(&source) {
                    source = mapped;
                }
            }
            self.post.position_mm = Some(self.decoder.position);
            self.post.source_event = Some(source);
            self.post.close_to_mm = ranges
                .get(idx)
                .filter(|r| r[0] > 0. && r[1] == 1.)
                .and_then(|_| source_starts.get(idx).copied().flatten());
            self.post.circular_tolerance_reserve_mm = ranges
                .get(idx)
                .filter(|r| r[0] > 0. || r[1] < 1.)
                .and_then(|_| match (&typed, original) {
                    (Event::Motion { motion: piece }, Event::Motion { motion: orig })
                        if !matches!(piece.curve, Curve::Line { .. }) =>
                    {
                        Some(crate::post::endpoint_gap(&orig.curve))
                    }
                    _ => None,
                })
                .unwrap_or(0.);
            let placed = self.post.placed();
            let block = self.post.call(Hook::Event(&typed), 8);
            self.post.close_to_mm = None;
            self.post.circular_tolerance_reserve_mm = 0.;
            let block = block?;
            let decoded = if let Event::Probe { cycle, covers } = &typed {
                self.decoder.read_probe(&block, cycle, *covers)?
            } else {
                let context = context(&typed);
                self.decoder.marking_source = matches!(typed, Event::BeamMark { .. });
                self.decoder.read(&block, context.as_ref())?
            };
            let decoded = match &self.indexed {
                Some(i) => decoded
                    .iter()
                    .map(|e| i.to_setup(e))
                    .collect::<Result<Vec<_>, _>>()?,
                None => decoded,
            };
            if self.decoder.ended || self.decoder.tool_pending {
                return Err("event ended program or left a partial tool transition".into());
            }
            if renumber
                && matches!(typed, Event::Motion { .. })
                && decoded.iter().any(|e| matches!(e, Event::Motion { .. }))
                && let Some(id) = next_id.as_mut()
            {
                *id += 1;
            }
            // The post keeps placed axes as the machine check reads the
            // blocks: those the decoder held command no axis.
            self.post
                .hold_placed(Hook::Event(&typed), placed, &self.decoder.held);
            blocks.push(block);
            actual.push(decoded);
            held.push(self.decoder.held.clone());
        }
        Ok((blocks, actual, held))
    }

    /// `PostEngine._checked_format`: write a batch and `check` it. Where it
    /// is refused for words that, rounded, broke a feed limit the plan keeps,
    /// those moves are written once more, as fast as their words allow
    /// (`IntentChecker::slower_feeds`), and checked again.
    #[allow(clippy::too_many_arguments)]
    fn checked_format(
        &mut self,
        events: &[Event],
        originals: &[Event],
        ranges: &[[f64; 2]],
        source_starts: &[Option<crate::motion::Vec3>],
        renumber: bool,
        cancel: &impl CancelSignal,
        check: impl Fn(&mut IntentChecker, &Formatted) -> Result<Output, String>,
    ) -> Result<Output, String> {
        let before = (self.post.clone(), self.decoder.clone());
        let written = self.format(events, originals, ranges, source_starts, renumber, cancel)?;
        let refusal = match check(&mut self.session, &written) {
            Ok(out) => return Ok(out),
            Err(e) => e,
        };
        let step = self.machine.unit() * 10f64.powi(-(self.machine.decimals as i32));
        let Ok(feeds) = self.session.slower_feeds(events, &written.1, step) else {
            return Err(refusal);
        };
        if feeds.iter().all(Option::is_none) {
            return Err(refusal);
        }
        let mut slowed = events.to_vec();
        for (event, feed) in slowed.iter_mut().zip(feeds) {
            if let (Event::Motion { motion }, Some(_)) = (event, feed) {
                motion.feed_mm_min = feed;
            }
        }
        (self.post, self.decoder) = before;
        let again = self
            .format(&slowed, originals, ranges, source_starts, renumber, cancel)
            .and_then(|written| check(&mut self.session, &written));
        again.map_err(|e| if cancel.is_cancelled() { e } else { refusal })
    }

    /// `PostEngine.consume` (direct mode): at most 64 events, one chunk.
    pub fn consume(
        &mut self,
        events: &[Event],
        cancel: &impl CancelSignal,
    ) -> Result<Output, String> {
        if self.finished {
            return Err("generic post lifecycle: begin/finish".into());
        }
        if self.lowering.is_some() {
            return Err("lowering uses start/drain or consume_events".into());
        }
        if events.len() > 64 {
            return Err("post consume accepts at most 64 events".into());
        }
        self.checked_format(
            events,
            events,
            &[],
            &[],
            false,
            cancel,
            |session, (blocks, actual, held)| {
                session.consume_held(events, actual, blocks, held, cancel)
            },
        )
    }

    /// How a lowered source arc/helix is written, and where its native blocks end
    /// (`PostEngine._arc_output`, `post_lowering::longest_pieces`).
    fn arc_reason(&self, event: &Event) -> (Option<&'static str>, Option<Vec<f64>>) {
        let Event::Motion { motion } = event else {
            return (None, None);
        };
        let (Curve::Arc { sweep_rad, .. } | Curve::Helix { sweep_rad, .. }) = motion.curve else {
            return (None, None);
        };
        let Some(lowering) = self.lowering.as_ref().filter(|l| l.native_arcs) else {
            return (Some("lines_policy"), None);
        };
        let tolerance = self.post.geometry_tolerance_mm;
        let (true, Ok(prepared)) = (
            self.post.accepts_native_curve(&motion.curve),
            motion.curve.prepare(tolerance),
        ) else {
            return (Some("lines_machine"), None);
        };
        let closed = crate::post_lowering::closed_axes(&motion.curve).is_some();
        let source_gap = crate::post::endpoint_gap(&motion.curve);
        let start = self.decoder.position;
        let mut post = self.post.clone();
        // The exact words of one stretch, from where the one before it ended.
        // An error: the machine does not take the stretch as it is written.
        let planned = crate::post_lowering::plan_native_pieces(
            sweep_rad,
            self.machine.max_sweep_rad,
            lowering.max_segments_per_source,
            start,
            |range, position, closing| {
                let piece = crate::post_lowering::native_sub_curve(&prepared, range)?;
                let written = match &self.indexed {
                    Some(i) => {
                        let mut moved = motion.clone();
                        moved.curve = piece;
                        match i.to_words(&Event::Motion { motion: moved }) {
                            Ok(Event::Motion { motion }) => motion.curve,
                            // Not in one of the program's planes on the turned table.
                            _ => return Err("not in a plane of the program".into()),
                        }
                    }
                    None => piece,
                };
                if !post.accepts_native_curve(&written) {
                    return Err("not in a plane of the machine".into());
                }
                post.position_mm = Some(position);
                post.close_to_mm = (closed && closing).then_some(start);
                post.circular_tolerance_reserve_mm =
                    if range == [0., 1.] { 0. } else { source_gap };
                Ok(post.circular_values(&written).ok().map(|(end, _)| end))
            },
        );
        match planned {
            Ok(crate::post_lowering::NativePieces::Cuts(cuts)) => (Some("native"), Some(cuts)),
            Ok(crate::post_lowering::NativePieces::NoExactWords) => (Some("lines_precision"), None),
            Ok(crate::post_lowering::NativePieces::ExceedsSweepLimit) | Err(_) => {
                (Some("lines_machine"), None)
            }
        }
    }
    fn count(&mut self, reason: Option<&'static str>) {
        match reason {
            Some("native") => self.arc_output.native += 1,
            Some("lines_policy") => self.arc_output.lines_policy += 1,
            Some("lines_machine") => self.arc_output.lines_machine += 1,
            Some("lines_precision") => self.arc_output.lines_precision += 1,
            _ => {}
        }
    }
    /// `PostEngine._start_many`: start lowered sources, all or none.
    fn start_many(&mut self, events: Vec<Event>, cancel: &impl CancelSignal) -> Result<(), String> {
        let reasons: Vec<_> = events.iter().map(|e| self.arc_reason(e)).collect();
        let mut next = self.session.clone();
        for (event, (_, cuts)) in events.iter().zip(&reasons) {
            next.start_with(event.clone(), cuts.clone(), cancel)?;
        }
        self.session = next;
        for (reason, _) in reasons {
            self.count(reason);
        }
        let start_pos = self.decoder.position;
        for event in &events {
            self.source_starts
                .push_back(is_closed_curve(event).then_some(start_pos));
        }
        self.sources.extend(events);
        Ok(())
    }
    /// `PostEngine.drain`: format/decode/check at most 64 planned segments.
    fn drain(&mut self, cancel: &impl CancelSignal) -> Result<Output, String> {
        let preview = self.session.preview(64, cancel)?;
        let events: Vec<Event> = preview.iter().map(|p| p.event.clone()).collect();
        let ranges: Vec<[f64; 2]> = preview.iter().map(|p| p.source_fraction_interval).collect();
        let originals: Vec<Event> = preview
            .iter()
            .map(|p| {
                self.sources
                    .get(p.source)
                    .cloned()
                    .ok_or("lowered segment without its source")
            })
            .collect::<Result<_, _>>()?;
        let source_starts: Vec<Option<crate::motion::Vec3>> = preview
            .iter()
            .map(|p| self.source_starts.get(p.source).copied().flatten())
            .collect();
        let out = self.checked_format(
            &events,
            &originals,
            &ranges,
            &source_starts,
            true,
            cancel,
            |session, (blocks, actual, held)| {
                session.check_lowered_held(&ranges, actual, blocks, held, cancel)
            },
        )?;
        // Sources whose last segment was in this batch are complete.
        for _ in 0..ranges.iter().filter(|r| r[1] == 1.).count() {
            self.sources.pop_front();
            self.source_starts.pop_front();
        }
        Ok(out)
    }

    /// `PostEngine.consume_events` for a complete, finite event list: the
    /// same batches (at most 64 events, never ending inside a canned cycle).
    pub fn consume_events(
        &mut self,
        events: Vec<Event>,
        cancel: &impl CancelSignal,
        mut sink: impl FnMut(Output) -> Result<(), String>,
    ) -> Result<(), String> {
        if self.finished || self.session.has_pending() {
            return Err("drain pending source before consuming events".into());
        }
        let mut it = events.into_iter();
        let mut held: Option<Event> = None;
        if self.lowering.is_none() {
            loop {
                let mut batch = vec![];
                let mut covered = 0u32;
                while batch.len() < 64 {
                    if held.is_none() {
                        held = it.next();
                        if held.is_none() {
                            break;
                        }
                    }
                    if let Some(covers) = cycle_covers(held.as_ref().unwrap()) {
                        if covered > 0 {
                            return Err("a canned cycle starts inside another one".into());
                        }
                        if covers >= 64 {
                            return Err(format!(
                                "a canned cycle covering {covers} events cannot be checked in one batch (at most 63): post this hole as explicit moves (canned_cycle=False)"
                            ));
                        }
                        if batch
                            .len()
                            .saturating_add(covers as usize)
                            .saturating_add(1)
                            > 64
                        {
                            break;
                        }
                        covered = covers + 1;
                    }
                    batch.push(held.take().unwrap());
                    covered = covered.saturating_sub(1);
                }
                if covered > 0 {
                    return Err(format!(
                        "the events end inside a canned cycle ({covered} covered events missing)"
                    ));
                }
                if batch.is_empty() {
                    return Ok(());
                }
                sink(self.consume(&batch, cancel)?)?;
            }
        }
        let native_arcs = self.lowering.as_ref().is_some_and(|l| l.native_arcs);
        loop {
            if cancel.is_cancelled() {
                return Err("post cancelled; batch not committed".into());
            }
            let mut done = false;
            let mut batch: Vec<Event> = vec![];
            let mut covered = 0u32;
            while covered > 0 || self.sources.len() + batch.len() < 64 {
                let queued = !self.sources.is_empty() || !batch.is_empty();
                if held.is_none() {
                    held = it.next();
                    if held.is_none() {
                        if covered > 0 {
                            return Err(format!(
                                "the events end inside a canned cycle ({covered} covered events missing)"
                            ));
                        }
                        done = true;
                        break;
                    }
                }
                let event = held.as_ref().unwrap();
                if let Some(covers) = cycle_covers(event) {
                    if covered > 0 {
                        return Err("a canned cycle starts inside another one".into());
                    }
                    if queued {
                        break; // the cycle starts a batch of its own
                    }
                    if covers + 1 > 64 {
                        return Err(format!(
                            "a canned cycle covering {covers} events cannot be checked in one batch (at most 63): post this hole as explicit moves (canned_cycle=False)"
                        ));
                    }
                    covered = covers;
                    batch.push(held.take().unwrap());
                    continue;
                }
                if covered == 0
                    && queued
                    && (native_arcs && is_curve(event) || is_closed_curve(event))
                {
                    break;
                }
                batch.push(held.take().unwrap());
                covered = covered.saturating_sub(1);
            }
            let group = batch.first().is_some_and(|e| cycle_covers(e).is_some());
            if !batch.is_empty() {
                self.start_many(batch, cancel)?;
            }
            if self.session.has_pending() {
                let chunk = self.drain(cancel)?;
                if group && self.session.has_pending() {
                    return Err("a canned cycle and its covered moves did not fit one checked batch; post this hole as explicit moves (canned_cycle=False)".into());
                }
                sink(chunk)?;
            }
            if done {
                while self.session.has_pending() {
                    let chunk = self.drain(cancel)?;
                    sink(chunk)?;
                }
                return Ok(());
            }
        }
    }

    /// `PostEngine.finish`: the closing blocks, checked.
    pub fn finish(&mut self, cancel: &impl CancelSignal) -> Result<Output, String> {
        if self.finished || self.session.has_pending() {
            return Err("generic finish lifecycle: drain pending source".into());
        }
        self.post.position_mm = Some(self.decoder.position);
        let lines = self.post.call(Hook::Finish, 8)?;
        let actions = self.decoder.read(&lines, None)?;
        if !self.decoder.ended || !is_stop_or_off(&actions) {
            return Err(
                "finish needs stopped spindle/coolant and end; no extra motion/effects".into(),
            );
        }
        let out = self
            .session
            .finish_held(&lines, &self.decoder.held, cancel)?;
        self.finished = true;
        Ok(out)
    }
}

/// Which of the program's tools the machine's tool table does not hold, and
/// what to change (#582). `postprocessor._tool_table_mismatch`.
fn tool_table_mismatch(m: &super::Machine, tools: &[crate::tool::ToolAssembly]) -> String {
    let g = |v: f64| super::post::general_number(v);
    let missing: Vec<String> = tools
        .iter()
        .filter_map(|t| match m.tools.iter().find(|s| s.tool == t.id) {
            None => Some(format!("{} (not in the table)", t.id)),
            Some(s) if s.gauge_length_mm != t.gauge_length_mm => Some(format!(
                "{} (gauge length {} mm, the table has {} mm)",
                t.id,
                g(t.gauge_length_mm),
                g(s.gauge_length_mm)
            )),
            Some(_) => None,
        })
        .collect();
    let have: Vec<String> = m
        .tools
        .iter()
        .map(|s| format!("{} ({} mm)", s.tool, g(s.gauge_length_mm)))
        .collect();
    let have = if have.is_empty() {
        "none".to_string()
    } else {
        have.join(", ")
    };
    let message = format!(
        "the machine's tool table does not hold the program's tools {}; it holds {have}",
        missing.join(", ")
    );
    if !m.tool_changes && tools.len() > 1 {
        let ids: Vec<&str> = tools.iter().map(|t| t.id.as_str()).collect();
        return format!(
            "{message}. This machine changes no tools (tool_changes=False): post one tool per program, a setup for each tool ({})",
            ids.join(", ")
        );
    }
    format!(
        "{message}: add a ToolSetting for each tool, at its gauge length, to the machine's tools"
    )
}
