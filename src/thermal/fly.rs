//! Fly cutting: straight-edged holes in grids and rows, cut in straight
//! sweeps at one speed with the beam switched on and off on the move.
//!
//! Cut one by one, each hole of a grid costs a pierce, leads and a stop at
//! every corner. In thin sheet the beam cuts through at once, so the head
//! need not stop: it runs along the line that carries one edge of every hole
//! in a row, and the beam is on over the edges and off over the webs. The
//! other edges follow on their own lines. The head only ever moves straight,
//! at the cut's feed, so every edge is cut at the same speed from its first
//! point to its last.
//!
//! What can be cut so: holes whose kerf path is straight edges only, any
//! number of them in any direction (squares, slots with square ends,
//! triangles, hexagons). The kerf path of a hole runs inside it, so its
//! drawn corners stay sharp on the path and two sweeps cross at each. What
//! cannot: a round hole, a slot with round ends or a corner that sticks into
//! the hole (the kerf path rounds it). A straight sweep only touches a
//! circle; cutting it on the move needs a curved path between the holes,
//! which is not planned here. Such a hole is refused by name.
//!
//! Each sweep starts `v^2 / 2a` before its first edge and ends as far past its
//! last, `v` the feed and `a` the declared acceleration along the sweep: the
//! distance a machine that accelerates at `a` needs to reach `v` and to stop
//! (GRBL: `$120`-`$122`, mm/sec^2; LinuxCNC: MAX_ACCELERATION). The beam is off
//! over both.
//!
//! Where the beam switches is where the controller starts the next move:
//! GRBL 1.1 changes the laser "instantaneously" with each move, "without
//! stopping" (Grbl v1.1 Laser Mode); LinuxCNC 2.9 "at the beginning of the
//! next motion command" (M67). Neither documents a delay a program could
//! take back, so the on and off points are the edges' own ends, unshifted.
//! How late LinuxCNC can be within its servo cycle is the machine's
//! declaration and is held against the output tolerance when the program is
//! posted (`post_intent`).
//!
//! `check` rebuilds the cut from the finished steps alone: where the beam is
//! on, at what power and feed, and how far the head ran before and after. It
//! is compared with the holes' own edges, not with the sweeps.
use super::{Step, features::Setting};
use crate::{
    motion::{Curve, Event, MoveKind, Vec3},
    stock::CancelSignal,
};
use serde::{Deserialize, Serialize};

type P2 = [f64; 2];

/// Holes cut in straight sweeps. Every value is the caller's.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlyCut {
    /// The holes to cut so, as (part, hole). Without it: every hole.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holes: Option<Vec<[usize; 2]>>,
    /// The machine's acceleration along a sweep.
    pub acceleration_mm_s2: f64,
    /// The longest stretch flown with the beam off between two edges; a
    /// longer one ends the sweep, and the head goes on at the rapid. Without
    /// it one sweep takes a whole line.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gap_mm: Option<f64>,
}

/// The sweeps, measured on the finished moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct FlyCutReport {
    pub holes: usize,
    pub sweeps: usize,
    /// Times the beam comes on, on the move.
    pub switched_on: usize,
    pub cut_length_mm: f64,
    /// Travel at the cut's feed with the beam off: run-ups, webs, run-outs.
    pub dark_length_mm: f64,
}

/// One straight edge of a hole's kerf path.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Edge {
    pub a: P2,
    pub b: P2,
    pub setting: Setting,
}

/// One pass of the head.
pub(crate) struct Sweep {
    pub setting: Setting,
    /// Where the run-up starts and the run-out ends.
    pub start: P2,
    pub end: P2,
    /// The stretches cut, in order, in the direction of travel.
    pub cuts: Vec<(P2, P2)>,
    /// The edges it cuts (indices of those given).
    pub edges: Vec<usize>,
}

/// A line that carries edges cut at one setting: a point of it, its
/// direction, and each edge's stretch along it.
struct Line {
    at: P2,
    along: P2,
    setting: Setting,
    spans: Vec<(f64, f64, usize)>,
}

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn distance(a: P2, b: P2) -> f64 {
    metallic::hypot(a[0] - b[0], a[1] - b[1])
}

/// The distance to reach `feed` from rest, or to stop from it.
fn run_mm(feed_mm_min: f64, acceleration_mm_s2: f64) -> f64 {
    let speed = feed_mm_min / 60.;
    speed * speed / (2. * acceleration_mm_s2)
}

impl FlyCut {
    pub(crate) fn validate(&self) -> Result<(), String> {
        let a = self.acceleration_mm_s2;
        if !(a.is_finite() && a > 0. && a <= 1e9) {
            return Err(format!(
                "fly_cut: acceleration_mm_s2 {a} must be positive (the machine's own along a sweep: GRBL $120 to $122, LinuxCNC MAX_ACCELERATION; the run-up is worked out from it)"
            ));
        }
        if let Some(gap) = self.max_gap_mm
            && !(gap.is_finite() && gap > 0. && gap <= 1e6)
        {
            return Err(format!(
                "fly_cut: max_gap_mm {gap} must be positive (the longest stretch flown with the beam off between two edges)"
            ));
        }
        if self.holes.as_ref().is_some_and(Vec::is_empty) {
            return Err(
                "fly_cut: holes names none; give (part, hole) pairs, or leave holes out for every hole"
                    .into(),
            );
        }
        Ok(())
    }
}

/// The direction of an edge as its line's, the same for both ways along it:
/// towards +X, or +Y where it is vertical. An edge along an axis up to
/// rounding gets the axis itself, so every point of its sweep has the same
/// coordinate across it.
fn direction(a: P2, b: P2) -> P2 {
    let length = distance(a, b);
    let u = [(b[0] - a[0]) / length, (b[1] - a[1]) / length];
    if u[0].abs() < 1e-9 {
        [0., 1.]
    } else if u[1].abs() < 1e-9 {
        [1., 0.]
    } else if u[0] < 0. {
        [-u[0], -u[1]]
    } else {
        u
    }
}

/// The sweeps that cut `edges`, from a head standing at `from`: edges on one
/// line (within `guard` of it) at one power and feed are one line's; lines of
/// one direction follow each other across the sheet, each from its nearer
/// end. Edges are longer than `guard` many times over (the caller's check).
pub(crate) fn plan(
    edges: &[Edge],
    fly: &FlyCut,
    from: P2,
    guard: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Sweep>, String> {
    let mut lines: Vec<Line> = vec![];
    for (k, e) in edges.iter().enumerate() {
        if k % 256 == 0 && cancel.is_cancelled() {
            return Err("thermal cut planning cancelled".into());
        }
        let on = |l: &Line, p: P2| cross(l.along, sub(p, l.at)).abs() <= guard;
        let found = lines
            .iter()
            .position(|l| l.setting == e.setting && on(l, e.a) && on(l, e.b));
        let index = found.unwrap_or_else(|| {
            lines.push(Line {
                at: e.a,
                along: direction(e.a, e.b),
                setting: e.setting,
                spans: vec![],
            });
            lines.len() - 1
        });
        let line = &mut lines[index];
        let t = [e.a, e.b].map(|p| dot(sub(p, line.at), line.along));
        line.spans.push((t[0].min(t[1]), t[0].max(t[1]), k));
    }
    // A direction as a whole number, so that rounding does not part two
    // lines of the same one; then across the sheet.
    let turn = |l: &Line| (l.along[1] * 1e6).round() as i64;
    let across = |l: &Line| cross(l.along, l.at);
    lines.sort_by(|a, b| turn(a).cmp(&turn(b)).then(across(a).total_cmp(&across(b))));
    let mut sweeps = vec![];
    let mut at = from;
    let mut first = 0;
    while first < lines.len() {
        let same = lines[first..]
            .iter()
            .take_while(|l| turn(l) == turn(&lines[first]))
            .count();
        let mut group: Vec<&Line> = lines[first..first + same].iter().collect();
        first += same;
        let away = |l: &Line| cross(l.along, sub(at, l.at)).abs();
        if away(group[same - 1]) < away(group[0]) {
            group.reverse();
        }
        for line in group {
            let mut spans = line.spans.clone();
            spans.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.2.cmp(&b.2)));
            // Stretches cut: edges that meet end to end on the line are one.
            let mut cuts: Vec<(f64, f64, Vec<usize>)> = vec![];
            for (a, b, k) in spans {
                match cuts.last_mut() {
                    Some(last) if a <= last.1 + guard => {
                        last.1 = last.1.max(b);
                        last.2.push(k);
                    }
                    _ => cuts.push((a, b, vec![k])),
                }
            }
            let point = |t: f64| {
                [
                    line.at[0] + t * line.along[0],
                    line.at[1] + t * line.along[1],
                ]
            };
            let (low, high) = (cuts[0].0, cuts[cuts.len() - 1].1);
            let backwards = distance(at, point(high)) < distance(at, point(low));
            let way = if backwards {
                cuts.reverse();
                for cut in &mut cuts {
                    std::mem::swap(&mut cut.0, &mut cut.1);
                }
                -1.
            } else {
                1.
            };
            let run = way * run_mm(line.setting.feed_mm_min, fly.acceleration_mm_s2);
            let mut rest = &cuts[..];
            while !rest.is_empty() {
                let count = 1 + rest
                    .windows(2)
                    .take_while(|w| {
                        fly.max_gap_mm
                            .is_none_or(|gap| (w[1].0 - w[0].1).abs() <= gap)
                    })
                    .count();
                let (own, later) = rest.split_at(count);
                rest = later;
                let sweep = Sweep {
                    setting: line.setting,
                    start: point(own[0].0 - run),
                    end: point(own[count - 1].1 + run),
                    cuts: own.iter().map(|c| (point(c.0), point(c.1))).collect(),
                    edges: own.iter().flat_map(|c| c.2.iter().copied()).collect(),
                };
                at = sweep.end;
                sweeps.push(sweep);
            }
        }
    }
    Ok(sweeps)
}

/// A straight move of the head, if there is one to make.
fn go(out: &mut Vec<Step>, pos: &mut Vec3, to: Vec3, kind: MoveKind, feed: Option<f64>) {
    if *pos != to {
        out.push(Step::Move(
            Curve::Line {
                start: *pos,
                end: to,
            },
            kind,
            feed,
        ));
        *pos = to;
    }
}

/// A sweep's moves and beam events from `pos`: the rapid to the run-up's
/// start, the beam armed dark there, the run-up, the edges with the beam on
/// and the webs between them with it off, the run-out, the beam off.
/// `z_travel`: the height travelled at where the program moves Z.
pub(super) fn steps(
    sweep: &Sweep,
    z_cut: f64,
    z_travel: Option<f64>,
    pos: &mut Vec3,
) -> Vec<Step> {
    let mut out = vec![];
    let power = |power_percent: f64| Step::Event(Event::BeamPower { power_percent });
    let at = |p: P2, z: f64| [p[0], p[1], z];
    if let Some(z) = z_travel {
        // Up where the head stands (it may stand higher), then over.
        let z = z.max(pos[2]);
        let up = [pos[0], pos[1], z];
        go(&mut out, pos, up, MoveKind::Rapid, None);
        go(&mut out, pos, at(sweep.start, z), MoveKind::Rapid, None);
    }
    go(&mut out, pos, at(sweep.start, z_cut), MoveKind::Rapid, None);
    let feed = Some(sweep.setting.feed_mm_min);
    for &(a, b) in &sweep.cuts {
        out.push(power(0.));
        go(&mut out, pos, at(a, z_cut), MoveKind::Rapid, feed);
        out.push(power(sweep.setting.power_percent));
        go(&mut out, pos, at(b, z_cut), MoveKind::Cut, feed);
    }
    out.push(power(0.));
    go(&mut out, pos, at(sweep.end, z_cut), MoveKind::Rapid, feed);
    out.push(Step::Event(Event::Beam { power_percent: 0. }));
    if let Some(z) = z_travel {
        go(&mut out, pos, at(sweep.end, z), MoveKind::Rapid, None);
    }
    out
}

/// A stretch the beam was on over, at its power and feed, read back.
struct Lit {
    a: P2,
    b: P2,
    setting: Setting,
}

/// The sweeps' steps read back as a controller would run them, and proven to
/// cut the holes' edges and nothing else: apart from `plan`, whose sweeps it
/// never sees.
///
/// - The beam is on only over cuts and off over every other move.
/// - Between arming the beam and turning it off the head runs one straight
///   line one way at one feed, so it never has a reason to slow down.
/// - Before the first cut and after the last it runs at least the distance
///   the acceleration needs, with the beam off.
/// - Every edge lies in one stretch the beam was on over, at the edge's own
///   power and feed, from end to end; and the stretches are together no
///   longer than the edges, so the beam was on nowhere else.
pub(super) fn check(
    steps: &[Step],
    edges: &[Edge],
    acceleration_mm_s2: f64,
    guard: f64,
) -> Result<FlyCutReport, String> {
    let wrong = |what: &str| {
        format!("the fly-cut sweeps read back {what}; this is a planner defect: report it")
    };
    let mut report = FlyCutReport::default();
    let mut lit: Vec<Lit> = vec![];
    // The beam's power (none: off), the sweep's direction and feed, whether
    // it has cut yet, and the way run dark since it was armed or last cut.
    let mut power: Option<f64> = None;
    let mut course: Option<(P2, f64)> = None;
    let mut has_cut = false;
    let mut dark = 0.;
    for step in steps {
        match step {
            Step::Event(Event::BeamPower { power_percent }) => {
                if power.is_none() && *power_percent != 0. {
                    return Err(wrong("fire the beam at rest"));
                }
                power = Some(*power_percent);
            }
            Step::Event(Event::Beam { power_percent }) if *power_percent == 0. => {
                let needed = course.map_or(0., |(_, feed)| run_mm(feed, acceleration_mm_s2));
                if power != Some(0.) || !has_cut || dark < needed - guard {
                    return Err(wrong("stop before the beam is off and the run-out made"));
                }
                (power, course, has_cut, dark) = (None, None, false, 0.);
                report.sweeps += 1;
            }
            Step::Move(Curve::Line { start, end }, kind, feed) => {
                let (a, b) = ([start[0], start[1]], [end[0], end[1]]);
                let Some(level) = power else {
                    if *kind == MoveKind::Rapid && feed.is_none() {
                        continue;
                    }
                    return Err(wrong("feed a move with the beam off"));
                };
                let (Some(feed), true) = (*feed, start[2] == end[2]) else {
                    return Err(wrong("leave the cut height or the feed inside a sweep"));
                };
                let length = distance(a, b);
                let (way, steady) =
                    *course.get_or_insert_with(|| (sub(b, a).map(|v| v / length), feed));
                if feed != steady
                    || cross(way, sub(b, a)).abs() > guard
                    || dot(way, sub(b, a)) <= 0.
                {
                    return Err(wrong("turn or change feed inside a sweep"));
                }
                match (level > 0., kind) {
                    (false, MoveKind::Rapid) => {
                        dark += length;
                        report.dark_length_mm += length;
                    }
                    (true, MoveKind::Cut) => {
                        if !has_cut && dark < run_mm(feed, acceleration_mm_s2) - guard {
                            return Err(wrong("cut before the head is up to speed"));
                        }
                        (has_cut, dark) = (true, 0.);
                        report.switched_on += 1;
                        report.cut_length_mm += length;
                        lit.push(Lit {
                            a,
                            b,
                            setting: Setting {
                                power_percent: level,
                                feed_mm_min: feed,
                            },
                        });
                    }
                    _ => return Err(wrong("have the beam on over a web, or off over an edge")),
                }
            }
            _ => return Err(wrong("hold something other than sweeps")),
        }
    }
    if power.is_some() {
        return Err(wrong("end with the beam armed"));
    }
    let mut wanted = 0.;
    for e in edges {
        wanted += distance(e.a, e.b);
        // Both ends within two guards of the stretch: one for the line it
        // was put on, one for the join of two edges along it.
        let holds = |l: &Lit, p: P2| {
            let (v, w) = (sub(l.b, l.a), sub(p, l.a));
            let length = distance(l.a, l.b);
            let t = dot(v, w) / length;
            (-2. * guard..=length + 2. * guard).contains(&t)
                && cross(v, w).abs() <= 2. * guard * length
        };
        if !lit
            .iter()
            .any(|l| l.setting == e.setting && holds(l, e.a) && holds(l, e.b))
        {
            return Err(wrong(&format!(
                "leave the edge from ({:.3}, {:.3}) to ({:.3}, {:.3}) uncut at its power and feed",
                e.a[0], e.a[1], e.b[0], e.b[1]
            )));
        }
    }
    if (report.cut_length_mm - wanted).abs() > 4. * guard * (edges.len() + 1) as f64 {
        return Err(wrong("cut more or less than the holes' edges"));
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SETTING: Setting = Setting {
        power_percent: 80.,
        feed_mm_min: 6000.,
    };
    const GUARD: f64 = 1.6e-4;

    /// The edges of closed polygons.
    fn edges(holes: &[Vec<P2>]) -> Vec<Edge> {
        holes
            .iter()
            .flat_map(|h| {
                (0..h.len()).map(move |k| Edge {
                    a: h[k],
                    b: h[(k + 1) % h.len()],
                    setting: SETTING,
                })
            })
            .collect()
    }
    /// A grid of squares of side 6 every 10 mm.
    fn grid(columns: usize, rows: usize) -> Vec<Vec<P2>> {
        (0..columns * rows)
            .map(|k| {
                let (x, y) = (10. * (k % columns) as f64, 10. * (k / columns) as f64);
                vec![[x, y], [x + 6., y], [x + 6., y + 6.], [x, y + 6.]]
            })
            .collect()
    }
    fn fly() -> FlyCut {
        FlyCut {
            holes: None,
            acceleration_mm_s2: 1000.,
            max_gap_mm: None,
        }
    }
    fn sweeps(edges: &[Edge], fly: &FlyCut) -> Vec<Sweep> {
        plan(edges, fly, [0., 0.], GUARD, &|| false).unwrap()
    }
    fn all_steps(sweeps: &[Sweep], z_travel: Option<f64>) -> Vec<Step> {
        let mut pos = [0., 0., 7.];
        sweeps
            .iter()
            .flat_map(|s| steps(s, 7., z_travel, &mut pos))
            .collect()
    }

    #[test]
    fn a_grid_is_two_lines_per_row_and_column_with_the_run_up_worked_out_by_hand() {
        // 4 x 3 squares: 3 rows and 4 columns, two lines each: 14 sweeps.
        let e = edges(&grid(4, 3));
        let s = sweeps(&e, &fly());
        assert_eq!(s.len(), 14);
        // 6000 mm/min is 100 mm/s; at 1000 mm/s^2 that takes
        // 100^2 / 2000 = 5 mm.
        let first = &s[0];
        assert_eq!((first.start, first.end), ([-5., 0.], [41., 0.]));
        assert_eq!(first.cuts.len(), 4);
        for (k, (a, b)) in first.cuts.iter().enumerate() {
            let x = 10. * k as f64;
            assert_eq!((*a, *b), ([x, 0.], [x + 6., 0.]));
        }
        // The next line of the row is flown back.
        assert_eq!((s[1].start, s[1].end), ([41., 6.], [-5., 6.]));
        let steps = all_steps(&s, None);
        let report = check(&steps, &e, 1000., GUARD).unwrap();
        assert_eq!((report.sweeps, report.switched_on), (14, 48));
        assert!((report.cut_length_mm - 48. * 6.).abs() < 1e-9);
        // Per row line 5 + 3 x 4 + 5, per column line 5 + 2 x 4 + 5.
        assert!((report.dark_length_mm - (6. * 22. + 8. * 18.)).abs() < 1e-9);
        // Moving Z itself, the program travels above and sweeps below.
        let lifted = all_steps(&s, Some(20.));
        assert_eq!(check(&lifted, &e, 1000., GUARD).unwrap(), report);
        for step in &lifted {
            if let Step::Move(c, _, feed) = step {
                let flat = c.start()[2] == c.end()[2] && c.start()[2] == 20.;
                let sideways = c.start()[..2] != c.end()[..2];
                assert!(feed.is_some() || !sideways || flat, "{c:?}");
            }
        }
    }

    #[test]
    fn a_gap_longer_than_declared_ends_the_sweep() {
        let mut holes = grid(2, 1);
        holes.push(vec![[100., 0.], [106., 0.], [106., 6.], [100., 6.]]);
        let e = edges(&holes);
        let limited = FlyCut {
            max_gap_mm: Some(4.),
            ..fly()
        };
        // The webs of 4 mm are flown (the limit is inside), the 84 mm not.
        let s = sweeps(&e, &limited);
        let rows: Vec<usize> = s
            .iter()
            .filter(|s| s.start[1] == s.end[1])
            .map(|s| s.cuts.len())
            .collect();
        assert_eq!(rows.iter().sum::<usize>(), 6);
        assert_eq!(rows.len(), 4);
        check(&all_steps(&s, None), &e, 1000., GUARD).unwrap();
        // Without the limit each line is one sweep.
        let whole = sweeps(&e, &fly());
        assert_eq!(whole.iter().filter(|s| s.start[1] == s.end[1]).count(), 2);
    }

    #[test]
    fn slanted_edges_and_different_settings_get_their_own_lines() {
        // Triangles in a row: two slanted edges each, no two on one line.
        let up = |x: f64| vec![[x, 0.], [x + 6., 0.], [x + 3., 4.]];
        let mut e = edges(&[up(0.), up(10.), up(20.)]);
        let s = sweeps(&e, &fly());
        assert_eq!(s.len(), 1 + 6);
        check(&all_steps(&s, None), &e, 1000., GUARD).unwrap();
        // The middle one at another feed: its bottom edge leaves the line.
        for edge in &mut e[3..6] {
            edge.setting.feed_mm_min = 3000.;
        }
        let s = sweeps(&e, &fly());
        assert_eq!(s.len(), 2 + 6);
        check(&all_steps(&s, None), &e, 1000., GUARD).unwrap();
        // 50 mm/s needs a quarter of the run-up: 1.25 mm.
        let slow = s.iter().find(|s| s.setting.feed_mm_min == 3000.).unwrap();
        let (a, _) = slow.cuts[0];
        assert!((distance(slow.start, a) - 1.25).abs() < 1e-9);
    }

    #[test]
    fn edges_that_meet_end_to_end_are_one_stretch() {
        // A square drawn with a point in the middle of its bottom edge.
        let e = edges(&[vec![[0., 0.], [3., 0.], [6., 0.], [6., 6.], [0., 6.]]]);
        let s = sweeps(&e, &fly());
        assert_eq!(s.len(), 4);
        let report = check(&all_steps(&s, None), &e, 1000., GUARD).unwrap();
        assert_eq!(report.switched_on, 4);
    }

    #[test]
    fn the_reading_back_finds_what_a_wrong_sweep_would_do() {
        let e = edges(&grid(3, 1));
        let good = || all_steps(&sweeps(&e, &fly()), None);
        assert!(check(&good(), &e, 1000., GUARD).is_ok());
        let fault = |steps: &[Step], acceleration: f64| {
            check(steps, &e, acceleration, GUARD).unwrap_err()
        };
        // A machine that accelerates more slowly than the run-up allows for.
        assert!(fault(&good(), 900.).contains("up to speed"));
        // The beam left on over a web.
        let mut steps = good();
        let web = steps
            .iter()
            .enumerate()
            .filter(|(_, s)| {
                matches!(s, Step::Event(Event::BeamPower { power_percent }) if *power_percent == 0.)
            })
            .nth(1)
            .unwrap()
            .0;
        steps.remove(web);
        assert!(fault(&steps, 1000.).contains("over a web"));
        // An edge at another power, one cut short, one moved off its line.
        for change in 0..3 {
            let mut steps = good();
            let first = steps
                .iter()
                .position(|s| matches!(s, Step::Move(_, MoveKind::Cut, _)))
                .unwrap();
            if change == 0 {
                steps[first - 1] = Step::Event(Event::BeamPower { power_percent: 70. });
            } else if let Step::Move(Curve::Line { start, end }, ..) = &mut steps[first] {
                if change == 1 {
                    end[0] -= 0.01;
                } else {
                    start[1] += 0.01;
                    end[1] += 0.01;
                }
            }
            assert!(fault(&steps, 1000.).contains("uncut"), "{change}");
        }
        // A hole nobody asked for.
        let more = edges(&grid(4, 1));
        let extra = all_steps(&sweeps(&more, &fly()), None);
        assert!(fault(&extra, 1000.).contains("more or less"));
        // No run-out: the last dark move is missing.
        let mut steps = good();
        let last = steps
            .iter()
            .rposition(|s| matches!(s, Step::Move(_, MoveKind::Rapid, Some(_))))
            .unwrap();
        steps.remove(last);
        assert!(fault(&steps, 1000.).contains("run-out"));
    }

    #[test]
    fn values_are_declared() {
        let bad = |fly: FlyCut| fly.validate().unwrap_err();
        assert!(fly().validate().is_ok());
        assert!(
            bad(FlyCut {
                acceleration_mm_s2: 0.,
                ..fly()
            })
            .contains("acceleration_mm_s2")
        );
        assert!(
            bad(FlyCut {
                max_gap_mm: Some(-1.),
                ..fly()
            })
            .contains("max_gap_mm")
        );
        assert!(
            bad(FlyCut {
                holes: Some(vec![]),
                ..fly()
            })
            .contains("names none")
        );
    }
}
