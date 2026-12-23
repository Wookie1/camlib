//! Turning with an insert known only within a range (#336), against exact
//! inserts of the range.
//!
//! `Exact` is one insert, written from its definition: a circle and two
//! straight sides tangent to it, their far ends joined. What it leaves is the
//! least radius of its outline over the path, searched along the path. None
//! of the module's own geometry is used. Other checks are numbers worked by
//! hand, or the ordinary move kernel run with an exact insert.
use super::{
    ops::{TurnReplay, TurningJob},
    range::{InsertRange, MoveBounds, RangeDatum, RangeReplay, SideTurns, bounds},
    stock::TurnSide,
    tool::{Hand, Holder, Insert},
};
use crate::motion::{Curve, Event, Motion, MoveKind, Plane};
use serde_json::{Value, json};
use std::{collections::BTreeMap, f64::consts::FRAC_PI_2, sync::atomic::AtomicBool};

type P2 = [f64; 2];

/// 80 degree inserts at 95 degrees: the outside tool's nose radius and side
/// length, and the boring bar's.
const OUTSIDE: P2 = [0.8, 12.];
const INSIDE: P2 = [0.4, 6.];

fn dir(degrees: f64) -> P2 {
    let a = degrees.to_radians();
    [a.cos(), a.sin()]
}
fn along(p: P2, d: P2, l: f64) -> P2 {
    [p[0] + l * d[0], p[1] + l * d[1]]
}

/// A tool of the tests: its side and hand, its seat's rake, and its insert's
/// clearance and thickness.
#[derive(Clone, Copy)]
struct Tool {
    inner: bool,
    hand: Hand,
    rake: f64,
    clearance: f64,
    thickness: f64,
}
const PLAIN: Tool = Tool {
    inner: false,
    hand: Hand::Right,
    rake: 0.,
    clearance: 7.,
    thickness: 3.,
};
const BAR: Tool = Tool {
    inner: true,
    clearance: 11.,
    thickness: 1.5,
    ..PLAIN
};

impl Tool {
    fn size(&self) -> P2 {
        if self.inner { INSIDE } else { OUTSIDE }
    }
    fn json(&self, radius: f64, turns: P2) -> Value {
        let [drawn, length] = self.size();
        let side = if self.inner {
            TurnSide::Inner
        } else {
            TurnSide::Outer
        };
        // The holder is the drawn insert's.
        let nominal = Insert::iso_turning(80., 95., length, drawn).unwrap();
        let (width, y, offset) = if self.inner {
            (8., [-1.5, 1.], 1.)
        } else {
            (20., [-10., 2.], 0.)
        };
        let holder = Holder::rectangle(&nominal, drawn, side, width, 100., offset).unwrap();
        let insert =
            Insert::iso_turning(80. + turns[0] + turns[1], 95. - turns[0], length, radius).unwrap();
        json!({
            "tool": {
                "id": "t", "insert": insert, "nose_radius_mm": radius, "side": side,
                "hand": self.hand, "holder": holder,
                "body": {
                    "insert": {
                        "insert_thickness_mm": self.thickness,
                        "insert_clearance_deg": self.clearance,
                        "rake_deg": self.rake, "inclination_deg": 0.0, "edge_deg": 5.0,
                    },
                    "holder_y_mm": y, "bar_axis_y_mm": 0.0,
                },
            },
            "number": 1, "offset": 1,
        })
    }
    /// A job whose program moves the nose centre. Outside: a Ø40 bar for the
    /// drawing `part`; inside: a tube with a Ø18 hole for a bore `part`.
    fn job(&self, radius: f64, turns: P2, part: &[[f64; 3]]) -> TurningJob {
        let mut job = json!({
            "id": "range",
            "stock": {"version": 1, "units": "mm", "z_min_mm": -60.0, "z_max_mm": 2.0,
                      "outer_radius_mm": 20.0, "cell_mm": 0.25, "max_cells": 10000},
            "part": {"points": part},
            "chuck_z_mm": -50.0,
            "tools": [self.json(radius, turns)],
            "operations": [],
            "initial_position_mm": [60.0, 40.0],
            "clearance_mm": 2.0,
            "tolerance_mm": 1e-3,
            "controlled_point": "nose_center",
        });
        if self.inner {
            job["stock"]["bore_radius_mm"] = json!(HOLE);
            job["part"] =
                json!({"points": [[0.0, 0.0, 0.0], [18.0, 0.0, 0.0], [18.0, -40.0, 0.0]]});
            job["bore"] = json!({"points": part});
        }
        serde_json::from_value(job).unwrap()
    }
    /// The work's radius and z to the tool's drawing: x away from the
    /// material, z against the feed.
    fn signs(&self) -> P2 {
        [
            if self.inner { -1. } else { 1. },
            if self.hand == Hand::Left { -1. } else { 1. },
        ]
    }
}
const HOLE: f64 = 9.;
/// Drawings well clear of the test cuts.
const PIN: [[f64; 3]; 3] = [[0., 0., 0.], [2., 0., 0.], [2., -40., 0.]];
const WIDE: [[f64; 3]; 2] = [[17., 0., 0.], [17., -40., 0.]];

/// One insert, in its drawing (x, z) about the drawn insert's nose centre.
struct Exact {
    radius: f64,
    center: P2,
    ends: P2,
    sides: [[P2; 2]; 3],
}

impl Exact {
    /// Opened by `turns` degrees, its sides `length` long; touched off, its
    /// circle touches the drawn one's two gauge lines.
    fn new(drawn: f64, radius: f64, turns: P2, length: f64, touch: bool) -> Self {
        let (major, minor) = (5. - turns[0], 85. + turns[1]);
        let center = if touch { [radius - drawn; 2] } else { [0., 0.] };
        let t = [
            along(center, dir(major - 90.), radius),
            along(center, dir(minor + 90.), radius),
        ];
        let (a, b) = (
            along(t[0], dir(major), length),
            along(t[1], dir(minor), length),
        );
        let z = [a[1], b[1], center[1] - radius, center[1] + radius];
        Exact {
            radius,
            center,
            ends: [
                z.iter().copied().fold(f64::INFINITY, f64::min),
                z.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            ],
            sides: [[t[0], a], [t[1], b], [a, b]],
        }
    }
    /// The outline's least x at z (infinite where it has none).
    fn low(&self, z: f64) -> f64 {
        let dz = z - self.center[1];
        let mut low = if dz.abs() <= self.radius {
            self.center[0] - (self.radius * self.radius - dz * dz).max(0.).sqrt()
        } else {
            f64::INFINITY
        };
        for [p, q] in self.sides {
            if p[1].min(q[1]) <= z && z <= p[1].max(q[1]) && p[1] != q[1] {
                low = low.min(p[0] + (z - p[1]) / (q[1] - p[1]) * (q[0] - p[0]));
            }
        }
        low
    }
    /// The least x swept at z while the drawn nose centre follows `path`
    /// (t in 0..1): the best of many instants, then closer about it.
    fn swept(&self, path: &dyn Fn(f64) -> P2, z: f64) -> f64 {
        let at = |t: f64| {
            let c = path(t);
            c[0] + self.low(z - c[1])
        };
        let n = 60;
        let best = (0..=n)
            .map(|k| k as f64 / n as f64)
            .min_by(|a, b| at(*a).total_cmp(&at(*b)))
            .unwrap();
        let (mut lo, mut hi) = (
            (best - 1. / n as f64).max(0.),
            (best + 1. / n as f64).min(1.),
        );
        for _ in 0..45 {
            let (a, b) = (lo + (hi - lo) / 3., hi - (hi - lo) / 3.);
            let (low, high) = (at(a), at(b));
            // Where neither reaches z, toward the instant that does.
            let left = if low.is_infinite() && high.is_infinite() {
                best < (lo + hi) / 2.
            } else {
                low <= high
            };
            if left { hi = b } else { lo = a }
        }
        at(best).min(at((lo + hi) / 2.))
    }
}

/// A path of the nose centre, (z, r) at t in 0..1.
#[derive(Clone, Copy, Debug)]
enum Path {
    Line(P2, P2),
    /// Centre, radius, first angle (from +z toward +r) and sweep.
    Arc(P2, f64, f64, f64),
}
impl Path {
    fn at(&self, t: f64) -> P2 {
        match *self {
            Path::Line(a, b) => [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])],
            Path::Arc(c, r, a, sweep) => {
                let w = a + t * sweep;
                [c[0] + r * w.cos(), c[1] + r * w.sin()]
            }
        }
    }
    /// The move, displaced by `by` ((z, r)).
    fn motion(&self, kind: MoveKind, by: P2) -> Motion {
        let xz = |p: P2| [p[1] + by[1], 0., p[0] + by[0]];
        let (start, end) = (xz(self.at(0.)), xz(self.at(1.)));
        Motion {
            id: 1,
            operation: "cut".into(),
            tool: "t".into(),
            kind,
            curve: match *self {
                Path::Line(..) => Curve::Line { start, end },
                Path::Arc(c, _, _, sweep) => Curve::Arc {
                    start,
                    end,
                    center: xz(c),
                    plane: Plane::Xz,
                    sweep_rad: sweep,
                },
            },
            feed_mm_min: (kind != MoveKind::Rapid).then_some(100.),
            axis: Default::default(),
        }
    }
}

fn range(radii: P2, sides: Option<[P2; 2]>, touch: bool) -> InsertRange {
    InsertRange {
        nose_radius_mm: radii,
        sides: sides.map(|[major_deg, minor_deg]| SideTurns {
            major_deg,
            minor_deg,
        }),
        datum: if touch {
            RangeDatum::TouchOff
        } else {
            RangeDatum::NoseCenter
        },
        measured_by: "a synthetic range for this test".into(),
    }
}
fn ranges(range: InsertRange) -> BTreeMap<String, InsertRange> {
    BTreeMap::from([("t".to_string(), range)])
}

/// Radii about the drawn one, corners and between, and side turns.
const WIDTH: f64 = 0.1;
const TURN: f64 = 0.5;
fn samples(drawn: f64) -> Vec<(f64, P2)> {
    let mut out = vec![];
    for k in [-1., -0.55, 0., 0.3, 1.] {
        for turns in [[-TURN, -TURN], [TURN, TURN], [0.2, -0.1], [-TURN, TURN]] {
            out.push((drawn + k * WIDTH, turns));
        }
    }
    out
}

/// Bound `path` for the whole range and compare every stock bin with every
/// sampled insert. Returns the most the bound leaves above the worst sampled
/// insert over the bins inside `window`.
fn compare(tool: Tool, path: Path, touch: bool, window: P2) -> f64 {
    let [drawn, length] = tool.size();
    let part: &[[f64; 3]] = if tool.inner { &WIDE } else { &PIN };
    let limits = range(
        [drawn - WIDTH, drawn + WIDTH],
        Some([[-TURN, TURN]; 2]),
        touch,
    );
    let mut replay = RangeReplay::new(tool.job(drawn, [0., 0.], part), &ranges(limits)).unwrap();
    replay
        .motion(&path.motion(MoveKind::Cut, [0., 0.]))
        .unwrap();
    let signs = tool.signs();
    let in_drawing = |t: f64| {
        let [z, r] = path.at(t);
        [signs[0] * r, signs[1] * z]
    };
    let cot = |degrees: f64| 1. / (degrees / 2.).to_radians().tan();
    let inserts: Vec<Exact> = samples(drawn)
        .into_iter()
        .flat_map(|(r, turns)| {
            // Its sides as long as drawn, or ending where the drawn ones do
            // from the sharp corner.
            let slide = drawn * cot(80.) - r * cot(80. + turns[0] + turns[1]);
            [length, length + slide].map(|l| Exact::new(drawn, r, turns, l, touch))
        })
        .collect();
    let mut loose = f64::NEG_INFINITY;
    let mut cut = 0;
    for (i, cell) in replay.stock().cells().iter().enumerate() {
        let [za, zb] = replay.stock().bin(i);
        let mut worst = f64::NEG_INFINITY;
        for f in [0., 0.37] {
            let z = za + f * (zb - za);
            for insert in &inserts {
                // Nowhere near: nothing swept.
                let reach = [path.at(0.)[0], path.at(1.)[0]].map(|p| signs[1] * p);
                let station = signs[1] * z;
                let x = if station < reach[0].min(reach[1]) + insert.ends[0] - 5.
                    || station > reach[0].max(reach[1]) + insert.ends[1] + 5.
                {
                    f64::INFINITY
                } else {
                    insert.swept(&in_drawing, station)
                };
                let slack = 2e-6;
                if tool.inner {
                    let hole = (-x).clamp(HOLE, 20.);
                    assert!(
                        cell.inner.lower_mm <= hole + slack && hole <= cell.inner.upper_mm + slack,
                        "{path:?} z {z} r {}: {hole} not in {cell:?}",
                        insert.radius
                    );
                    worst = worst.max(-hole);
                    cut += usize::from(hole > HOLE);
                } else {
                    let left = x.clamp(0., 20.);
                    assert!(
                        cell.outer.lower_mm <= left + slack && left <= cell.outer.upper_mm + slack,
                        "{path:?} z {z} r {}: {left} not in {cell:?}",
                        insert.radius
                    );
                    worst = worst.max(left);
                    cut += usize::from(left < 20.);
                }
            }
        }
        if za >= window[0] && zb <= window[1] {
            let bound = if tool.inner {
                -cell.inner.lower_mm
            } else {
                cell.outer.upper_mm
            };
            loose = loose.max(bound - worst);
        }
    }
    assert!(cut > 100, "{path:?}: {cut}");
    loose
}

#[test]
fn straight_cuts_bound_the_stock_every_insert_leaves() {
    let cylinder = Path::Line([4., 15.8], [-20., 15.8]);
    let taper = Path::Line([3., 12.8], [-21., 16.8]);
    for touch in [true, false] {
        for path in [cylinder, taper] {
            // On the flank the worst insert is at an end of the range and
            // the bound is that insert's own surface.
            let loose = compare(PLAIN, path, touch, [-15., -1.]);
            assert!(loose < 1e-5, "{path:?}: {loose}");
        }
        for path in [
            // Down a taper, a face, a steep plunge.
            Path::Line([-21., 16.8], [3., 12.8]),
            Path::Line([-3., 22.], [-3., 9.]),
            Path::Line([1., 21.], [-6., 12.]),
        ] {
            compare(PLAIN, path, touch, [0., 0.]);
        }
    }
    // A left-hand tool, cutting away from the chuck.
    let left = Tool {
        hand: Hand::Left,
        ..PLAIN
    };
    let loose = compare(
        left,
        Path::Line([-40., 15.8], [-16., 15.8]),
        true,
        [-35., -20.],
    );
    assert!(loose < 1e-5, "{loose}");
}

#[test]
fn arcs_bound_the_stock_where_the_worst_radius_is_inside_the_range() {
    // The nose round a convex 1.5 mm radius about (z -10, r 10), from its
    // front to 4.3 degrees over its top (the trailing edge rises 5 degrees,
    // 4.5 with its side opened: farther over, it would cut the top itself).
    let ball = Path::Arc([-10., 10.], 2.3, 0., 94.3f64.to_radians());
    // At z -10 the drawn insert leaves r 11.5. By hand, touched off: 0.1 mm
    // larger it leaves 10.1 + √(1.4² - 0.1²) = 11.4964 (its contact stands
    // asin(0.1 / 1.4) = 4.1 degrees over the top), 0.1 mm smaller
    // 9.9 + √(1.6² - 0.1²) = 11.4969. The most is between the ends.
    let at = |r: f64| {
        let path = |t: f64| {
            let [z, x] = ball.at(t);
            [x, z]
        };
        Exact::new(0.8, r, [0., 0.], 12., true).swept(&path, -10.)
    };
    assert!((at(0.8) - 11.5).abs() < 1e-6, "{}", at(0.8));
    assert!((at(0.9) - 11.496424).abs() < 1e-5, "{}", at(0.9));
    assert!((at(0.7) - 11.496872).abs() < 1e-5, "{}", at(0.7));
    // The bound holds there too, and closely: over a 0.25 mm bin one chord's
    // nose rises 0.125²/(2·0.7) = 0.011 mm from the bin's middle to its ends.
    let loose = compare(PLAIN, ball, true, [-10., -9.5]);
    assert!(loose < 0.015, "{loose}");
    compare(PLAIN, ball, false, [0., 0.]);
    // A 5 mm fillet from a diameter up to a shoulder.
    let fillet = Path::Arc([-14., 16.], 4.2, -FRAC_PI_2, -FRAC_PI_2);
    let loose = compare(PLAIN, fillet, true, [-16., -14.5]);
    assert!(loose < 0.02, "{loose}");
}

/// The bin of `stock` that begins at z.
fn bin_from(stock: &super::stock::TurnStock, z: f64) -> super::stock::TurnCell {
    let i = (0..stock.cells().len())
        .find(|i| (stock.bin(*i)[0] - z).abs() < 1e-9)
        .unwrap();
    stock.cells()[i]
}

#[test]
fn a_leaning_edge_leaves_the_bar_standing_over_the_nose() {
    // A pass 5 mm deep stops with the drawn nose centre at z -20, r 15.8. The
    // edge leans back 5 degrees: 0.5 mm in front of the centre it is
    // (0.8/cos 5° - 0.5)/tan 5° = 3.46 mm over it, at r 19.26, and the bar
    // stands over that. 0.25 mm in front it is 6.32 mm over it, past the bar.
    let limits = range([0.7, 0.9], Some([[-TURN, TURN]; 2]), true);
    let mut replay = RangeReplay::new(PLAIN.job(0.8, [0., 0.], &PIN), &ranges(limits)).unwrap();
    let pass = Path::Line([4., 15.8], [-20., 15.8]);
    let bounds = replay
        .motion(&pass.motion(MoveKind::Cut, [0., 0.]))
        .unwrap();
    assert!(bounds.findings.is_empty(), "{:?}", bounds.findings);
    assert_eq!(bin_from(replay.stock(), -20.75).outer.upper_mm, 20.);
    assert!(bin_from(replay.stock(), -20.25).outer.upper_mm < 15.1);
    // From there straight up at rapid the nose meets it, at least the
    // 0.74 mm by hand; up and away at 45 degrees, or back along the cut, no
    // insert touches anything.
    for (to, touches) in [
        ([-20., 26.], true),
        ([-10., 25.8], false),
        ([4., 15.8], false),
    ] {
        let mut replay = {
            let limits = range([0.7, 0.9], Some([[-TURN, TURN]; 2]), true);
            RangeReplay::new(PLAIN.job(0.8, [0., 0.], &PIN), &ranges(limits)).unwrap()
        };
        replay
            .motion(&pass.motion(MoveKind::Cut, [0., 0.]))
            .unwrap();
        let away = Path::Line([-20., 15.8], to);
        let contact = replay
            .motion(&away.motion(MoveKind::Rapid, [0., 0.]))
            .unwrap()
            .rapid_contact_mm
            .unwrap();
        if touches {
            assert!(contact > 0.74, "{contact}");
        } else {
            assert_eq!(contact, 0., "{to:?}");
        }
    }
}

#[test]
fn narrow_bores_bound_the_hole_every_insert_opens() {
    for touch in [true, false] {
        let straight = Path::Line([3., 12.1], [-18., 12.1]);
        let loose = compare(BAR, straight, touch, [-15., -1.]);
        assert!(loose < 1e-5, "{loose}");
        compare(BAR, Path::Line([2., 12.6], [-18., 10.6]), touch, [0., 0.]);
        // Out along an arc of the nose centre.
        let arc = Path::Arc([-10., 8.], 3., 0., FRAC_PI_2);
        compare(BAR, arc, touch, [0., 0.]);
    }
}

/// One cut of the drawn insert (`PLAIN` or `BAR`) with radii ± WIDTH and the
/// sides as drawn, against the drawing `part`.
fn one_cut(tool: Tool, part: &[[f64; 3]], path: Path, touch: bool) -> MoveBounds {
    let drawn = tool.size()[0];
    let limits = range([drawn - WIDTH, drawn + WIDTH], Some([[0., 0.]; 2]), touch);
    RangeReplay::new(tool.job(drawn, [0., 0.], part), &ranges(limits))
        .unwrap()
        .motion(&path.motion(MoveKind::Cut, [0., 0.]))
        .unwrap()
}

#[test]
fn a_chamfer_and_a_fillet_report_the_surface_the_range_leaves() {
    // A 45 degree chamfer from (z -20, r 10) to (-25, 15), its normal
    // (1, 1)/√2 in (z, r); the drawn centre is 0.8 out along it.
    let chamfer = [
        [0., 0., 0.],
        [10., 0., 0.],
        [10., -20., 0.],
        [15., -25., 0.],
        [15., -40., 0.],
    ];
    let out = 0.8 / 2f64.sqrt();
    let path = Path::Line([-20. + out, 10. + out], [-25. + out, 15. + out]);
    // Touched off, a nose 0.1 mm larger stands (0.1, 0.1) away and reaches
    // 0.1 closer: 0.1·√2 - 0.1 = 0.041421 mm of metal left.
    let left = 0.1 * (2f64.sqrt() - 1.);
    let bounds = one_cut(PLAIN, &chamfer, path, true);
    let [surface] = &bounds.surfaces[..] else {
        panic!("{:?}", bounds.surfaces);
    };
    assert_eq!(surface.profile_segment, 2);
    let [least, most] = surface.deviation_mm.unwrap();
    assert!((least + left).abs() < 1e-7 && (most - left).abs() < 1e-7);
    // With the centre measured, the radius error itself.
    let [least, most] = one_cut(PLAIN, &chamfer, path, false).surfaces[0]
        .deviation_mm
        .unwrap();
    assert!((least + 0.1).abs() < 1e-7 && (most - 0.1).abs() < 1e-7);
    // On a diameter a touch-off leaves none.
    let diameter = Path::Line([-26., 15.8], [-39., 15.8]);
    let [least, most] = one_cut(PLAIN, &chamfer, diameter, true).surfaces[0]
        .deviation_mm
        .unwrap();
    assert!(least.abs() < 1e-7 && most.abs() < 1e-7);

    // A 3 mm fillet about (z -20, r 9) from r 6 to a shoulder at z -23, and
    // a 1 mm ball corner: the deviation from circles, by their definition.
    let bulge = (std::f64::consts::PI / 8.).tan();
    let round = [
        [0., 0., 0.],
        [6., 0., 0.],
        [6., -20., -bulge],
        [9., -23., 0.],
        [12., -23., bulge],
        [13., -24., 0.],
        [13., -40., 0.],
    ];
    for (segment, center, drawn_radius, convex, first) in [
        (2, [-20., 9.], 3., -1., -FRAC_PI_2),
        (4, [-24., 12.], 1., 1., 0.),
    ] {
        let path = Path::Arc(
            center,
            drawn_radius + convex * 0.8,
            first,
            convex * FRAC_PI_2,
        );
        let bounds = one_cut(PLAIN, &round, path, true);
        let surface = bounds
            .surfaces
            .iter()
            .find(|s| s.profile_segment == segment)
            .unwrap_or_else(|| panic!("{:?}", bounds.surfaces));
        let [least, most] = surface.deviation_mm.unwrap();
        let angle = |p: P2| (p[0] - center[1]).atan2(p[1] - center[0]);
        let (from, mut to) = (angle(surface.from_mm), angle(surface.to_mm));
        // The stretch is one arc within the quarter turn.
        if (to - from).abs() > 3. {
            to += if to < from { 2. } else { -2. } * std::f64::consts::PI;
        }
        assert!(
            (to - from).abs() > 1.2 && (to - from).abs() < 1.571,
            "{from} {to}"
        );
        let mut seen: P2 = [f64::INFINITY, f64::NEG_INFINITY];
        for i in 0..=40 {
            let dr = -0.1 + 0.2 * i as f64 / 40.;
            let about = [center[0] + dr, center[1] + dr];
            let surface_radius = drawn_radius - convex * dr;
            for k in 0..=60 {
                let w = from + (to - from) * k as f64 / 60.;
                let d = [w.cos(), w.sin()];
                // Along the normal toward the tool, where the circle is.
                let off = |e: f64| {
                    let x = along(center, d, drawn_radius + convex * e);
                    (x[0] - about[0]).hypot(x[1] - about[1]) - surface_radius
                };
                let (mut lo, mut hi) = (-0.5, 0.5);
                assert!(off(lo) * off(hi) < 0.);
                for _ in 0..50 {
                    let middle = (lo + hi) / 2.;
                    if off(middle) * off(lo) > 0. {
                        lo = middle;
                    } else {
                        hi = middle;
                    }
                }
                seen = [seen[0].min(lo), seen[1].max(lo)];
            }
        }
        assert!(least <= seen[0] + 1e-9 && seen[1] <= most + 1e-9);
        assert!(seen[0] - least < 2e-4 && most - seen[1] < 2e-4, "{seen:?}");
        // At 45 degrees, by hand, as on the chamfer.
        assert!((most - left).abs() < 2e-4 && (least + left).abs() < 2e-4);
    }
}

#[test]
fn gouge_and_clearance_are_bounded_from_both_sides() {
    // The nose rolls about a sharp corner (z -20, r 15). Touched off 0.1 mm
    // smaller, its centre is 0.8 - 0.1·√2 = 0.65858 from the corner at 45
    // degrees, 0.04142 closer than its radius: 0.04142/√2 = 0.029289 mm on
    // each of the diameter and the shoulder. Every radius from the drawn one
    // up clears the corner.
    let step = [
        [0., 0., 0.],
        [10., 0., 0.],
        [10., -20., 0.],
        [15., -20., 0.],
        [15., -40., 0.],
    ];
    let roll = Path::Arc([-20., 15.], 0.8, 0., FRAC_PI_2);
    let bounds = one_cut(PLAIN, &step, roll, true);
    let [least, most] = bounds.gouge_mm.unwrap();
    assert!(least == 0. && (0.029289..0.0299).contains(&most), "{most}");
    assert!(
        bounds
            .findings
            .iter()
            .any(|f| f.contains("mm into the part")),
        "{:?}",
        bounds.findings
    );
    // The surface is 0.1 mm under the diameter whatever touched-off insert
    // cut it; with the centre measured, 0 to 0.2 mm under.
    let deep = Path::Line([-22., 15.7], [-39., 15.7]);
    let [least, most] = one_cut(PLAIN, &step, deep, true).gouge_mm.unwrap();
    assert!(
        (least - 0.1).abs() < 3e-4 && (most - 0.1).abs() < 3e-4,
        "{least} {most}"
    );
    let [least, most] = one_cut(PLAIN, &step, deep, false).gouge_mm.unwrap();
    assert!(least < 1e-4 && (most - 0.2).abs() < 3e-4, "{least} {most}");
    // 0.2 mm above it: that clearance, or 0.1 to 0.3 mm.
    let clear = Path::Line([-22., 16.], [-39., 16.]);
    let [least, most] = one_cut(PLAIN, &step, clear, true)
        .part_clearance_mm
        .unwrap();
    assert!(
        (least - 0.2).abs() < 1e-3 && (most - 0.2).abs() < 1e-3,
        "{least} {most}"
    );
    let [least, most] = one_cut(PLAIN, &step, clear, false)
        .part_clearance_mm
        .unwrap();
    assert!(
        (least - 0.1).abs() < 1e-3 && (most - 0.3).abs() < 1e-3,
        "{least} {most}"
    );
}

#[test]
fn the_body_below_the_face_is_bounded_in_a_narrow_bore() {
    // A 4 mm thick insert with 3 degrees of clearance in a Ø25 bore, the nose
    // on the wall (r 12.5). At the bottom the nose has receded 4·tan 3° =
    // 0.2096: it stands at √(12.2904² + 4²) = 12.9250, 0.425 mm into the
    // wall, whatever the radius that touched off there.
    let thick = Tool {
        clearance: 3.,
        thickness: 4.,
        ..BAR
    };
    let bore = [[12.5, 0., 0.], [12.5, -40., 0.]];
    let deep = (12.5 - 4. * 3f64.to_radians().tan()).hypot(4.) - 12.5;
    assert!((deep - 0.425).abs() < 1e-3);
    let path = Path::Line([-2., 12.1], [-18., 12.1]);
    let [_, most] = one_cut(thick, &bore, path, true).gouge_mm.unwrap();
    assert!(deep <= most && most < deep + 2e-3, "{most} {deep}");
    // With the ordinary bar's 11 degrees over 1.5 mm it stays inside: the
    // bottom is at √(12.2084² + 1.5²) = 12.3002.
    let [_, most] = one_cut(BAR, &bore, path, true).gouge_mm.unwrap();
    assert!(most < 1e-3, "{most}");
}

/// The ordinary move kernel's answer for one exact insert of the range, its
/// path displaced to where its nose centre really is.
fn kernel(tool: Tool, path: Path, radius: f64, turns: P2, touch: bool) -> Result<(), String> {
    let drawn = tool.size()[0];
    let part: &[[f64; 3]] = if tool.inner { &WIDE } else { &PIN };
    let signs = tool.signs();
    let shift = if touch { radius - drawn } else { 0. };
    TurnReplay::new(tool.job(radius, turns, part))
        .unwrap()
        .motion(&path.motion(MoveKind::Cut, [signs[1] * shift, signs[0] * shift]))
        .map(|_| ())
}

#[test]
fn an_insert_is_compared_with_its_own_face_below_it() {
    let seats = [
        (PLAIN, Path::Line([4., 15.8], [-20., 15.8])),
        (BAR, Path::Line([3., 11.1], [-18., 11.1])),
    ];
    for (tool, path) in seats {
        let drawn = tool.size()[0];
        let whole = |tool: Tool| {
            let part: &[[f64; 3]] = if tool.inner { &WIDE } else { &PIN };
            let limits = range(
                [drawn - WIDTH, drawn + WIDTH],
                Some([[-TURN, TURN]; 2]),
                true,
            );
            RangeReplay::new(tool.job(drawn, [0., 0.], part), &ranges(limits))
                .unwrap()
                .motion(&path.motion(MoveKind::Cut, [0., 0.]))
                .unwrap()
        };
        // The faces differ by the range all along the cut, 4 or 2.5 mm deep;
        // each body stays behind its own, and none is reported.
        let bounds = whole(tool);
        assert_eq!(bounds.rub_mm, Some(0.), "{bounds:?}");
        assert_eq!(bounds.beyond_edges_mm, Some(0.));
        assert_eq!(bounds.holder_rub_mm, Some(0.));
        // Raked 15 degrees, the heel leads every insert's edge into the
        // uncut stock (the ordinary kernel refuses each): reported, no
        // deeper than the stock over the surface.
        let raked = Tool { rake: 15., ..tool };
        for (radius, turns) in samples(drawn).into_iter().step_by(3) {
            kernel(tool, path, radius, turns, true).unwrap();
            let refusal = kernel(raked, path, radius, turns, true).unwrap_err();
            assert!(refusal.contains("would rub the stock"), "{refusal}");
        }
        let bounds = whole(raked);
        let deepest = if tool.inner { 2.5 } else { 5. };
        let rub = bounds.rub_mm.unwrap();
        assert!(rub > 0.7 * deepest && rub < deepest + 0.3, "{rub}");
        assert!(
            bounds.findings.iter().any(|f| f.contains("can rub stock")),
            "{:?}",
            bounds.findings
        );
    }
}

/// A shaft with a 45 degree chamfer, faced, roughed and finished.
fn program() -> (TurningJob, Vec<Motion>, super::stock::TurnStock) {
    let shaft = [
        [0., 0., 0.],
        [10., 0., 0.],
        [10., -20., 0.],
        [15., -25., 0.],
        [15., -40., 0.],
    ];
    let mut wire = serde_json::to_value(PLAIN.job(0.8, [0., 0.], &shaft)).unwrap();
    let feeds = |mut op: Value| {
        op["tool"] = json!("t");
        op["rpm"] = json!(1200.0);
        op
    };
    wire["operations"] = json!([
        feeds(
            json!({"kind": "face", "id": "face", "z_mm": 0.0, "stepdown_mm": 1.0, "feed_mm_rev": 0.15})
        ),
        feeds(
            json!({"kind": "rough", "id": "rough", "depth_of_cut_mm": 2.0, "allowance_mm": 0.3,
                     "feed_mm_rev": 0.25})
        ),
        feeds(json!({"kind": "finish", "id": "finish", "feed_mm_rev": 0.1})),
    ]);
    wire["controlled_point"] = json!("tip");
    planned(wire)
}

/// A tube bored out to a shoulder with a 45 degree chamfer.
fn bore_program() -> (TurningJob, Vec<Motion>, super::stock::TurnStock) {
    let bore = [
        [13., 0., 0.],
        [13., -12., 0.],
        [11., -14., 0.],
        [11., -40., 0.],
    ];
    let mut wire = serde_json::to_value(BAR.job(0.4, [0., 0.], &bore)).unwrap();
    wire["operations"] = json!([
        {"kind": "bore_rough", "id": "rough", "tool": "t", "rpm": 1000.0, "z_end_mm": -30.0,
         "depth_of_cut_mm": 1.5, "allowance_mm": 0.3, "feed_mm_rev": 0.2},
        {"kind": "bore_finish", "id": "finish", "tool": "t", "rpm": 1200.0, "z_end_mm": -30.0,
         "feed_mm_rev": 0.1},
    ]);
    planned(wire)
}

/// A job's plan: its moves in order, and the stock they leave.
fn planned(wire: Value) -> (TurningJob, Vec<Motion>, super::stock::TurnStock) {
    let job: TurningJob = serde_json::from_value(wire).unwrap();
    let plan = super::ops::plan(&job, &AtomicBool::new(false)).unwrap();
    let motions = plan
        .events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion } => Some(motion.clone()),
            _ => None,
        })
        .collect();
    (job, motions, plan.stock)
}

#[test]
fn a_range_of_no_width_is_the_ordinary_replay_byte_for_byte() {
    let (job, motions, planned) = program();
    let limits = range([0.8, 0.8], Some([[0., 0.]; 2]), true);
    assert!(limits.exact());
    let mut ranged = RangeReplay::new(job.clone(), &ranges(limits)).unwrap();
    let mut plain = TurnReplay::new(job).unwrap();
    for motion in &motions {
        let bounds = ranged.motion(motion).unwrap();
        let delta = plain.motion(motion).unwrap();
        assert_eq!(
            serde_json::to_string(&bounds.stock).unwrap(),
            serde_json::to_string(&delta).unwrap()
        );
        assert!(bounds.findings.is_empty(), "{bounds:?}");
    }
    assert_eq!(ranged.stock().cells(), planned.cells());
    assert_eq!(ranged.stock().nose_rings(), planned.nose_rings());
}

/// No false rubbing, contact or holder report on any move.
fn keeps_clear(moves: &[MoveBounds]) {
    for bounds in moves {
        for reach in [
            bounds.rub_mm,
            bounds.holder_rub_mm,
            bounds.beyond_edges_mm,
            bounds.rapid_contact_mm,
        ] {
            assert!(reach.is_none_or(|r| r == 0.), "{bounds:?}");
        }
        assert!(bounds.holder_clearance_mm.is_none_or(|c| c > 0.));
    }
}

#[test]
fn a_whole_program_keeps_its_bounds_from_move_to_move() {
    let (job, motions, planned) = program();
    // Half a micron: nothing the setup's tolerance does not allow.
    let close = ranges(range([0.7995, 0.8005], Some([[0., 0.]; 2]), true));
    let (report, _) = bounds(&job, &motions, &close).unwrap();
    let findings: Vec<_> = report.moves.iter().flat_map(|m| &m.findings).collect();
    assert!(report.admitted, "{findings:?}");
    // A tenth and half a degree: nothing falsely reported in the whole
    // program, and the drawn insert's stock within the bounds. On the axis
    // the insert 3 mm below the face is 3 mm out: backing off the face, and
    // going in to it and out along it, it is still behind its own edge.
    let wide = ranges(range([0.7, 0.9], Some([[-0.5, 0.5]; 2]), true));
    let (report, stock) = bounds(&job, &motions, &wide).unwrap();
    assert!(!report.admitted);
    assert_eq!(report.moves.len(), motions.len());
    keeps_clear(&report.moves);
    for (cell, exact) in stock.cells().iter().zip(planned.cells()) {
        assert!(cell.outer.lower_mm <= exact.outer.upper_mm + 1e-9);
        assert!(cell.outer.upper_mm >= exact.outer.lower_mm - 1e-9);
    }
    // The chamfer is reported by the finish that cuts it.
    let left = 0.1 * (2f64.sqrt() - 1.);
    let [least, most] = report
        .moves
        .iter()
        .filter(|m| m.operation == "finish")
        .flat_map(|m| &m.surfaces)
        .find(|s| s.profile_segment == 2)
        .unwrap()
        .deviation_mm
        .unwrap();
    assert!((least + left).abs() < 1e-6 && (most - left).abs() < 1e-6);
    assert_eq!(report.material["gouge"]["assessment"], "possible_gouge");
    // Its wire form names no infinity.
    let wire = serde_json::to_value(&report).unwrap();
    assert_eq!(wire["ranges"]["t"]["datum"], "touch_off");
    assert_eq!(
        wire["ranges"]["t"]["sides"]["major_deg"],
        json!([-0.5, 0.5])
    );
}

#[test]
fn a_whole_bore_keeps_clear_from_move_to_move() {
    let (job, motions, planned) = bore_program();
    // In, roughing and its retracts, the finish over the chamfer and round
    // the shoulder's corner, and off.
    let finish = |kind: MoveKind| {
        let of = |m: &&Motion| m.operation == "finish" && m.kind == kind;
        motions.iter().filter(of).count()
    };
    assert!(finish(MoveKind::Cut) >= 4 && finish(MoveKind::Retract) == 1);
    let wide = ranges(range([0.3, 0.5], Some([[-0.5, 0.5]; 2]), true));
    let (report, stock) = bounds(&job, &motions, &wide).unwrap();
    assert_eq!(report.moves.len(), motions.len());
    keeps_clear(&report.moves);
    for (cell, exact) in stock.cells().iter().zip(planned.cells()) {
        assert!(cell.inner.lower_mm <= exact.inner.upper_mm + 1e-9);
        assert!(cell.inner.upper_mm >= exact.inner.lower_mm - 1e-9);
    }
}

#[test]
fn a_heel_that_leads_its_edge_is_reported_in_a_whole_program() {
    // The same programs with the inserts raked 15 degrees: 3 mm below the
    // face the heel is 3 tan 15 = 0.80 mm ahead of the edge and its 7
    // degrees take off 0.37 (in the bore, 1.5 mm below, 0.40 and 0.29). So
    // on the first rough pass it is in all the pass takes: r 20 to 18, and
    // the hole from r 9 to 10.5.
    let programs = [(PLAIN, program(), 2.), (BAR, bore_program(), 1.5)];
    for (tool, (mut job, motions, _), depth) in programs {
        let drawn = tool.size()[0];
        let raked = Tool { rake: 15., ..tool };
        job.tools = serde_json::from_value(json!([raked.json(drawn, [0., 0.])])).unwrap();
        let limits = range([drawn - 0.1, drawn + 0.1], Some([[-0.5, 0.5]; 2]), true);
        let mut replay = RangeReplay::new(job, &ranges(limits)).unwrap();
        let first = |m: &Motion| m.operation == "rough" && m.kind == MoveKind::Cut;
        let at = motions.iter().position(first).unwrap();
        for motion in &motions[..at] {
            replay.motion(motion).unwrap();
        }
        let bounds = replay.motion(&motions[at]).unwrap();
        let rub = bounds.rub_mm.unwrap();
        assert!((rub - depth).abs() < 0.01, "{rub} {depth}");
        assert!(bounds.findings.iter().any(|f| f.contains("can rub stock")));
    }
}

#[test]
fn a_range_that_says_too_little_is_refused_by_name() {
    let job = PLAIN.job(0.8, [0., 0.], &PIN);
    let sides = Some([[-0.5, 0.5]; 2]);
    let error = |range: InsertRange| RangeReplay::new(job.clone(), &ranges(range)).err().unwrap();
    let e = error(range([0.85, 0.9], sides, true));
    assert!(e.contains("do not contain 0.8 mm"), "{e}");
    let e = error(range([0.7, 0.9], None, true));
    assert!(e.contains("how far each side may be turned"), "{e}");
    let e = error(range([0.7, 0.9], Some([[0.1, 0.5]; 2]), true));
    assert!(e.contains("the drawn direction (0) between them"), "{e}");
    let e = error(InsertRange {
        measured_by: " ".into(),
        ..range([0.7, 0.9], sides, true)
    });
    assert!(e.contains("measured_by"), "{e}");
    // The major side stands 5 degrees off a face: opened past that, a gauge
    // on a face meets it before the nose. The measured centre is no touch.
    let past = Some([[-0.5, 5.5], [-0.5, 0.5]]);
    let e = error(range([0.7, 0.9], past, true));
    assert!(e.contains("measure the nose centre"), "{e}");
    RangeReplay::new(job.clone(), &ranges(range([0.7, 0.9], past, false))).unwrap();
    // A tool the setup does not have.
    let other = BTreeMap::from([("other".to_string(), range([0.7, 0.9], sides, true))]);
    let e = RangeReplay::new(job, &other).err().unwrap();
    assert!(e.contains("\"other\""), "{e}");
}
