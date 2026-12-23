use super::*;
use crate::{
    limits::Limits,
    planar::{Boundary, Component, PlanarRegion},
    stock::NEVER,
    tool::{Cutter as Mill, CutterShape, HolderSection, ToolAssembly},
};
use serde_json::{Value, json};

const RADIUS: f64 = 3.;
const TOP: f64 = 12.;

/// Numbers in 0..1, the same every time.
struct Numbers(u64);
impl Numbers {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.next()
    }
}
fn turned(p: [f64; 2], degrees: f64) -> [f64; 2] {
    let (sin, cos) = metallic::sincos(degrees.to_radians());
    [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos]
}
fn spec(size: [f64; 2]) -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0.; 3],
        max_mm: [size[0], size[1], TOP],
        cell_size_mm: 1.,
        max_cells: 100_000,
    }
}
/// Half a cylinder of `radius` lying on Z0, `length` long about `centre`, its
/// axis `degrees` from +X.
fn vault(centre: [f64; 2], degrees: f64, length: f64, radius: f64) -> Vec<[Vec3; 3]> {
    const STRIPS: usize = 360;
    let ring: Vec<[f64; 2]> = (0..=STRIPS)
        .map(|k| {
            let turn = 180. * k as f64 / STRIPS as f64 - 90.;
            let (sin, cos) = metallic::sincos(turn.to_radians());
            [radius * sin, (radius * cos).max(0.)]
        })
        .collect();
    let at = |end: f64, [y, z]: [f64; 2]| {
        let p = turned([end * length / 2., y], degrees);
        [centre[0] + p[0], centre[1] + p[1], z]
    };
    ring.windows(2)
        .flat_map(|w| {
            let q = [at(-1., w[0]), at(1., w[0]), at(1., w[1]), at(-1., w[1])];
            [[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
        })
        .collect()
}
/// A level face over the whole of a stock.
fn level(size: [f64; 2], z: f64) -> Vec<[Vec3; 3]> {
    let q = [
        [0., 0., z],
        [size[0], 0., z],
        [size[0], size[1], z],
        [0., size[1], z],
    ];
    vec![[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
}
/// A body of revolution on Z0 about the middle of a 40 mm square, 30 mm wide.
fn round(height: impl Fn(f64) -> f64) -> Vec<[Vec3; 3]> {
    const TURNS: usize = 64;
    const RINGS: usize = 24;
    let at = |ring: usize, turn: usize| {
        let r = 15. * ring as f64 / RINGS as f64;
        let p = turned([r, 0.], 360. * (turn % TURNS) as f64 / TURNS as f64);
        [20. + p[0], 20. + p[1], height(r).max(0.)]
    };
    let mut out = vec![];
    for ring in 0..RINGS {
        for turn in 0..TURNS {
            let q = [
                at(ring, turn),
                at(ring + 1, turn),
                at(ring + 1, turn + 1),
                at(ring, turn + 1),
            ];
            out.push([q[0], q[1], q[2]]);
            if ring > 0 {
                out.push([q[0], q[2], q[3]]);
            }
        }
    }
    out
}
/// A rectangle `size` about `centre`, its first side `degrees` from +X, as the
/// containment of the tool's centre.
fn within(centre: [f64; 2], degrees: f64, size: [f64; 2]) -> Value {
    let vertices = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]]
        .map(|[x, y]| {
            let p = turned([x * size[0] / 2., y * size[1] / 2.], degrees);
            [centre[0] + p[0], centre[1] + p[1], 0.]
        })
        .to_vec();
    serde_json::to_value(Limits {
        contain: Some(PlanarRegion {
            version: 1,
            units: "mm".into(),
            name: "area".into(),
            boundary_error_mm: 0.,
            source: Value::Null,
            components: vec![Component {
                outer: Boundary { vertices },
                holes: vec![],
            }],
        }),
        avoid: vec![],
    })
    .unwrap()
}
fn operation(triangles: Vec<[Vec3; 3]>, settings: Value) -> ParallelOperation {
    let mut op = json!({
        "id": "finish", "tool": "mill", "floor_z_mm": 0., "stepover_mm": 0.5,
        "surface": {
            "version": 1, "units": "mm", "triangles": triangles,
            "surface_error_mm": 0., "source": null
        },
        "pass_angle_deg": "auto",
        "clearance_z_mm": 14., "stock_to_leave_mm": 0., "path_error_mm": 0.005,
        "safety_margin_mm": 0.005, "entry_air_gap_mm": 0.5, "feed_mm_min": 600.,
        "plunge_mm_min": 150., "tolerance_mm": 1e-5, "spindle_rpm": 12000.,
        "work_offset": 1, "tool_number": 1, "length_register": 1, "coolant": "off"
    });
    for (key, value) in settings.as_object().unwrap() {
        op[key] = value.clone();
    }
    serde_json::from_value(op).unwrap()
}
fn tool(shape: CutterShape) -> ToolAssembly {
    ToolAssembly {
        id: "mill".into(),
        cutter: Mill {
            id: "end".into(),
            name: String::new(),
            shape,
            diameter_mm: 2. * RADIUS,
            cutting_length_mm: 20.,
            overall_length_mm: 60.,
            shank_diameter_mm: 2. * RADIUS,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 40.,
        gauge_length_mm: 80.,
        holders: vec![HolderSection {
            z_min_mm: 40.,
            z_max_mm: 80.,
            radius_min_mm: 10.,
            radius_max_mm: 10.,
        }],
    }
}
fn planned(op: &ParallelOperation, size: [f64; 2], shape: CutterShape) -> ParallelPlan {
    ParallelPlan::prepare(
        op.clone(),
        &tool(shape),
        &spec(size),
        [0., 0., 14.],
        1,
        &NEVER,
    )
    .unwrap()
}
/// The direction a ball's plan is made with.
fn direction(op: &ParallelOperation, size: [f64; 2]) -> PassDirection {
    planned(op, size, CutterShape::Ball)
        .report()
        .pass_direction
        .clone()
        .unwrap()
}
/// The same with a number of workers, without the plan.
fn on(op: &ParallelOperation, size: [f64; 2], workers: usize) -> PassDirection {
    let mut op = op.clone();
    requested(&mut op).unwrap().unwrap();
    let surface = op.surface.prepare(0., op.tolerance_mm, &NEVER).unwrap();
    choose(
        &Subject {
            op: &op,
            mesh: &op.surface,
            surface: &surface,
            spec: &spec(size),
            flat: None,
            rest: None,
            slopes: None,
            radius: RADIUS,
            corner: RADIUS,
            inflated: RADIUS + op.safety_margin_mm,
            axial: 0.,
            axes_only: false,
            workers,
        },
        &mut SurfaceWork::default(),
        &NEVER,
    )
    .unwrap()
}
fn figures(direction: &PassDirection, degrees: f64) -> &DirectionFigures {
    direction
        .candidates
        .iter()
        .find(|c| c.angle_deg == degrees)
        .unwrap_or_else(|| panic!("no figures at {degrees}: {direction:?}"))
}

/// The path over facets of any slope, against rows laid over them one by one
/// and measured in space.
#[test]
fn path_over_a_facet_is_that_of_rows_laid_over_it() {
    let mut numbers = Numbers(0x9e37_79b9_7f4a_7c15);
    for _ in 0..40 {
        let t: [Vec3; 3] = std::array::from_fn(|_| {
            std::array::from_fn(|k| numbers.within(0., if k == 2 { 30. } else { 10. }))
        });
        let [u, w] = [1, 2].map(|k| [t[k][0] - t[0][0], t[k][1] - t[0][1], t[k][2] - t[0][2]]);
        let twice = u[0] * w[1] - u[1] * w[0];
        if twice.abs() < 5. {
            continue;
        }
        let slope = [
            (u[2] * w[1] - w[2] * u[1]) / twice,
            (u[0] * w[2] - w[0] * u[2]) / twice,
        ];
        let tenths = (numbers.next() * HALF_TURN as f64) as usize;
        let [along, across] = directions(tenths);
        let cell = Cell {
            at: [0.; 2],
            area: twice.abs() / 2.,
            along_x: [slope[0]; 2],
            along_y: [slope[1]; 2],
        };
        // Rows a thousandth of the facet apart.
        let places = t.map(|p| p[0] * across[0] + p[1] * across[1]);
        let low = places.into_iter().fold(f64::INFINITY, f64::min);
        let high = places.into_iter().fold(f64::NEG_INFINITY, f64::max);
        let pitch = (high - low) / 1000.;
        let mut path = 0.;
        for row in 0..1000 {
            let c = low + (row as f64 + 0.5) * pitch;
            let ends: Vec<Vec3> = (0..3)
                .filter_map(|k| {
                    let (a, b) = (places[k], places[(k + 1) % 3]);
                    ((a < c) != (b < c)).then(|| {
                        let share = (c - a) / (b - a);
                        std::array::from_fn(|i| t[k][i] + share * (t[(k + 1) % 3][i] - t[k][i]))
                    })
                })
                .collect();
            assert_eq!(ends.len(), 2);
            path += (0..3)
                .map(|i| (ends[1][i] - ends[0][i]).powi(2))
                .sum::<f64>()
                .sqrt();
        }
        let expected = cell.path(along);
        assert!(
            (path * pitch - expected).abs() < 1e-3 * expected,
            "{t:?} at {tenths}: {} for {expected}",
            path * pitch
        );
    }
}

/// The ridge between two passes over a plane, against the cutter itself: the
/// highest stock above the plane that neither pass takes, a flat end put down
/// where it reaches lowest and any other at every 0.0025 mm of its way.
#[test]
fn ridge_on_a_facet_is_what_two_passes_of_the_cutter_leave() {
    let pitch = 0.3;
    let mut numbers = Numbers(0x2545_f491_4f6c_dd1d);
    for corner in [RADIUS, 1., 0.] {
        let bottom = RADIUS - corner;
        for _ in 0..12 {
            let slope = numbers.within(20., 60.).to_radians();
            let (sin, cos) = metallic::sincos(slope);
            // Between the rows and the way up, in plan: a flat's corner leaves
            // steps where the rows run level, which are bounded, not curved.
            let turn = numbers
                .within(0., if corner > 0. { 90. } else { 45. })
                .to_radians();
            let (across, along) = metallic::sincos(turn);
            // The rows run along X; the plane climbs along (along, across).
            let normal = [-sin * along, -sin * across, cos];
            let rise = [sin / cos * along, sin / cos * across];
            let plane = |p: [f64; 2]| rise[0] * p[0] + rise[1] * p[1];
            // The height of the cutter's underside `r` from its axis.
            let under = |r: f64| {
                let out = (r - bottom).max(0.);
                corner - (corner * corner - out * out).max(0.).sqrt()
            };
            // The tip on the plane, by the point of it that touches first.
            let contact = [
                -normal[0] / sin * bottom - normal[0] * corner,
                -normal[1] / sin * bottom - normal[1] * corner,
            ];
            let lift = plane(contact) - under(bottom + corner * sin);
            let taken = |q: Vec3, row: f64| {
                if corner == 0. {
                    // The lowest the disc still covers the point.
                    let y = row - contact[1];
                    let half = (RADIUS * RADIUS - (q[1] - y) * (q[1] - y)).max(0.);
                    return q[2] >= plane([q[0] - half.sqrt(), y]) + lift;
                }
                (-300..=300).any(|k| {
                    // About where the pass is nearest to the point.
                    let axis = [q[0] - contact[0] + 0.0025 * k as f64, row - contact[1]];
                    let r = metallic::hypot(q[0] - axis[0], q[1] - axis[1]);
                    r <= RADIUS && q[2] >= plane(axis) + lift + under(r)
                })
            };
            let mut left = 0f64;
            for k in 0..=60 {
                let foot = [0., pitch * k as f64 / 60.];
                let foot = [foot[0], foot[1], plane(foot)];
                let (mut stays, mut goes) = (0., 1.);
                for _ in 0..24 {
                    let height = (stays + goes) / 2.;
                    let q = std::array::from_fn(|i| foot[i] + height * normal[i]);
                    if taken(q, 0.) || taken(q, pitch) {
                        goes = height;
                    } else {
                        stays = height;
                    }
                }
                left = left.max(stays);
            }
            let facet = Facet::new(normal, 1., RADIUS, corner);
            let (square, linear) = facet.ridge([1., 0.], pitch);
            let expected = (square * pitch + linear) * pitch;
            assert!(
                (left - expected).abs() < 0.05 * expected + 2e-5,
                "corner {corner}, slope {}, turn {}: {left} for {expected}",
                slope.to_degrees(),
                turn.to_degrees()
            );
        }
    }
}

/// Path and spacing multiply to a facet's area whatever the direction, so the
/// stepover for a ridge costs every direction the same on one plane.
#[test]
fn one_plane_costs_the_same_in_every_direction() {
    let (sin, cos) = metallic::sincos(35f64.to_radians());
    let facet = Facet::new([-sin, 0., cos], 1., RADIUS, RADIUS);
    let cell = Cell {
        at: [0.; 2],
        area: cos,
        along_x: [sin / cos; 2],
        along_y: [0.; 2],
    };
    let least = 0.5 * 0.5 / (8. * RADIUS);
    for tenths in (0..HALF_TURN).step_by(50) {
        let [u, _] = directions(tenths);
        let step = Finish::of(&[facet], 1., u, 0.5).stepover(least, 0.5);
        assert!((cell.path(u) / step - 2.).abs() < 1e-12, "{tenths}");
    }
}

/// A half cylinder is cut across its axis, however it is turned.
///
/// Along the axis, rows a stepover `p` apart in plan are `p / cos(f)` apart on
/// the flank at angle `f` from the top: the ridge there is `1 / cos(f)^2` times
/// that on the top. Across the axis they are `p` apart everywhere. Rows along
/// the axis are shorter, as they do not climb: by the chord over the arc. Out to
/// `F` either way that is `sin F / F` of the path, at a stepover
/// `sqrt(tan F / F)` times closer for the same mean ridge. Here the tool's
/// centre goes 12.5 mm out of the 13 it could, `F` is 74 degrees, and rows along
/// the axis take 1.22 times as long, though there are fewer of them: 25 mm of
/// rows 0.3 mm apart, beside 59 mm of rows 0.5 mm apart.
///
/// With rows spaced by the slope the ridge is kept in either direction, but
/// every row off the square across crosses flanks it slopes across, and is
/// spaced for the steepest.
#[test]
fn half_cylinder_is_cut_across_its_axis_however_it_is_turned() {
    let size = [100., 100.];
    for (turn, across) in [(0., 90.), (17., 107.), (90., 0.), (135., 45.)] {
        for sloped in [false, true] {
            let op = operation(
                vault([50., 50.], turn, 60., 10.),
                json!({
                    "limits": within([50., 50.], turn, [59., 25.25]),
                    "contain_by": "center",
                    "slope_aware_stepover": sloped,
                }),
            );
            let chosen = direction(&op, size);
            assert_eq!(
                chosen.angle_deg, across,
                "turned {turn}, sloped {sloped}: {chosen:?}"
            );
            if turn != 0. || sloped {
                continue;
            }
            let out = 12.5f64;
            let edge = (out / 13.005).asin();
            let expected = edge.sin() / edge * (edge.tan() / edge).sqrt();
            let (along, over) = (figures(&chosen, 0.), figures(&chosen, 90.));
            let found = along.seconds.unwrap() / over.seconds.unwrap();
            assert!(
                (found / expected - 1.).abs() < 0.04 && expected > 1.2,
                "{found} for {expected}: {along:?} {over:?}"
            );
            assert!((over.mean_ridge_mm.unwrap() / (0.25 / 24.) - 1.).abs() < 1e-3);
            assert!((over.rows / (58.75 / 0.5) - 1.).abs() < 0.01);
            assert!((along.rows / over.rows - 0.70).abs() < 0.03);
            assert!(along.entries < 1.5 && over.entries < 1.5);
        }
    }
}

/// A level plate costs the same in every direction but for the ends of its
/// rows: it is cut along its length, whichever way that lies.
#[test]
fn plate_is_cut_along_its_length() {
    assert_eq!(
        direction(&operation(level([100., 20.], 6.), json!({})), [100., 20.]).angle_deg,
        0.
    );
    assert_eq!(
        direction(&operation(level([20., 100.], 6.), json!({})), [20., 100.]).angle_deg,
        90.
    );
    for turn in [30., 122.] {
        let limits = within([50., 50.], turn, [80., 20.]);
        let op = operation(level([100., 100.], 6.), json!({"limits": limits}));
        let chosen = direction(&op, [100., 100.]);
        assert_eq!(chosen.angle_deg, turn, "{chosen:?}");
        // The cutter stays inside: 14 mm of rows, less what its samples clear
        // the edge by.
        let rows = figures(&chosen, turn).rows;
        assert!((27. ..=28.).contains(&rows), "{rows}");
    }
}

/// Parts that are the same both ways are cut along X.
#[test]
fn symmetric_parts_are_cut_along_x() {
    let dome = round(|r| (400. - r * r).sqrt() - 175f64.sqrt());
    let cone = round(|r| 8. * (1. - r / 15.));
    for (name, part) in [
        ("plate", level([40., 40.], 6.)),
        ("dome", dome),
        ("cone", cone),
    ] {
        let chosen = direction(&operation(part, json!({})), [40., 40.]);
        assert_eq!(chosen.angle_deg, 0., "{name}: {chosen:?}");
        let [x, y] = [0., 90.].map(|a| figures(&chosen, a).seconds.unwrap());
        assert!((x - y).abs() < 1e-3 * x, "{name}: {x} and {y}");
    }
}

#[test]
fn neither_the_facets_order_nor_the_cores_change_the_angle() {
    for sloped in [false, true] {
        let settings = json!({
            "limits": within([50., 50.], 17., [59., 25.25]),
            "contain_by": "center",
            "slope_aware_stepover": sloped,
        });
        let facets = vault([50., 50.], 17., 60., 10.);
        let size = [100., 100.];
        let op = operation(facets.clone(), settings.clone());
        let chosen = on(&op, size, 1);
        assert_eq!(chosen.angle_deg, 107.);
        for workers in [2, 5, 16] {
            // To the last bit.
            assert_eq!(on(&op, size, workers), chosen);
        }
        let mut numbers = Numbers(77);
        for _ in 0..3 {
            let mut mixed = facets.clone();
            for k in (1..mixed.len()).rev() {
                mixed.swap(k, (numbers.next() * (k + 1) as f64) as usize);
            }
            let other = on(&operation(mixed, settings.clone()), size, 4);
            assert_eq!(other.angle_deg, chosen.angle_deg);
            assert_eq!(other.reason, chosen.reason);
        }
    }
}

/// Only what the operation cuts counts: of two half cylinders lying square to
/// each other the one contained, of a flank and a crown the slopes kept, and of
/// a plate the strip where stock is left.
#[test]
fn only_what_the_operation_cuts_counts() {
    let size = [100., 60.];
    let mut both = vault([25., 30.], 0., 36., 8.);
    both.extend(vault([75., 30.], 90., 36., 8.));
    for (centre, turn, across) in [([25., 30.], 0., 90.), ([75., 30.], 90., 0.)] {
        let op = operation(
            both.clone(),
            json!({"limits": within(centre, turn, [35., 21.]), "contain_by": "center"}),
        );
        let chosen = direction(&op, size);
        assert_eq!(chosen.angle_deg, across, "{chosen:?}");
    }

    // Out to 20 degrees of slope the crown is all but flat, 7.5 mm by 35:
    // along it there are a fifth of the rows.
    let flanks = |settings: Value| {
        let mut all = json!({
            "limits": within([50., 50.], 0., [35., 20.]),
            "contain_by": "center",
        });
        for (key, value) in settings.as_object().unwrap() {
            all[key] = value.clone();
        }
        let op = operation(vault([50., 50.], 0., 36., 8.), all);
        direction(&op, [100., 100.])
    };
    assert_eq!(flanks(json!({})).angle_deg, 90.);
    let crown = flanks(json!({"slope_to_deg": 20.}));
    assert_eq!(crown.angle_deg, 0., "{crown:?}");
    // 11.005 mm to the ball's centre, times the sine of 20 degrees, twice.
    assert!((crown.area_mm2 / (35. * 7.528) - 1.).abs() < 0.02);

    // A strip along Y left standing 1 mm over a plate finished to size.
    let mut snapshot = Stock::new(spec([40., 40.])).unwrap().snapshot();
    let columns = 40;
    for (k, cell) in snapshot.cells.iter_mut().enumerate() {
        let (i, j) = (k % columns, k / columns);
        let z = if (18..22).contains(&i) && (5..35).contains(&j) {
            5.
        } else {
            4.
        };
        (cell.lower_mm, cell.upper_mm) = (z, z);
    }
    let stock = Stock::from_snapshot(snapshot).unwrap();
    assert_eq!(stock.dimensions(), [40, 40]);
    let choice = |settings: Value| {
        ParallelPlan::prepare_with_stock(
            operation(level([40., 40.], 4.), settings),
            &tool(CutterShape::Ball),
            &stock,
            [0., 0., 14.],
            1,
            &NEVER,
        )
        .unwrap()
        .report()
        .pass_direction
        .clone()
        .unwrap()
    };
    assert_eq!(choice(json!({})).angle_deg, 0.);
    let rest = choice(json!({"rest_threshold_mm": 0.1}));
    assert_eq!(rest.angle_deg, 90., "{rest:?}");
    assert!(rest.area_mm2 < 0.25 * 46. * 46., "{rest:?}");
}

/// A flat end mill's corner leaves steps on a flank it runs level along and
/// next to nothing on one it climbs.
#[test]
fn flat_end_mill_climbs_a_slope() {
    // A roof over 40 x 40 mm, its ridge along X: rows climb it along Y.
    let q = |x: f64, y: f64| [x, y, 2. + (20. - (y - 20.).abs()) / 4.];
    let face = |y0: f64, y1: f64| {
        let c = [q(0., y0), q(40., y0), q(40., y1), q(0., y1)];
        [[c[0], c[1], c[2]], [c[0], c[2], c[3]]]
    };
    let roof = [face(0., 20.), face(20., 40.)].concat();
    let op = operation(roof, json!({}));
    let plan = planned(&op, [40., 40.], CutterShape::Flat);
    let chosen = plan.report().pass_direction.clone().unwrap();
    assert_eq!(chosen.angle_deg, 90., "{chosen:?}");
    let ridge = |a: f64| figures(&chosen, a).mean_ridge_mm.unwrap();
    // Slope 1 in 4: the step is the stepover times the sine; climbing, the
    // ellipse of the 3 mm flat stands 3 / sine round.
    let sine = 0.25 / 1.0625f64.sqrt();
    assert!((ridge(0.) / (0.5 * sine) - 1.).abs() < 1e-6);
    assert!((ridge(90.) / (0.25 * sine / 24.) - 1.).abs() < 1e-6);
}

/// Arcs are fitted to rows along X or Y, so with `fit_arcs` the choice is
/// between those; where no arc can be fitted it is among all.
#[test]
fn rows_for_arcs_lie_along_an_axis() {
    let part = vault([30., 30.], 45., 60., 8.);
    let arcs = direction(
        &operation(part.clone(), json!({"fit_arcs": true})),
        [60.; 2],
    );
    assert!([0., 90.].contains(&arcs.angle_deg), "{arcs:?}");
    assert_eq!((arcs.angles_compared, arcs.candidates.len()), (2, 2));
    assert!(arcs.reason.contains("fit_arcs"), "{arcs:?}");
    let limited = json!({
        "fit_arcs": true,
        "limits": within([30., 30.], 45., [50., 20.]),
        "contain_by": "center",
    });
    let free = direction(&operation(part, limited), [60.; 2]);
    assert_eq!(free.angle_deg, 135., "{free:?}");
}

/// Which way one-way rows cut depends on the angle: `cutting_sense` says which
/// is wanted, and `reverse` follows from it.
#[test]
fn cutting_sense_sets_the_chosen_rows_direction() {
    for (size, axis) in [([60., 20.], TraverseAxis::X), ([20., 60.], TraverseAxis::Y)] {
        for sense in ["climb", "conventional"] {
            let settings = json!({"one_way": true, "cutting_sense": sense});
            let op = operation(level(size, 6.), settings);
            let plan = planned(&op, size, CutterShape::Ball);
            assert_eq!(plan.op.axis, axis);
            // Along X the uncut stock is on a row's left: conventional.
            let climbs = plan.op.reverse == (axis == TraverseAxis::X);
            assert_eq!(climbs, sense == "climb");
            assert_eq!(plan.op.cutting_sense, None);
        }
    }
    let refused = |settings: Value| {
        ParallelPlan::prepare(
            operation(level([40., 40.], 6.), settings),
            &tool(CutterShape::Ball),
            &spec([40., 40.]),
            [0., 0., 14.],
            1,
            &NEVER,
        )
        .err()
        .unwrap()
    };
    let error = refused(json!({"cutting_sense": "climb"}));
    assert!(error.contains("needs one_way"), "{error}");
    let error = refused(json!({"cutting_sense": "climb", "one_way": true, "reverse": true}));
    assert!(error.contains("give one of them"), "{error}");
    let error = refused(json!({"axis": "y"}));
    assert!(error.contains("disagree"), "{error}");
    let error = refused(json!({"axis": "auto", "pass_angle_deg": null}));
    assert!(error.contains("pass_angle_deg \"auto\""), "{error}");
    let radial = json!({"pattern": {
        "kind": "radial", "center_mm": [20., 20.], "angular_step_deg": 30.
    }, "stepover_mm": 0.});
    let error = refused(radial);
    assert!(error.contains("raster pattern only"), "{error}");
}

#[test]
fn what_is_too_steep_every_way_is_refused_as_with_an_angle() {
    // A cone too steep for the stepover to be kept across any row.
    let part = round(|r| if r < 14.9999 { 8. } else { 0. });
    let settings = json!({"slope_aware_stepover": true, "stepover_mm": 0.001});
    let refused = |mut op: ParallelOperation, angle| {
        op.pass_angle_deg = Some(angle);
        ParallelPlan::prepare(
            op,
            &tool(CutterShape::Ball),
            &spec([40., 40.]),
            [0., 0., 14.],
            1,
            &NEVER,
        )
        .err()
        .unwrap()
    };
    let op = operation(part, settings);
    let given = refused(op.clone(), PassAngle::Degrees(30.));
    assert_eq!(given, ROWS_TOO_CLOSE);
    assert_eq!(refused(op, PassAngle::Auto), given);
}

fn cost(tenths: usize, seconds: f64, rows: f64, ridge: f64) -> Cost {
    Cost {
        tenths,
        seconds,
        path: 0.,
        rows,
        entries: 1.,
        ridge,
        stepover: None,
        refused: None,
    }
}
#[test]
fn time_settles_then_rows_then_ridge_then_the_axes() {
    let taken = |costs: &[Cost]| settle(costs).map(|(c, why)| (c.tenths, why));
    let x = cost(0, 100., 100., 1.);
    // More than 2% in time counts, whatever the rows.
    let faster = cost(300, 97., 300., 9.);
    assert_eq!(taken(&[x.clone(), faster]), Some((300, Reason::Time)));
    // Less does not, and the rows do.
    let fewer = cost(300, 101.9, 80., 9.);
    assert_eq!(taken(&[x.clone(), fewer]), Some((300, Reason::Rows)));
    let smoother = cost(300, 101.9, 102.9, 0.9);
    assert_eq!(taken(&[x.clone(), smoother]), Some((300, Reason::Ridge)));
    let alike = cost(300, 99., 99., 0.99);
    let y = cost(900, 99., 99., 0.99);
    assert_eq!(
        taken(&[alike.clone(), y.clone(), x.clone()]),
        Some((0, Reason::Axis))
    );
    assert_eq!(taken(&[alike, y]), Some((900, Reason::Axis)));
    // Between two alike off the axes, a row in a hundred is not worth twice
    // that much time.
    let (quick, slow) = (cost(300, 100., 100., 1.), cost(310, 101.9, 99., 1.));
    assert_eq!(taken(&[slow, quick]), Some((300, Reason::Time)));
    assert_eq!(taken(&[cost(0, f64::INFINITY, 0., 0.)]), None);
}

#[test]
fn edges_are_entered_where_they_turn_back() {
    let u_shape = [
        [0., 0.],
        [6., 0.],
        [6., 10.],
        [4., 10.],
        [4., 2.],
        [2., 2.],
        [2., 10.],
        [0., 10.],
    ];
    // Upwards the rows meet the foot, then the second leg anew; from the side
    // one leg, the foot and the other leg follow on.
    let count = |u: [f64; 2], v: [f64; 2], within: f64| {
        let along = u_shape.iter().map(|p| p[0] * v[0] + p[1] * v[1]);
        let (low, high) = along.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| {
            (l.min(x), h.max(x))
        });
        let n = ((high - low) / 0.5).round() as usize;
        // Off the corners, a quarter of a step in.
        let places: Vec<f64> = (0..n).map(|k| low + 0.125 + 0.5 * k as f64).collect();
        entered(
            &runs(&[u_shape.to_vec()], &places, [u, v]),
            &places,
            within,
            false,
        )
    };
    let (x, y) = ([1., 0.], [0., 1.]);
    // Up one arm and down to it again for the other, whichever way they step.
    assert_eq!(count(x, y, 1.), 2);
    assert_eq!(count(x, [0., -1.], 1.), 2);
    assert_eq!(count(y, x, 1.), 1);
    // Linked no farther than half the step to the next row: every run alone.
    assert!(count(y, x, 0.25) > 10);
}

#[test]
fn angles_are_written_as_degrees_or_auto() {
    for (text, angle) in [
        ("30", PassAngle::Degrees(30.)),
        ("-12.5", PassAngle::Degrees(-12.5)),
        ("\"auto\"", PassAngle::Auto),
    ] {
        let read: PassAngle = serde_json::from_str(text).unwrap();
        assert_eq!(read, angle);
        let again = serde_json::to_string(&read).unwrap();
        assert_eq!(serde_json::from_str::<PassAngle>(&again).unwrap(), angle);
    }
    let error = serde_json::from_str::<PassAngle>("\"best\"").unwrap_err();
    assert!(
        error.to_string().contains("degrees from +X, or \"auto\""),
        "{error}"
    );
}

/// The entries counted are the ones the plan makes: a strip of stock 4 mm wide
/// left standing askew of the rows, where the rows' ends lie near one another
/// at some angles and far apart at others.
#[test]
fn entries_are_those_of_the_plan() {
    let mut snapshot = Stock::new(spec([40., 40.])).unwrap().snapshot();
    for (k, cell) in snapshot.cells.iter_mut().enumerate() {
        let strip = (18..22).contains(&(k % 40)) && (5..35).contains(&(k / 40));
        let z = if strip { 5. } else { 4. };
        (cell.lower_mm, cell.upper_mm) = (z, z);
    }
    let standing = Stock::from_snapshot(snapshot).unwrap();
    let mill = tool(CutterShape::Ball);
    let prepare = |angle: Value| {
        let settings = json!({"rest_threshold_mm": 0.1, "pass_angle_deg": angle});
        let op = operation(level([40., 40.], 4.), settings);
        ParallelPlan::prepare_with_stock(op, &mill, &standing, [0., 0., 14.], 1, &NEVER).unwrap()
    };
    let chosen = prepare(json!("auto"))
        .report()
        .pass_direction
        .clone()
        .unwrap();
    let mut seen = vec![];
    for candidate in &chosen.candidates {
        let mut plan = prepare(json!(candidate.angle_deg));
        let mut stock = standing.clone();
        let (mut entries, mut seconds) = (0i32, 0.);
        while let Some(m) = plan.next_motion_with_stock(&stock, &NEVER).unwrap() {
            let sweep = crate::stock::SweepOptions::default();
            let cut = stock.preview_sweep(&mill.prepare().unwrap(), &m, 1., sweep, &NEVER);
            stock.apply_delta(&cut.unwrap()).unwrap();
            entries += i32::from(m.kind == MoveKind::Plunge);
            if let Some(feed) = m.feed_mm_min {
                seconds += 60. * m.curve.prepare(1e-5).unwrap().length_mm() / feed;
            }
        }
        seen.push((
            candidate.angle_deg,
            candidate.entries,
            entries,
            candidate.seconds,
            seconds,
        ));
    }
    // Where a row's end lies right at the distance rows are linked over, the
    // edge as the grid has it (to a few micrometres) may tell otherwise.
    let exact = seen.iter().filter(|s| s.1 == f64::from(s.2)).count();
    assert!(5 * exact >= 4 * seen.len(), "{exact} of {seen:?}");
    let off = |s: &(f64, f64, i32, Option<f64>, f64)| (s.1 - f64::from(s.2)).abs();
    assert!(seen.iter().all(|s| off(s) <= 2.), "{seen:?}");
    assert!(
        seen.iter().any(|s| s.2 == 1) && seen.iter().any(|s| s.2 > 10),
        "{seen:?}"
    );
    // And the angle taken is the fastest of them.
    let fastest = seen.iter().map(|s| s.4).fold(f64::INFINITY, f64::min);
    let taken = seen.iter().find(|s| s.0 == chosen.angle_deg).unwrap();
    assert!(
        taken.4 <= 1.03 * fastest,
        "{} of {seen:?}",
        chosen.angle_deg
    );
}

/// A fine mesh is looked at by an even part of its facets, the same ones however
/// it is written down.
#[test]
fn a_fine_mesh_is_drawn_from_evenly() {
    let mut facets = vec![];
    for i in 0..300 {
        for j in 0..300 {
            let q = |i: i32, j: i32| [0.1 * f64::from(i), 0.1 * f64::from(j), 1.];
            facets.push([q(i, j), q(i + 1, j), q(i + 1, j + 1)]);
        }
    }
    for among in [2, 9, 40] {
        let taken: Vec<&[Vec3; 3]> = facets.iter().filter(|t| drawn(t, among)).collect();
        for t in &taken {
            assert!(drawn(&[t[1], t[2], t[0]], among) && drawn(&[t[2], t[1], t[0]], among));
        }
        // A ninth of the plate at a time, within four times the scatter of a
        // draw by lot.
        let wanted = 10_000. / among as f64;
        for part in 0..9 {
            let here = taken.iter().filter(|t| {
                (t[0][0] / 10.).floor() * 3. + (t[0][1] / 10.).floor() == f64::from(part)
            });
            let count = here.count() as f64;
            assert!(
                (count - wanted).abs() < 4. * wanted.sqrt() + 1.,
                "{part}: {count} of {wanted}"
            );
        }
    }
}

/// The way between runs against a search of every run left each time.
#[test]
fn the_nearest_run_left_is_found() {
    let mut numbers = Numbers(4242);
    for _ in 0..300 {
        let rows = 1 + (numbers.next() * 40.) as usize;
        let mut at = 0.;
        let places: Vec<f64> = (0..rows)
            .map(|_| {
                at += 0.01 + numbers.next();
                at
            })
            .collect();
        let runs: Vec<Vec<[f64; 2]>> = (0..rows)
            .map(|_| {
                let mut t = -5. * numbers.next();
                (0..(numbers.next() * 4.) as usize)
                    .map(|_| {
                        let from = t + 2. * numbers.next();
                        t = from + 0.1 + 3. * numbers.next();
                        [from, t]
                    })
                    .collect()
            })
            .collect();
        let within = 2. * numbers.next();
        let mut left: Vec<(usize, [f64; 2])> = (0..rows)
            .flat_map(|r| runs[r].iter().map(move |run| (r, *run)))
            .collect();
        let mut plain = 0;
        let mut at: Option<(usize, f64)> = None;
        while !left.is_empty() {
            let far = |i: usize, end: usize| {
                at.map_or(if i + end == 0 { -1. } else { 0. }, |(r, t)| {
                    metallic::hypot(places[r] - places[left[i].0], t - left[i].1[end])
                })
            };
            let (i, end) = (0..left.len())
                .flat_map(|i| [(i, 0), (i, 1)])
                .min_by(|a, b| far(a.0, a.1).total_cmp(&far(b.0, b.1)))
                .unwrap();
            plain += usize::from(at.is_none() || far(i, end) > within);
            let (row, run) = left.remove(i);
            at = Some((row, run[1 - end]));
        }
        assert_eq!(entered(&runs, &places, within, false), plain);
    }
}
