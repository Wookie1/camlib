//! Mill-turn (#15): turned stock on tri-dexel rays against solids of
//! revolution sampled point by point and volumes in closed form, and whole
//! mill-turn programs against positions worked out here from the machine's
//! declaration (the spindle turning the work), not with the engine's
//! kinematics.
use camlib::{
    dexel::{Axis, DexelGrid, DexelStock, Ray},
    holes::{DepthReference, DrillingOperation, PeckMode},
    machine::{
        AllowedContact, Axis as MachineAxis, Body, Drive, Model, Mount, Options, Process,
        RapidMode, Solid, ToolCalibration,
    },
    motion::*,
    pocket::Operation,
    stock::SweepOptions,
    stream::{
        DEFAULT_FRAME_LIMIT, RunIdentity, StreamManifest, StreamProducer, StreamReceiver,
        decode_dexel_chunk_frame, decode_operation_control,
    },
    supplied::{SuppliedMove, SuppliedToolpathOperation},
    tool::*,
    turning::{
        body::{InsertBody, ToolBody},
        mill::*,
        ops::{ControlledPoint, TurnOperation, TurnToolChange, TurnToolSetting, TurningJob},
        profile::TurnProfile,
        stock::{RadiusBounds, TurnCell, TurnSide, TurnStock, TurnStockSection, TurnStockSpec},
        tool::{Hand, Holder, Insert, TurningTool},
    },
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

fn never() -> bool {
    false
}

/// A small generator with a fixed seed (Numerical Recipes' LCG constants).
struct Lcg(u32);
impl Lcg {
    fn share(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f64::from(self.0 >> 8) / f64::from(1u32 << 24)
    }
}

fn bar(z_min: f64, z_max: f64, radius: f64, cell: f64) -> TurnStockSpec {
    TurnStockSpec {
        version: 1,
        units: "mm".into(),
        z_min_mm: z_min,
        z_max_mm: z_max,
        outer_radius_mm: radius,
        bore_radius_mm: 0.,
        cell_mm: cell,
        max_cells: 100_000,
        sections: vec![],
    }
}
fn holds(spans: &[[f64; 2]], v: f64) -> bool {
    spans.iter().any(|s| s[0] <= v && v <= s[1])
}
/// A point of a ray: its coordinate along the axis and on the two others.
fn point_of(axis: usize, along: f64, cross: [f64; 2]) -> Vec3 {
    let [u, v] = DexelGrid::cross(axis);
    let mut p = [0.; 3];
    p[axis] = along;
    p[u] = cross[0];
    p[v] = cross[1];
    p
}

/// Random stepped bodies whose radii are known within bounds: the greatest
/// body the bounds allow must lie in the possible material and the least must
/// hold the certain, at every point tried of every ray's cross-section.
#[test]
fn converted_stock_encloses_random_turned_bodies() {
    let mut random = Lcg(7);
    for case in 0..6 {
        let mut spec = bar(-10., 2., 8., 0.5);
        spec.bore_radius_mm = if case % 2 == 0 { 0. } else { 1. };
        let mut z = -10.;
        while z < 2. {
            let end = f64::min(2., z + 1.3 + 2. * random.share());
            let end = if 2. - end < 0.2 { 2. } else { end };
            let outer = 4. + 3.5 * random.share();
            let inner = spec.bore_radius_mm + 2. * random.share();
            spec.sections.push(TurnStockSection {
                z_mm: [z, end],
                outer_mm: [outer, outer + 0.4 * random.share()],
                inner_mm: if case % 3 == 0 {
                    [spec.bore_radius_mm; 2]
                } else {
                    [inner, inner + 0.4 * random.share()]
                },
            });
            z = end;
        }
        let sections = spec.sections.clone();
        let stock = TurnStock::new(spec).unwrap();
        // Cells that share no boundary with the turned stock's bins.
        let dexel = stock
            .to_dexel(0.7, 1_000_000, 10_000_000, &never)
            .unwrap();
        let grid = dexel.grid();
        let radius_bounds = |z: f64| {
            sections
                .iter()
                .find(|s| s.z_mm[0] < z && z < s.z_mm[1])
                .map(|s| (s.outer_mm, s.inner_mm))
        };
        let mut tried = [0; 2];
        for axis in 0..3 {
            let [u, v] = DexelGrid::cross(axis);
            for (index, ray) in dexel.rays(axis).iter().enumerate() {
                let (iu, iv) = (index % grid.cells[u], index / grid.cells[u]);
                for _ in 0..4 {
                    let cross = [(u, iu), (v, iv)].map(|(w, i)| {
                        let (a, b) = (dexel.cell_bound(w, i), dexel.cell_bound(w, i + 1));
                        a + (b - a) * random.share()
                    });
                    let (a, b) = (dexel.spec().min_mm[axis], dexel.spec().max_mm[axis]);
                    let along = a + (b - a) * random.share();
                    let p = point_of(axis, along, cross);
                    let Some((outer, inner)) = radius_bounds(p[2]) else {
                        continue;
                    };
                    let r = p[0].hypot(p[1]);
                    if r <= outer[1] && r >= inner[0] {
                        assert!(
                            holds(ray.possible.as_slice(), along),
                            "case {case}: material at {p:?} is lost from axis {axis}"
                        );
                        tried[0] += 1;
                    }
                    if holds(ray.certain.as_slice(), along) {
                        assert!(
                            r <= outer[0] && r >= inner[1],
                            "case {case}: {p:?} on axis {axis} is claimed and may be empty"
                        );
                        tried[1] += 1;
                    }
                }
            }
        }
        assert!(tried[0] > 1000 && tried[1] > 100, "{tried:?}");
        // The volumes of the two bodies, in closed form.
        let volume = |k: usize| -> f64 {
            sections
                .iter()
                .map(|s| {
                    let (o, i) = if k == 0 {
                        (s.outer_mm[0], s.inner_mm[1])
                    } else {
                        (s.outer_mm[1], s.inner_mm[0])
                    };
                    PI * (o * o - i * i) * (s.z_mm[1] - s.z_mm[0])
                })
                .sum()
        };
        let v = dexel.volume();
        for [certain, possible] in v.grids_mm3 {
            assert!(certain <= volume(0) && volume(1) <= possible);
        }
    }
}

/// The bounds close on the body as the rays get finer: an exact cylinder and
/// its bore, r 6 less r 2, 12 long.
#[test]
fn converted_stock_is_as_fine_as_its_rays() {
    let mut spec = bar(0., 12., 6., 0.5);
    spec.bore_radius_mm = 2.;
    let stock = TurnStock::new(spec).unwrap();
    let exact = PI * (36. - 4.) * 12.;
    let mut before = f64::INFINITY;
    for cell in [1., 0.5, 0.25] {
        let v = stock
            .to_dexel(cell, 1_000_000, 10_000_000, &never)
            .unwrap()
            .volume();
        assert!(v.remaining_lower_mm3 <= exact && exact <= v.remaining_upper_mm3);
        let gap = v.remaining_upper_mm3 - v.remaining_lower_mm3;
        // The surface's area times a cell and its diagonal, at most:
        // 2 pi (6 + 2) 12 (1 + sqrt 2) cell.
        assert!(gap <= 2. * PI * 8. * 12. * (1. + 2f64.sqrt()) * cell, "{gap}");
        assert!(gap < 0.7 * before, "{gap} after {before}");
        before = gap;
    }
}

/// A ring cut into the face (a face groove) is gone from the possible
/// material where it covers whole cells, and never claimed where it reaches.
#[test]
fn a_face_groove_is_out_of_the_converted_stock() {
    let spec = bar(-10., 0., 10., 0.5);
    let whole = TurnCell {
        outer: RadiusBounds {
            lower_mm: 10.,
            upper_mm: 10.,
        },
        inner: RadiusBounds {
            lower_mm: 0.,
            upper_mm: 0.,
        },
    };
    // Between radius 4 and 7, from z -3 to the face.
    let stock = TurnStock::from_parts(spec, vec![whole; 20], vec![[-3., 0., 4., 7.]]).unwrap();
    let dexel = stock.to_dexel(0.5, 1_000_000, 10_000_000, &never).unwrap();
    let ray = |axis: usize, at: [f64; 2]| -> &Ray {
        let [u, v] = DexelGrid::cross(axis);
        let i = [(u, at[0]), (v, at[1])].map(|(w, x)| {
            ((x - dexel.spec().min_mm[w]) / dexel.grid().step_mm[w]).floor() as usize
        });
        &dexel.rays(axis)[i[1] * dexel.grid().cells[u] + i[0]]
    };
    // Along Z at radius 5.5: solid to the groove's bottom.
    let r = ray(2, [5.25, 0.25]);
    assert_eq!(r.possible.as_slice(), &[[-10., -3.]]);
    assert_eq!(r.certain.as_slice(), &[[-10., -3.]]);
    // Along X near the centre, z -1.25: cross-section y 0 to 0.5. The groove
    // is certainly empty from sqrt(16) to sqrt(49 - 0.25) and reaches from
    // sqrt(16 - 0.25) to 7.
    let r = ray(0, [0.25, -1.25]);
    let (possible, certain) = (r.possible.as_slice(), r.certain.as_slice());
    assert_eq!((possible.len(), certain.len()), (3, 3));
    for (span, want) in [
        (possible[1], [-4., 4.]),
        (certain[1], [-(15.75f64.sqrt()), 15.75f64.sqrt()]),
        (possible[2], [48.75f64.sqrt(), 10.]),
        (certain[2], [7., 99.75f64.sqrt()]),
    ] {
        assert!(
            (span[0] - want[0]).abs() < 1e-6 && (span[1] - want[1]).abs() < 1e-6,
            "{span:?} is not {want:?}"
        );
    }
    // Behind the groove nothing changed.
    assert_eq!(ray(0, [0.25, -5.25]).possible.len(), 1);
}

fn end_mill(id: &str, diameter: f64, cutting: f64, stickout: f64) -> ToolAssembly {
    ToolAssembly {
        id: id.into(),
        cutter: Cutter {
            id: format!("{id}-cutter"),
            name: String::new(),
            shape: CutterShape::Flat,
            diameter_mm: diameter,
            cutting_length_mm: cutting,
            overall_length_mm: stickout + 20.,
            shank_diameter_mm: diameter,
            flutes: 2,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: stickout,
        gauge_length_mm: stickout + 30.,
        holders: vec![HolderSection {
            z_min_mm: stickout,
            z_max_mm: stickout + 30.,
            radius_min_mm: diameter / 2. + 3.,
            radius_max_mm: diameter / 2. + 3.,
        }],
    }
}
fn line(start: Vec3, end: Vec3) -> Curve {
    Curve::Line { start, end }
}
fn cut(id: u64, tool: &str, curve: Curve) -> Motion {
    Motion {
        id,
        operation: "op".into(),
        tool: tool.into(),
        kind: MoveKind::Cut,
        curve,
        feed_mm_min: Some(100.),
        axis: Default::default(),
    }
}

/// #15's acceptance on the stock alone (V-13): a shaft of radius 8 with a
/// cross hole of its own radius, which removes 16 r^3 / 3 = 2730.667, and a
/// flat 6 from the axis over the last 10 mm, which removes the segment
/// r^2 acos(d / r) - d sqrt(r^2 - d^2) = 64 acos(0.75) - 6 sqrt(28) = 14.506
/// times 10. Turned, then drilled and milled, in one stock.
#[test]
fn a_shaft_with_a_cross_hole_of_its_own_radius_and_a_flat() {
    let shaft = TurnStock::new(bar(-40., 0., 8., 0.25)).unwrap();
    let mut stock = shaft.to_dexel(0.25, 1_000_000, 10_000_000, &never).unwrap();
    let options = SweepOptions {
        max_tip_step_mm: 1.,
        ..Default::default()
    };
    let drill = end_mill("hole", 16., 20., 30.).prepare().unwrap();
    let mill = end_mill("flat", 10., 20., 30.).prepare().unwrap();
    for (tool, motion) in [
        (&drill, cut(1, "hole", line([12., 0., -15.], [-9., 0., -15.]))),
        // Across the shaft at x = 6: z -40 to -30, past both sides.
        (&mill, cut(2, "flat", line([6., -15., -35.], [6., 15., -35.]))),
    ] {
        let delta = stock
            .preview_sweep_axis(tool, &motion, 1., Axis::PosX, options, &never)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
    }
    let (r, d) = (8f64, 6f64);
    let hole = 16. * r.powi(3) / 3.;
    let flat = (r * r * (d / r).acos() - d * (r * r - d * d).sqrt()) * 10.;
    let exact = PI * r * r * 40. - hole - flat;
    let v = stock.volume();
    assert!(
        v.remaining_lower_mm3 <= exact && exact <= v.remaining_upper_mm3,
        "{exact} not in {v:?}"
    );
    // Neither feature could be missing: either alone is more than what the
    // bounds leave open on the side that would hide it.
    assert!(v.remaining_upper_mm3 < exact + hole);
    let without_flat = {
        let mut s = shaft.to_dexel(0.25, 1_000_000, 10_000_000, &never).unwrap();
        let delta = s
            .preview_sweep_axis(
                &drill,
                &cut(1, "hole", line([12., 0., -15.], [-9., 0., -15.])),
                1.,
                Axis::PosX,
                options,
                &never,
            )
            .unwrap();
        s.apply_delta(&delta).unwrap();
        s.volume().remaining_upper_mm3
    };
    // The same bounds with and without the flat differ by the flat, to the
    // width of a cell along its edges.
    let taken = without_flat - v.remaining_upper_mm3;
    assert!((taken - flat).abs() < 0.25 * flat, "{taken} for {flat}");
}

fn same_rays(a: &DexelStock, b: &DexelStock) {
    for axis in 0..3 {
        for (i, (p, q)) in a.rays(axis).iter().zip(b.rays(axis)).enumerate() {
            for (s, t) in [(&p.possible, &q.possible), (&p.certain, &q.certain)] {
                let (s, t) = (s.as_slice(), t.as_slice());
                assert!(
                    s.len() == t.len()
                        && s.iter()
                            .zip(t)
                            .all(|(s, t)| (s[0] - t[0]).abs() < 1e-7 && (s[1] - t[1]).abs() < 1e-7),
                    "axis {axis} ray {i}: {s:?} and {t:?}"
                );
            }
        }
    }
}

/// Turning after milling: a shaft cross drilled, then turned down and bored,
/// is ray for ray the shaft turned down and bored, then cross drilled.
#[test]
fn turning_after_milling_leaves_what_turning_first_would() {
    let section = |z_mm, outer: f64, inner: f64| TurnStockSection {
        z_mm,
        outer_mm: [outer, outer],
        inner_mm: [inner, inner],
    };
    let before = TurnStock::new(bar(-30., 0., 10., 0.5)).unwrap();
    let mut spec = bar(-30., 0., 10., 0.5);
    spec.sections = vec![
        section([-30., -20.], 10., 0.),
        section([-20., -8.], 7., 0.),
        section([-8., 0.], 7., 3.),
    ];
    let after = TurnStock::new(spec).unwrap();
    let tool = end_mill("hole", 5., 25., 30.).prepare().unwrap();
    let motion = cut(1, "hole", line([14., 0., -14.], [-11., 0., -14.]));
    let options = SweepOptions {
        max_tip_step_mm: 1.,
        ..Default::default()
    };
    let drill = |stock: &mut DexelStock| {
        let delta = stock
            .preview_sweep_axis(&tool, &motion, 1., Axis::PosX, options, &never)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
    };
    let mut milled_first = before.to_dexel(0.5, 1_000_000, 10_000_000, &never).unwrap();
    drill(&mut milled_first);
    let changes = after.turned_rays(&milled_first, &never).unwrap();
    assert!(!changes.is_empty());
    let turn = cut(2, "insert", line([7., 0., 1.], [7., 0., -20.]));
    milled_first.apply_changes(&turn, 1., &changes).unwrap();
    let mut turned_first = after.to_dexel(0.5, 1_000_000, 10_000_000, &never).unwrap();
    drill(&mut turned_first);
    same_rays(&milled_first, &turned_first);
    // Nothing more to take: the same cut again changes no ray.
    assert!(after.turned_rays(&milled_first, &never).unwrap().is_empty());
}

// Whole programs.

fn cnmg() -> TurnToolSetting {
    let insert = Insert::iso_turning(80., 95., 12., 0.8).unwrap();
    let holder = Holder::rectangle(&insert, 0.8, TurnSide::Outer, 20., 100., 0.).unwrap();
    TurnToolSetting {
        tool: TurningTool {
            id: "cnmg".into(),
            insert,
            nose_radius_mm: 0.8,
            side: TurnSide::Outer,
            hand: Hand::Right,
            holder,
            // A 3 mm insert with 7 degrees of clearance on a flat seat.
            body: Some(ToolBody {
                insert: Some(InsertBody {
                    insert_thickness_mm: 3.,
                    insert_clearance_deg: 7.,
                    rake_deg: 0.,
                    inclination_deg: 0.,
                    edge_deg: 5.,
                    curved_for_diameter_mm: None,
                    blade_clearance: None,
                    size_tolerance: None,
                }),
                holder_y_mm: [-10., 2.],
                bar_axis_y_mm: 0.,
                solid_bar: None,
                model: None,
            }),
        },
        number: 1,
        offset: 1,
        carriage_to_tip_mm: None,
    }
}
fn live(tool: ToolAssembly, number: u32, station: Station) -> LiveTool {
    LiveTool {
        tool,
        number,
        offset: number,
        station,
    }
}
fn lathe() -> LatheAxes {
    LatheAxes {
        c: CAxis {
            positive_about_z: true,
            travel_rad: None,
            max_rate_rad_s: 10.,
            clamped: true,
        },
        x_travel_mm: [-30., 60.],
        y_travel_mm: None,
        z_travel_mm: [-60., 60.],
        rapid_mm_min: [10_000.; 3],
        independent_rapids: false,
        max_feed_mm_min: 5_000.,
        polar: Some(FedMode {
            traverse_feed_mm_min: 3_000.,
        }),
        cylindrical: Some(FedMode {
            traverse_feed_mm_min: 3_000.,
        }),
        chuck_radius_mm: None,
        bodies: vec![],
    }
}
/// A shaft of radius 10 to z -20 and 15 to z -40 from a bar of radius 20.
fn job(operations: Vec<MillTurnOperation>) -> MillTurnJob {
    MillTurnJob {
        turning: TurningJob {
            id: "shaft".into(),
            stock: bar(-60., 2., 20., 0.25),
            part: TurnProfile {
                points: vec![
                    [0., 0., 0.],
                    [10., 0., 0.],
                    [10., -20., 0.],
                    [15., -20., 0.],
                    [15., -40., 0.],
                ],
            },
            bore: None,
            chuck_z_mm: -50.,
            grip: None,
            tools: vec![cnmg()],
            operations: vec![],
            initial_position_mm: [40., 20.],
            clearance_mm: 2.,
            tolerance_mm: 1e-3,
            feed_per_rev: false,
            face_grooves: vec![],
            controlled_point: ControlledPoint::Tip,
            tool_change: TurnToolChange::TipKept,
        },
        machine: lathe(),
        live_tools: vec![
            live(end_mill("cross", 6., 40., 50.), 5, Station::Radial),
            live(end_mill("keymill", 10., 20., 30.), 6, Station::Radial),
            live(end_mill("face", 4., 10., 20.), 7, Station::Axial),
        ],
        operations,
        cell_size_mm: 0.5,
        max_rays: 2_000_000,
        max_intervals: 20_000_000,
        sweep: SweepOptions::default(),
        tolerance_mm: 0.005,
        part: None,
        tool_change_position_mm: None,
        crash_model: None,
    }
}
fn turn(operation: TurnOperation) -> MillTurnOperation {
    MillTurnOperation::Turn {
        operation: Box::new(operation),
    }
}
fn face_and_rough() -> [MillTurnOperation; 2] {
    [
        turn(TurnOperation::Face {
            id: "facing".into(),
            tool: "cnmg".into(),
            z_mm: 0.,
            stepdown_mm: 1.,
            finish_depth_mm: None,
            finish_feed_mm_rev: None,
            feed_mm_rev: 0.15,
            rpm: 1200.,
            surface_speed_m_min: None,
        }),
        turn(TurnOperation::Rough {
            id: "rough".into(),
            tool: "cnmg".into(),
            depth_of_cut_mm: 2.,
            allowance_mm: 0.3,
            feed_mm_rev: 0.25,
            rpm: 1200.,
            surface_speed_m_min: None,
            retract_mm: 0.5,
            z_from_mm: None,
            z_to_mm: None,
        }),
    ]
}
fn finish() -> MillTurnOperation {
    turn(TurnOperation::Finish {
        id: "finish".into(),
        tool: "cnmg".into(),
        allowance_mm: 0.,
        feed_mm_rev: 0.1,
        rpm: 1500.,
        surface_speed_m_min: None,
        compensation: Default::default(),
        z_from_mm: None,
        z_to_mm: None,
    })
}
/// A 6 mm hole through the shaft at z -10, from the angle given.
fn cross_hole(angle: f64) -> MillTurnOperation {
    MillTurnOperation::Mill {
        operation: Box::new(Operation::Drilling(DrillingOperation {
            id: "cross-hole".into(),
            tool: "cross".into(),
            centers_mm: vec![[0., -10.]],
            ordering: None,
            depth_z_mm: -12.,
            depth_reference: DepthReference::Tip,
            peck_mm: None,
            peck_mode: PeckMode::FullRetract,
            retract_z_mm: None,
            chip_break_lift_mm: 0.5,
            reentry_clearance_mm: 0.5,
            allow_breakthrough_mm: 0.,
            clearance_z_mm: 25.,
            feed_mm_min: 200.,
            retract_feed_mm_min: 1000.,
            tolerance_mm: 1e-4,
            spindle_rpm: 2000.,
            work_offset: 1,
            tool_number: 5,
            length_register: 5,
            coolant: Coolant::Flood,
            dwell_s: None,
            canned_cycle: false,
            r_plane_travel: false,
            peck_schedule: None,
            preparation: None,
            limits: None,
        })),
        at: Place::Radial {
            angles_rad: vec![angle],
            z_mm: None,
        },
    }
}
/// A flat 9 from the axis over the front of the shaft, at the angle given:
/// 8.72 wide, under the 10 mm cutter on the centre line.
fn flat(angle: f64) -> MillTurnOperation {
    MillTurnOperation::Centreline {
        operation: CentrelinePasses {
            id: "flat".into(),
            tool: "keymill".into(),
            angles_rad: vec![angle],
            z_from_mm: 12.,
            z_to_mm: -5.,
            top_radius_mm: 10.,
            floor_radius_mm: 9.,
            stepdown_mm: 0.5,
            clearance_radius_mm: 22.,
            feed_mm_min: 300.,
            plunge_feed_mm_min: 100.,
            ramp_angle_rad: None,
            spindle_rpm: 3000.,
            coolant: Coolant::Flood,
        },
    }
}
fn ray(stock: &DexelStock, axis: usize, at: [f64; 2]) -> &Ray {
    let [u, v] = DexelGrid::cross(axis);
    let i = [(u, at[0]), (v, at[1])]
        .map(|(w, x)| ((x - stock.spec().min_mm[w]) / stock.grid().step_mm[w]).floor() as usize);
    &stock.rays(axis)[i[1] * stock.grid().cells[u] + i[0]]
}
fn blocks(events: &[MillTurnEvent]) -> Vec<&MillBlock> {
    events
        .iter()
        .filter_map(|e| match e {
            MillTurnEvent::Block { block } => Some(block),
            _ => None,
        })
        .collect()
}

/// #15's acceptance: turned, cross drilled and flatted in one job; the stock
/// shows both. The same program run again as events leaves the same stock.
#[test]
fn a_turned_shaft_gets_a_cross_hole_and_a_flat_in_one_job() {
    let [facing, rough] = face_and_rough();
    let j = job(vec![facing, rough, finish(), cross_hole(FRAC_PI_2), flat(PI)]);
    let run = plan(&j, &never).unwrap();
    let stock = run.stock.as_ref().unwrap();
    // The hole runs along the part's Y: rays along Y at x 0.25, z -10.25
    // (cross coordinates of a Y ray: z, x) meet nothing.
    assert!(ray(stock, 1, [-10.25, 0.25]).possible.is_empty());
    // Beside it (4 off its axis along the spindle) the shaft is whole.
    let beside = ray(stock, 1, [-15.25, 0.25]).certain.as_slice();
    assert!(beside.len() == 1 && beside[0][1] - beside[0][0] > 19.8);
    // The flat faces -X: a ray along X in front of the hole starts at -9.
    let r = ray(stock, 0, [0.25, -4.25]);
    let (p, c) = (r.possible.as_slice(), r.certain.as_slice());
    // (To half a cell's diagonal, 0.354, where the cutter's end lies.)
    assert!((p[0][0] + 9.).abs() < 0.36 && (c[0][0] + 9.).abs() < 0.36, "{p:?} {c:?}");
    assert!((p[0][1] - 10.).abs() < 0.05 && (c[0][1] - 10.).abs() < 0.05);
    // Behind it the shaft still reaches -10.
    assert!((ray(stock, 0, [0.25, -17.25]).possible.as_slice()[0][0] + 10.).abs() < 0.05);

    // The spindle is a spindle, then the C axis, then a spindle again; it is
    // clamped for the feeds and free whenever C turns.
    let modes: Vec<SpindleMode> = run
        .events
        .iter()
        .filter_map(|e| match e {
            MillTurnEvent::SpindleMode { mode } => Some(*mode),
            _ => None,
        })
        .collect();
    assert_eq!(modes, [SpindleMode::CAxis, SpindleMode::Turning]);
    let mut clamped = false;
    for e in &run.events {
        match e {
            MillTurnEvent::Clamp { on } => clamped = *on,
            MillTurnEvent::Block { block } => {
                assert!(!clamped || block.c_rad[0] == block.c_rad[1]);
                assert!(clamped || block.feed_mm_min.is_none(), "{block:?}");
            }
            _ => {}
        }
    }
    // A positive C turns the work about +Z, so the hole at +90 degrees comes
    // under the tool at C -90, and the tip is where the hole is in the part.
    let hole = blocks(&run.events)
        .into_iter()
        .find(|b| b.operation == "cross-hole" && b.kind == MoveKind::Plunge)
        .unwrap();
    assert!((hole.c_rad[0] + FRAC_PI_2).abs() < 1e-12);
    for (p, want) in [
        (hole.curve.end(), [-12., 0., -10.]),
        (hole.tip_mm[1], [0., -12., -10.]),
    ] {
        assert!((0..3).all(|i| (p[i] - want[i]).abs() < 1e-9), "{p:?}");
    }

    let again = replay(&j, run.events.clone(), &never).unwrap();
    assert_eq!(again.turned.cells(), run.turned.cells());
    same_rays(again.stock.as_ref().unwrap(), stock);
    let report = run.report(&j, &never).unwrap();
    assert_eq!(report["operations"].as_array().unwrap().len(), 5);
    assert_eq!(report["turning"]["complete"], true);
    let left = &report["remaining_volume_mm3"];
    assert!(left[0].as_f64().unwrap() < left[1].as_f64().unwrap());
}

/// The finishing pass after the hole and the flat, not before: the program
/// goes back to turning, and the stock is the same to the finish's bounds.
#[test]
fn turning_follows_milling_in_the_same_job() {
    let [facing, rough] = face_and_rough();
    let j = job(vec![facing, rough, cross_hole(FRAC_PI_2), flat(PI), finish()]);
    let run = plan(&j, &never).unwrap();
    let stock = run.stock.as_ref().unwrap();
    assert!(ray(stock, 1, [-10.25, 0.25]).possible.is_empty());
    let r = ray(stock, 0, [0.25, -4.25]).possible.as_slice();
    // The flat stays at -9 and the other side is turned from 10.3 to 10.
    assert!((r[0][0] + 9.).abs() < 0.36 && (r[0][1] - 10.).abs() < 0.05, "{r:?}");
    let modes = run
        .events
        .iter()
        .filter(|e| matches!(e, MillTurnEvent::SpindleMode { .. }))
        .count();
    assert_eq!(modes, 2);
    let again = replay(&j, run.events.clone(), &never).unwrap();
    assert_eq!(again.turned.cells(), run.turned.cells());
    same_rays(again.stock.as_ref().unwrap(), stock);
}

/// The caller's own moves on a bar with no turning, front at z 0.
fn supplied(tool: &str, points: &[Vec3], at: Place) -> MillTurnJob {
    let mut moves = vec![];
    for (k, w) in points.windows(2).enumerate() {
        let (kind, feed) = match k {
            0 => (MoveKind::Plunge, 100.),
            _ if k + 2 == points.len() => (MoveKind::Retract, 1000.),
            _ => (MoveKind::Cut, 300.),
        };
        moves.push(SuppliedMove {
            kind,
            curve: line(w[0], w[1]),
            feed_mm_min: Some(feed),
        });
    }
    let mut j = job(vec![MillTurnOperation::Mill {
        operation: Box::new(Operation::SuppliedToolpath(SuppliedToolpathOperation {
            id: "moves".into(),
            tool: tool.into(),
            clearance_z_mm: points[0][2],
            motions: moves,
            tolerance_mm: 1e-4,
            spindle_rpm: 5000.,
            work_offset: 1,
            tool_number: 7,
            length_register: 7,
            coolant: Coolant::Off,
            limits: None,
        })),
        at,
    }]);
    j.turning.stock = bar(-40., 0., 20., 0.5);
    j.turning.part.points = vec![[0., 0., 0.], [15., 0., 0.], [15., -30., 0.]];
    j.turning.chuck_z_mm = -35.;
    j.cell_size_mm = 1.;
    j
}
/// Where the lathe's tool is on the part with C at `c`: the work has turned
/// by `c` about the spindle (the other way when `positive` is false), so the
/// part sees the tool turned back by as much.
fn on_part(tip: Vec3, c: f64, positive: bool) -> Vec3 {
    let back = if positive { -c } else { c };
    let (s, k) = back.sin_cos();
    [tip[0] * k - tip[1] * s, tip[0] * s + tip[1] * k, tip[2]]
}
fn at(b: &MillBlock, t: f64) -> (Vec3, f64) {
    let (p, q) = (b.curve.start(), b.curve.end());
    (
        std::array::from_fn(|i| p[i] + t * (q[i] - p[i])),
        b.c_rad[0] + t * (b.c_rad[1] - b.c_rad[0]),
    )
}

/// A straight line on the face, run by C and X: at every moment of every
/// block, with the axes at their linear places, the tip is on the line to the
/// job's tolerance, whichever way the machine's C turns.
#[test]
fn a_line_on_the_face_by_c_and_x_stays_on_the_line() {
    let place = |angle: f64| Place::Face {
        angles_rad: vec![angle],
        path: FacePath::Joints,
    };
    // Passing 5 from the centre, and 0.02 from it.
    for (positive, y, angle) in [(true, 5., 0.), (false, 5., 0.7), (true, 0.02, 0.), (false, -0.02, 0.)] {
        let mut j = supplied(
            "face",
            &[[-9., y, 3.], [-9., y, -1.], [11., y, -1.], [11., y, 3.]],
            place(angle),
        );
        j.machine.c.positive_about_z = positive;
        let run = plan(&j, &never).unwrap();
        let cuts: Vec<&MillBlock> = blocks(&run.events)
            .into_iter()
            .filter(|b| b.kind == MoveKind::Cut)
            .collect();
        assert!(cuts.len() > 1, "one block of C and X is no line");
        let (sin, cos) = f64::sin_cos(angle);
        let mut furthest = -9.;
        let mut seconds = 0.;
        for b in &cuts {
            for k in 0..=50 {
                let (tip, c) = at(b, f64::from(k) / 50.);
                let p = on_part(tip, c, positive);
                // Back into the plan's axes.
                let q = [p[0] * cos + p[1] * sin, p[1] * cos - p[0] * sin];
                assert!((q[1] - y).abs() <= 0.005 + 1e-9, "{q:?} off the line by C and X");
                assert!(q[0] >= furthest - 0.011 && q[0] <= 11.006);
                furthest = f64::max(furthest, q[0]);
            }
            assert!((b.c_rad[1] - b.c_rad[0]).abs() / b.seconds <= 10. + 1e-9);
            seconds += b.seconds;
        }
        assert!((furthest - 11.).abs() < 0.006);
        // 20 mm at 300 mm/min, or longer where C is at its limit.
        assert!(seconds >= 4. - 1e-9, "{seconds}");
        replay(&j, run.events, &never).unwrap();
    }
}

/// Through the centre (docs/multi-axis.md 9.1): where X may pass it the line
/// is one block with C still; where it may not, C turns the work half round
/// under the tool standing on the axis.
#[test]
fn a_line_through_the_centre() {
    let points = [[-8., -6., 3.], [-8., -6., -1.], [8., 6., -1.], [8., 6., 3.]];
    let place = Place::Face {
        angles_rad: vec![0.],
        path: FacePath::Joints,
    };
    let j = supplied("face", &points, place.clone());
    let run = plan(&j, &never).unwrap();
    let cuts: Vec<MillBlock> = blocks(&run.events)
        .into_iter()
        .filter(|b| b.kind == MoveKind::Cut)
        .cloned()
        .collect();
    assert_eq!(cuts.len(), 1);
    assert_eq!(cuts[0].c_rad[0], cuts[0].c_rad[1]);
    assert!((cuts[0].curve.start()[0] - 10.).abs() < 1e-9);
    assert!((cuts[0].curve.end()[0] + 10.).abs() < 1e-9);
    for (t, want) in [(0., [-8., -6.]), (0.5, [0., 0.]), (1., [8., 6.])] {
        let (tip, c) = at(&cuts[0], t);
        let p = on_part(tip, c, true);
        assert!((p[0] - want[0]).abs() < 1e-9 && (p[1] - want[1]).abs() < 1e-9);
    }

    let mut short = supplied("face", &points, place.clone());
    short.machine.x_travel_mm = [-1., 60.];
    let run = plan(&short, &never).unwrap();
    let cutting: Vec<MillBlock> = blocks(&run.events)
        .into_iter()
        .filter(|b| matches!(b.kind, MoveKind::Cut | MoveKind::Link))
        .cloned()
        .collect();
    assert_eq!(cutting.len(), 3);
    let turn = &cutting[1];
    assert_eq!((turn.kind, turn.feed_mm_min), (MoveKind::Link, None));
    assert_eq!(turn.curve.start(), [0., 0., -1.]);
    assert_eq!(turn.curve.end(), [0., 0., -1.]);
    assert!(((turn.c_rad[1] - turn.c_rad[0]).abs() - PI).abs() < 1e-9);
    // Half a turn at 10 rad/s.
    assert!((turn.seconds - PI / 10.).abs() < 1e-12);
    let (tip, c) = at(&cutting[2], 1.);
    let p = on_part(tip, c, true);
    assert!((p[0] - 8.).abs() < 1e-9 && (p[1] - 6.).abs() < 1e-9);
    // Both ways cut the same slot.
    let long = plan(&j, &never).unwrap().stock.unwrap().volume();
    let turned = run.stock.unwrap().volume();
    assert!((long.remaining_upper_mm3 - turned.remaining_upper_mm3).abs() < 5.);

    // The control's polar mode must not cross the centre.
    let polar = supplied(
        "face",
        &points,
        Place::Face {
            angles_rad: vec![0.],
            path: FacePath::Polar,
        },
    );
    let refused = plan(&polar, &never).err().unwrap();
    assert!(refused.contains("centre line"), "{refused}");
}

/// In the polar mode the program holds the line itself; C follows the tip
/// round the axis and is back at zero when the mode ends.
#[test]
fn the_polar_mode_keeps_the_line_and_c_follows() {
    let points = [[-9., 5., 3.], [-9., 5., -1.], [11., 5., -1.], [11., 5., 3.]];
    let j = supplied(
        "face",
        &points,
        Place::Face {
            angles_rad: vec![0.],
            path: FacePath::Polar,
        },
    );
    let run = plan(&j, &never).unwrap();
    let modes: Vec<Interpolation> = run
        .events
        .iter()
        .filter_map(|e| match e {
            MillTurnEvent::Interpolation { interpolation } => Some(*interpolation),
            _ => None,
        })
        .collect();
    assert_eq!(modes, [Interpolation::Polar, Interpolation::Joints]);
    let all = blocks(&run.events);
    let cuts: Vec<&&MillBlock> = all.iter().filter(|b| b.kind == MoveKind::Cut).collect();
    assert_eq!(cuts.len(), 1);
    assert_eq!(cuts[0].curve, line([-9., 5., -1.], [11., 5., -1.]));
    // The work turned about +Z by C brings the tip's angle to X: C is less
    // that angle, on the turn it came by.
    for (k, p) in [(0, [-9f64, 5f64]), (1, [11., 5.])] {
        let c = cuts[0].c_rad[k];
        let off = (c + p[1].atan2(p[0])) / TAU;
        assert!((off - off.round()).abs() < 1e-12, "{c}");
    }
    // The line passes the axis on its +Y side: C turns by the angle between
    // the ends, not the long way.
    let swing = (5f64.atan2(-9.) - 5f64.atan2(11.)).abs();
    assert!(((cuts[0].c_rad[1] - cuts[0].c_rad[0]).abs() - swing).abs() < 1e-12);
    // Moves across are fed: a rapid's path in the mode is not stated.
    for b in &all {
        let (p, q) = (b.curve.start(), b.curve.end());
        let across = p[0] != q[0] || p[1] != q[1];
        assert!(!across || b.feed_mm_min.is_some(), "{b:?}");
    }
    let last = all.last().unwrap();
    let turns = last.c_rad[1] / TAU;
    assert!((turns - turns.round()).abs() < 1e-9);
    replay(&j, run.events.clone(), &never).unwrap();
}

/// Work wrapped round the diameter: a line of the drawing half round the bar,
/// planned by `camlib::wrap` as a chain of moves with a turning tool, is one
/// block of X, Z and C, and its tip is where the drawing wrapped on the
/// cylinder puts it all along (docs/multi-axis.md 7.1), for both signs of C.
#[test]
fn a_wrapped_line_is_one_block_and_on_the_cylinder() {
    for positive in [true, false] {
        // The drawing: x along the spindle toward the chuck, y round toward
        // greater angles as arc length on radius 20, z out from there. From
        // (10, 0) to (16, 20 pi), 4 deep.
        let operation: Operation = serde_json::from_value(serde_json::json!({
            "kind": "wrap",
            "id": "moves",
            "tool": "keymill",
            "work": {
                "kind": "trace",
                "id": "moves",
                "tool": "keymill",
                "paths": [{
                    "start_mm": [10., 0.],
                    "segments": [{"kind": "line", "end_mm": [16., 20. * PI]}],
                }],
                "top_z_mm": 0.,
                "depth_z_mm": -4.,
                "stepdown_mm": 4.,
                "clearance_z_mm": 3.,
                "feed_mm_min": 300.,
                "plunge_mm_min": 100.,
                "tolerance_mm": 1e-4,
                "spindle_rpm": 5000.,
                "work_offset": 1,
                "tool_number": 6,
                "length_register": 6,
                "coolant": "off",
            },
            "axis": {"point_mm": [0., 0., 0.], "direction": [0., -1., 0.], "zero": [0., 0., 1.]},
            "radius_mm": 20.,
            "stock_radius_mm": 20.,
            "walls": {"kind": "parallel", "held_at": "surface"},
            "tolerance_mm": 0.002,
        }))
        .unwrap();
        let mut j = supplied("keymill", &[[0., 0., 23.]; 2], Place::Round { path: RoundPath::Joints });
        j.operations = vec![MillTurnOperation::Mill {
            operation: Box::new(operation),
            at: Place::Round {
                path: RoundPath::Joints,
            },
        }];
        j.machine.c.positive_about_z = positive;
        let run = plan(&j, &never).unwrap();
        let cuts: Vec<MillBlock> = blocks(&run.events)
            .into_iter()
            .filter(|b| b.kind == MoveKind::Cut)
            .cloned()
            .collect();
        assert_eq!(cuts.len(), 1, "a straight line wraps as one block");
        for k in 0..=100 {
            let t = f64::from(k) / 100.;
            let (tip, c) = at(&cuts[0], t);
            assert_eq!(tip[1], 0.);
            let p = on_part(tip, c, positive);
            let angle = PI * t;
            let want = [16. * angle.cos(), 16. * angle.sin(), -10. - 6. * t];
            for i in 0..3 {
                assert!((p[i] - want[i]).abs() < 1e-6, "{p:?} is not {want:?}");
            }
        }
        // At a quarter the channel crosses the part's +Y (or the far side at
        // three quarters of a turn): z -13, radius 16. The ray along Y there
        // ends at it to its half diagonal, 0.71, not at the bar's 20.
        let r = ray(run.stock.as_ref().unwrap(), 1, [-12.5, 0.5]);
        let end = r.possible.as_slice().last().unwrap()[1];
        assert!((15.2..=16.8).contains(&end), "{end}");
        replay(&j, run.events, &never).unwrap();
    }
}

/// The bar is 20 in radius behind z -40 and turned to 15 where the drawing is:
/// 0.2 deep is 0.2 for the cutter there, not 5.2 from the bar's own radius. A
/// cell of 0.5 on the diameter stands out of it by 0.71 at most, so 2 mm of
/// cutting length are enough.
#[test]
fn a_mark_on_a_turned_diameter_is_as_deep_as_it_is_drawn() {
    let operation: Operation = serde_json::from_value(serde_json::json!({
        "kind": "wrap",
        "id": "mark",
        "tool": "engraver",
        "work": {
            "kind": "trace",
            "id": "mark",
            "tool": "engraver",
            "paths": [{
                "start_mm": [28., 0.],
                "segments": [{"kind": "line", "end_mm": [32., 15. * PI]}],
            }],
            "top_z_mm": 0.,
            "depth_z_mm": -0.2,
            "stepdown_mm": 0.5,
            "clearance_z_mm": 7.,
            "feed_mm_min": 300.,
            "plunge_mm_min": 100.,
            "tolerance_mm": 1e-4,
            "spindle_rpm": 5000.,
            "work_offset": 1,
            "tool_number": 8,
            "length_register": 8,
            "coolant": "off",
        },
        "axis": {"point_mm": [0., 0., 0.], "direction": [0., -1., 0.], "zero": [0., 0., 1.]},
        "radius_mm": 15.,
        "stock_radius_mm": 20.,
        "walls": {"kind": "parallel", "held_at": "surface"},
        "tolerance_mm": 0.002,
    }))
    .unwrap();
    let [facing, rough] = face_and_rough();
    let mark = MillTurnOperation::Mill {
        operation: Box::new(operation),
        at: Place::Round {
            path: RoundPath::Joints,
        },
    };
    let mut j = job(vec![facing, rough, finish(), mark]);
    j.live_tools
        .push(live(end_mill("engraver", 1., 2., 20.), 8, Station::Radial));
    let run = plan(&j, &never).unwrap();
    let cuts: Vec<&MillBlock> = blocks(&run.events)
        .into_iter()
        .filter(|b| b.kind == MoveKind::Cut)
        .collect();
    assert_eq!(cuts.len(), 1);
    for x in [cuts[0].curve.start()[0], cuts[0].curve.end()[0]] {
        assert!((x - 14.8).abs() < 1e-9, "{x}");
    }
}

/// Modes out of place are caught when a program is run as events.
#[test]
fn a_program_with_a_wrong_mode_is_refused() {
    let [facing, rough] = face_and_rough();
    let j = job(vec![facing, rough, finish(), cross_hole(0.), flat(PI)]);
    let events = plan(&j, &never).unwrap().events;
    let without = |what: &dyn Fn(&MillTurnEvent) -> bool| {
        let k = events.iter().position(what).unwrap();
        let mut events = events.clone();
        events.remove(k);
        replay(&j, events, &never).err().unwrap()
    };
    let e = without(&|e| matches!(e, MillTurnEvent::SpindleMode { .. }));
    assert!(e.contains("C axis"), "{e}");
    let e = without(&|e| matches!(e, MillTurnEvent::LiveSpindle { .. }));
    assert!(e.contains("live spindle stopped"), "{e}");
    // The clamp left on: C would turn against it.
    let e = without(&|e| matches!(e, MillTurnEvent::Clamp { on: false }));
    assert!(e.contains("clamped"), "{e}");
    // C the other way round: the hole would be on the wrong side.
    let mut wrong = events.clone();
    for e in &mut wrong {
        if let MillTurnEvent::Block { block } = e
            && block.operation == "flat"
        {
            block.c_rad = block.c_rad.map(|c| c + 0.5);
        }
    }
    let e = replay(&j, wrong, &never).err().unwrap();
    assert!(e.contains("not one place") || e.contains("starts at C"), "{e}");
}

/// The chuck and a tailstock are solids of revolution no tool enters.
#[test]
fn the_tool_stays_off_the_chuck_and_the_tailstock() {
    let points = [[0., 0., 3.], [0., 0., -1.], [8., 0., -1.], [8., 0., 3.]];
    let place = Place::Face {
        angles_rad: vec![0.],
        path: FacePath::Joints,
    };
    let mut j = supplied("face", &points, place);
    plan(&j, &never).unwrap();
    // A centre in the end of the bar: its 60 degree point and its quill.
    j.machine.bodies = vec![RevolvedBody {
        name: "the tailstock".into(),
        sections: vec![
            BodySection {
                z_mm: [-1., 9.],
                radius_mm: [0., 5.773_502_691_896_258],
            },
            BodySection {
                z_mm: [9., 50.],
                radius_mm: [12., 12.],
            },
        ],
    }];
    let e = plan(&j, &never).err().unwrap();
    assert!(e.contains("the tailstock"), "{e}");
    // Round the outside a radial tool passes it.
    let round = |z: f64| {
        supplied(
            "cross",
            &[[0., z, 23.], [0., z, 19.], [0., z + 2., 19.], [0., z + 2., 23.]],
            Place::Radial {
                angles_rad: vec![0.],
                z_mm: None,
            },
        )
    };
    let mut clear = round(-10.);
    clear.machine.bodies = j.machine.bodies.clone();
    plan(&clear, &never).unwrap();
    // The chuck's face is at -35 and the tool's holder 6 in radius: at -30
    // it reaches behind it, unless the chuck is declared narrower.
    let mut near = round(-30.);
    let e = plan(&near, &never).err().unwrap();
    assert!(e.contains("the chuck"), "{e}");
    near.machine.chuck_radius_mm = Some(18.);
    plan(&near, &never).unwrap();
}

/// Without a Y axis a cut off the centre line cannot be made with C held; the
/// refusal says so and what serves instead. With Y it is made where asked.
#[test]
fn a_cut_beside_the_centre_line_needs_y() {
    let points = [[-3., -8., 23.], [-3., -8., 19.], [3., -8., 19.], [3., -8., 23.]];
    let place = Place::Radial {
        angles_rad: vec![FRAC_PI_4],
        z_mm: None,
    };
    let mut j = supplied("cross", &points, place);
    let e = plan(&j, &never).err().unwrap();
    assert!(e.contains("no Y axis"), "{e}");
    j.machine.y_travel_mm = Some([-40., 40.]);
    let run = plan(&j, &never).unwrap();
    let b = blocks(&run.events)
        .into_iter()
        .find(|b| b.kind == MoveKind::Cut)
        .unwrap();
    // The plan's x runs round the part toward greater angles: machine Y.
    assert_eq!((b.curve.start(), b.curve.end()), ([19., -3., -8.], [19., 3., -8.]));
    let p = on_part(b.curve.end(), b.c_rad[1], true);
    let (s, c) = FRAC_PI_4.sin_cos();
    let want = [19. * c - 3. * s, 19. * s + 3. * c, -8.];
    for i in 0..3 {
        assert!((p[i] - want[i]).abs() < 1e-9, "{p:?} is not {want:?}");
    }
}

// The declared machine.

fn block(lo: Vec3, hi: Vec3) -> Solid {
    Solid::Box {
        min_mm: lo,
        max_mm: hi,
    }
}
fn body(id: &str, component: &str, mount: Mount, solid: Solid) -> Body {
    Body {
        id: id.into(),
        component: component.into(),
        mount,
        solids: vec![solid],
        indexed_solids: Default::default(),
    }
}
/// Every tool of `job()` on a turret whose axis is parallel to the spindle's:
/// where each tool's tip is from the middle of the turret (against X for a
/// tool that points at the spindle, and against Z for one that points at the
/// chuck), and the angle the turret stands at with it.
const STATIONS: [(&str, Vec3, f64); 4] = [
    ("cross", [100., 0., 0.], 0.),
    ("cnmg", [100., 0., 0.], FRAC_PI_2),
    ("keymill", [100., 0., 0.], PI),
    ("face", [100., 0., 50.], -FRAC_PI_2),
];
/// Declares a synthetic lathe round `j`: a chuck 90 square that turns with C,
/// a turret 80 square and 30 thick, and `extra`. `first` is in the working
/// position at the start.
fn on_a_lathe(
    mut j: MillTurnJob,
    first: &str,
    stations: &[(&str, Vec3, f64)],
    extra: Vec<Body>,
) -> MillTurnJob {
    let offset = |id: &str| {
        j.turning
            .tools
            .iter()
            .map(|t| (&t.tool.id, t.offset))
            .chain(j.live_tools.iter().map(|t| (&t.tool.id, t.offset)))
            .find(|(tool, _)| *tool == id)
            .unwrap()
            .1
    };
    let mut bodies = vec![
        body(
            "chuck",
            "chuck",
            Mount::Rotary { joint: 0 },
            block([-45., -45., -120.], [45., 45., j.turning.chuck_z_mm]),
        ),
        body(
            "turret",
            "turret",
            Mount::Head,
            block([-40., -40., -15.], [40., 40., 15.]),
        ),
    ];
    bodies.extend(extra);
    let absent = [
        "other_tools",
        "tailstock",
        "quill",
        "steady_rest",
        "bed",
        "enclosure",
    ];
    let [r, z] = j.turning.initial_position_mm;
    let gauge = stations.iter().find(|s| s.0 == first).unwrap().1;
    let model = Model {
        version: 1,
        units: "mm".into(),
        id: "synthetic-mill-turn".into(),
        revision: "1".into(),
        process: Process::Turning,
        axes: std::array::from_fn(|k| MachineAxis {
            drive: if k == 1 { Drive::Fixed } else { Drive::Head },
            min_mm: if k == 1 { 0. } else { -500. },
            max_mm: if k == 1 { 0. } else { 500. },
        }),
        work_offset: 1,
        work_to_machine: WorkFrame::identity(),
        work_error_min_mm: [0.; 3],
        work_error_max_mm: [0.; 3],
        initial_axes_mm: [r + gauge[0], 0., z + gauge[2]],
        initial_tool: Some(first.into()),
        rapid_mode: RapidMode::Linear,
        controller_reference: "synthetic controller, exact stop".into(),
        tools: stations
            .iter()
            .map(|(id, gauge, _)| ToolCalibration {
                tool: (*id).into(),
                length_register: offset(id),
                body_solids: vec![],
                gauge_offset_min_mm: *gauge,
                gauge_offset_max_mm: *gauge,
            })
            .collect(),
        absent_components: absent
            .into_iter()
            .filter(|c| !bodies.iter().any(|b| b.component == *c))
            .map(|c| (c.to_string(), "synthetic lathe without one".to_string()))
            .collect(),
        bodies,
        allowed_contacts: Vec::<AllowedContact>::new(),
        tool_change_routes: Default::default(),
        program_end_route_mm: vec![],
        options: Options {
            tolerance_mm: 1e-5,
            spatial_resolution_mm: 0.05,
            max_axis_tests: 20_000_000,
            max_findings: 16,
            stock_contact: Default::default(),
        },
        kinematics: Some(j.machine.kinematics(Station::Radial)),
        initial_rotary_rad: None,
    };
    j.crash_model = Some(CrashModel {
        model: Box::new(model),
        turret: Some(Turret {
            axis: [0., 0., 1.],
            point_mm: [0.; 3],
            stations_rad: stations
                .iter()
                .map(|(id, _, angle)| ((*id).to_string(), *angle))
                .collect(),
        }),
    });
    j
}
/// A cut with the cross tool from outside down to radius `x` at `z`, 2 long.
fn down_to(x: f64, z: f64, angle: f64) -> MillTurnJob {
    let points = [[0., z, 23.], [0., z, x], [0., z + 2., x], [0., z + 2., 23.]];
    supplied(
        "cross",
        &points,
        Place::Radial {
            angles_rad: vec![angle],
            z_mm: None,
        },
    )
}

/// The turret case. A stub tool stands 12 degrees round from the one that
/// cuts, pointing at the chuck. With the cutting tool's tip at radius X, the
/// middle of the turret is at X + 100, and the stub's own axis passes the
/// spindle's at (X + 100 - 100 cos 12, 100 sin 12) = (X + 2.185, 20.791). Its
/// holder is 6 in radius and the bar 20, so they meet where
/// (X + 2.185)^2 + 20.791^2 < 26^2: below X 13.43.
#[test]
fn another_tool_of_the_turret_that_would_hit_the_part_is_refused_by_name() {
    let with_stub = |x: f64, side: f64| {
        let mut j = down_to(x, -10., 0.);
        j.cell_size_mm = 0.5;
        j.live_tools
            .push(live(end_mill("stub", 6., 4., 5.), 8, Station::Axial));
        let mut stations = STATIONS.to_vec();
        // From z 15 before the turret's middle back to 20 behind it.
        stations.push(("stub", [100., 0., 15.], side * 12f64.to_radians()));
        on_a_lathe(j, "cnmg", &stations, vec![])
    };
    for side in [1., -1.] {
        plan(&with_stub(16., side), &never).unwrap();
        let e = plan(&with_stub(12., side), &never).err().unwrap();
        assert!(e.contains("tool stub") && e.contains("the part"), "{e}");
    }
    // The same job with the stub taken out of the turret runs, and its
    // program read back does too.
    let j = on_a_lathe(down_to(12., -10., 0.), "cnmg", &STATIONS, vec![]);
    let run = plan(&j, &never).unwrap();
    replay(&j, run.events.clone(), &never).unwrap();
    // A program that was planned without the stub is refused on the lathe
    // that has it: what is checked is the program and not its planner.
    let e = replay(&with_stub(12., 1.), run.events, &never).err().unwrap();
    assert!(e.contains("tool stub"), "{e}");
    // Every tool on the turret has to be accounted for.
    let mut unknown = with_stub(16., 1.);
    unknown
        .crash_model
        .as_mut()
        .unwrap()
        .turret
        .as_mut()
        .unwrap()
        .stations_rad
        .remove("stub");
    let e = plan(&unknown, &never).err().unwrap();
    assert!(e.contains("no station for tool \"stub\""), "{e}");
}

/// A clamp on the chuck at the part's +Y turns with C: a tool that works at
/// angle 0 or -90 passes it, and one at +90 runs into it, whichever way a
/// positive C turns the work.
#[test]
fn what_turns_with_the_chuck_is_where_c_puts_it() {
    for positive in [true, false] {
        for (angle, hits) in [(0., false), (-FRAC_PI_2, false), (FRAC_PI_2, true)] {
            let mut j = down_to(19., -24., angle);
            j.turning.initial_position_mm = [40., 30.];
            j.machine.c.positive_about_z = positive;
            let clamp = body(
                "clamp",
                "fixture",
                Mount::Rotary { joint: 0 },
                block([-5., 21., -34.], [5., 36., -21.]),
            );
            let j = on_a_lathe(j, "cnmg", &STATIONS, vec![clamp]);
            match plan(&j, &never) {
                Ok(_) => assert!(!hits, "at {angle} the clamp is under the tool"),
                Err(e) => {
                    assert!(hits, "{e}");
                    assert!(e.contains("clamp") && e.contains("tool cross"), "{e}");
                }
            }
        }
    }
    // A machine model whose C turns the other way is another lathe.
    let mut j = on_a_lathe(down_to(19., -10., 0.), "cnmg", &STATIONS, vec![]);
    j.machine.c.positive_about_z = false;
    let e = plan(&j, &never).err().unwrap();
    assert!(e.contains("C axis is not the job's"), "{e}");
}

/// The start position is close in, where the turret cannot index: the long
/// face tool, 50 before the turret's middle, would swing through the chuck.
/// With a safe position declared the tool goes out there first, every change
/// is made there, and it comes back at the end.
#[test]
fn tools_are_changed_at_the_declared_safe_position() {
    let two_tools = |change: Option<[f64; 2]>, independent: bool| {
        let mut j = down_to(19., -10., 0.);
        let mut second = down_to(19.5, -20., PI).operations.remove(0);
        if let MillTurnOperation::Mill { operation, .. } = &mut second
            && let Operation::SuppliedToolpath(op) = &mut **operation
        {
            (op.id, op.tool) = ("second".into(), "keymill".into());
        }
        j.operations.push(second);
        j.turning.initial_position_mm = [30., 5.];
        j.tool_change_position_mm = change;
        j.machine.independent_rapids = independent;
        let mut j = on_a_lathe(j, "cross", &STATIONS, vec![]);
        if independent {
            j.crash_model.as_mut().unwrap().model.rapid_mode = RapidMode::AxisIndependent;
        }
        j
    };
    let e = plan(&two_tools(None, false), &never).err().unwrap();
    assert!(
        e.contains("tool face") && e.contains("chuck") && e.contains("tool_change_position_mm"),
        "{e}"
    );
    for independent in [false, true] {
        let j = two_tools(Some([40., 30.]), independent);
        let run = plan(&j, &never).unwrap();
        let ways: Vec<(Vec3, Vec3)> = run
            .events
            .iter()
            .filter_map(|e| match e {
                MillTurnEvent::Travel { motion } => {
                    assert_eq!((motion.kind, motion.feed_mm_min), (MoveKind::Rapid, None));
                    Some((motion.curve.start(), motion.curve.end()))
                }
                _ => None,
            })
            .collect();
        let (near, far) = ([30., 0., 5.], [40., 0., 30.]);
        // Each axis on its own: out along X first, and in along X last.
        let want = if independent {
            let corner = [40., 0., 5.];
            vec![(near, corner), (corner, far), (far, corner), (corner, near)]
        } else {
            vec![(near, far), (far, near)]
        };
        assert_eq!(ways, want);
        let changes: Vec<(&str, Vec3)> = run
            .events
            .iter()
            .filter_map(|e| match e {
                MillTurnEvent::Program {
                    event:
                        Event::ToolChange {
                            tool,
                            position_after_mm,
                            ..
                        },
                } => Some((tool.as_str(), *position_after_mm)),
                _ => None,
            })
            .collect();
        assert_eq!(changes, [("cross", near), ("keymill", far)]);
        replay(&j, run.events.clone(), &never).unwrap();
        // The way out left out: the change would be made close in again.
        let mut short = run.events;
        short.retain(|e| !matches!(e, MillTurnEvent::Travel { .. }));
        assert!(replay(&j, short, &never).is_err());
    }
}

// The run as a stream.

/// The stream's frames of a job, and its producer.
fn streamed(j: &MillTurnJob) -> (StreamManifest, Vec<Vec<u8>>, StreamProducer) {
    let manifest = j
        .manifest(RunIdentity {
            id: "mill-turn".into(),
            revision: "1".into(),
        })
        .unwrap();
    let mut producer = StreamProducer::new(manifest.clone()).unwrap();
    let mut frames = vec![];
    camlib::regeneration::run_mill_turn(&mut producer, &never, |frame| {
        frames.push(frame.to_vec());
        Ok(())
    })
    .unwrap();
    (manifest, frames, producer)
}
fn frame_kind(frame: &[u8]) -> u16 {
    u16::from_le_bytes([frame[10], frame[11]])
}

/// Turned, milled, then turned again, streamed: every frame is taken by an
/// ordinary receiver, which holds each move to the one before it; the stock
/// it ends with is the plan's; and between two moves a turning cut is shown
/// gone only as far as the insert has come.
#[test]
fn a_run_that_turns_mills_and_turns_again_is_streamed() {
    let [facing, rough] = face_and_rough();
    let mut j = job(vec![facing, rough, cross_hole(FRAC_PI_2), flat(PI), finish()]);
    j.tool_change_position_mm = Some([45., 25.]);
    let planned = plan(&j, &never).unwrap();
    replay(&j, planned.events.clone(), &never).unwrap();
    let (manifest, frames, producer) = streamed(&j);
    let mut receiver = StreamReceiver::new(manifest.clone()).unwrap();
    let raw = receiver.run_stock().dexel().unwrap().volume();
    // The bar, 20 in radius and 62 long, before the first move.
    let bar = PI * 400. * 62.;
    assert!(raw.remaining_lower_mm3 <= bar && bar <= raw.remaining_upper_mm3);
    let mut order = vec![];
    let mut halfway = 0;
    let mut first = None;
    for frame in &frames {
        match frame_kind(frame) {
            7 => {
                let c = decode_operation_control(&manifest, frame, DEFAULT_FRAME_LIMIT).unwrap();
                if c["stage"] == "begin" {
                    order.push(c["operation"].as_str().unwrap().to_string());
                }
                if c["stage"] == "end" {
                    assert!(c["report"]["geometric_residual_status"].is_string());
                }
            }
            11 => {
                let chunk =
                    decode_dexel_chunk_frame(&manifest, frame, DEFAULT_FRAME_LIMIT).unwrap();
                let (a, b) = (chunk.motion.curve.start(), chunk.motion.curve.end());
                assert_eq!(Some(&chunk.motion.operation), order.last());
                first.get_or_insert(a);
                let drilled = chunk.motion.kind == MoveKind::Plunge;
                if chunk.motion.operation == "cross-hole" && drilled {
                    // The hole at +90 degrees, its tip 12 past the axis.
                    let want = [0., -12., -10.];
                    assert!((0..3).all(|i| (b[i] - want[i]).abs() < 1e-9), "{b:?}");
                    let axis = receiver_axis(&j, &chunk.motion);
                    assert!((0..3).all(|i| (axis[i] - [0., 1., 0.][i]).abs() < 1e-9));
                }
                // A long pass toward the chuck, half made.
                let long = chunk.motion.operation == "rough" && a[0] == b[0] && a[2] - b[2] > 10.;
                if long && !chunk.changes.is_empty() {
                    let before = receiver.run_stock().dexel().unwrap().clone();
                    let half = receiver.preview_chunk(&chunk, 0.5, &never).unwrap();
                    receiver.accept(frame, DEFAULT_FRAME_LIMIT).unwrap();
                    let after = receiver.run_stock().dexel().unwrap();
                    let at = |share: f64| a[2] + share * (b[2] - a[2]);
                    let outside = |s: &DexelStock, z: f64| {
                        ray(s, 0, [0.25, z]).possible.as_slice().last().unwrap()[1]
                    };
                    let (gone, left) = (at(0.25), at(0.8));
                    assert!((outside(&half, gone) - outside(after, gone)).abs() < 0.03);
                    assert!(outside(&half, gone) < outside(&before, gone) - 0.05);
                    assert_eq!(outside(&half, left), outside(&before, left));
                    assert!(outside(after, left) < outside(&half, left) - 0.05);
                    halfway += 1;
                    continue;
                }
                receiver.accept(frame, DEFAULT_FRAME_LIMIT).unwrap();
            }
            4 => receiver.accept_end(frame, DEFAULT_FRAME_LIMIT).unwrap(),
            kind => panic!("a frame of kind {kind}"),
        }
    }
    assert!(halfway > 0 && receiver.is_finished());
    assert_eq!(order, ["facing", "rough", "cross-hole", "flat", "finish"]);
    assert_eq!(first, Some([40., 0., 20.]));
    assert_eq!(receiver.position(), [40., 0., 20.]);
    // Taken move by move or a run of turning at a time, it is one stock.
    let stock = receiver.run_stock().dexel().unwrap();
    let (a, b) = (stock.volume(), planned.stock.as_ref().unwrap().volume());
    for (a, b) in [
        (a.remaining_lower_mm3, b.remaining_lower_mm3),
        (a.remaining_upper_mm3, b.remaining_upper_mm3),
    ] {
        assert!((a - b).abs() < 1e-3 * b, "{a} is not {b}");
    }
    assert!(ray(stock, 1, [-10.25, 0.25]).possible.is_empty());
    let r = ray(stock, 0, [0.25, -4.25]).possible.as_slice();
    assert!((r[0][0] + 9.).abs() < 0.36 && (r[0][1] - 10.).abs() < 0.05, "{r:?}");
    // A checkpoint holds it, for a seek or a saved run.
    let saved = producer.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
    let opened = StreamReceiver::from_checkpoint(manifest, &saved, DEFAULT_FRAME_LIMIT).unwrap();
    same_rays(opened.run_stock().dexel().unwrap(), stock);
}
/// Where a shown move's tool points at its end, by the lathe turning the work.
fn receiver_axis(j: &MillTurnJob, motion: &Motion) -> Vec3 {
    let AxisLaw::Joints { to_rad, .. } = motion.axis else {
        panic!("a radial tool's move states C: {motion:?}");
    };
    on_part([1., 0., 0.], to_rad[0], j.machine.c.positive_about_z)
}

/// Cancelled in the middle, a stream stops at once: what was committed stays,
/// and nothing says it is whole.
#[test]
fn a_streamed_run_is_cancelled_at_once() {
    let [facing, rough] = face_and_rough();
    let j = job(vec![facing, rough, cross_hole(0.)]);
    let manifest = j
        .manifest(RunIdentity {
            id: "mill-turn".into(),
            revision: "1".into(),
        })
        .unwrap();
    let mut producer = StreamProducer::new(manifest).unwrap();
    let cancel = std::sync::atomic::AtomicBool::new(false);
    let mut moves = 0;
    let e = camlib::regeneration::run_mill_turn(&mut producer, &cancel, |frame| {
        moves += u64::from(frame_kind(frame) == 11);
        assert_ne!(frame_kind(frame), 4, "the run is not whole");
        if moves == 5 {
            cancel.store(true, std::sync::atomic::Ordering::Relaxed);
        }
        Ok(())
    })
    .unwrap_err();
    assert!(e.contains("cancelled"), "{e}");
    assert_eq!((moves, producer.completed()), (5, 5));
}

/// A round bar is as high at every angle, and a plan on it is told so: at 45
/// degrees the corners of the cells that hold its surface stand out of its
/// radius of 20, which no box and no clearance of the caller's has to make
/// room for.
#[test]
fn a_bar_is_as_high_at_every_angle_of_c() {
    let whole = TurnStock::new(bar(-40., 0., 20., 0.5))
        .unwrap()
        .to_dexel(0.25, 2_000_000, 20_000_000, &never)
        .unwrap()
        .volume()
        .remaining_upper_mm3;
    for degrees in [0f64, 10., 45., 77., 90., 200.] {
        // The clearance is 0.05 above the bar.
        let mut j = down_to(19., -10., degrees.to_radians());
        j.cell_size_mm = 0.25;
        if let MillTurnOperation::Mill { operation, .. } = &mut j.operations[0]
            && let Operation::SuppliedToolpath(op) = &mut **operation
        {
            op.clearance_z_mm = 20.05;
            let points = [
                [0., -10., 20.05],
                [0., -10., 19.],
                [0., -8., 19.],
                [0., -8., 20.05],
            ];
            for (m, w) in op.motions.iter_mut().zip(points.windows(2)) {
                m.curve = line(w[0], w[1]);
            }
        }
        let run = plan(&j, &never).unwrap_or_else(|e| panic!("at {degrees}: {e}"));
        // The slot, 6 wide and 2 long between its round ends, is 1 deep on
        // the centre line and y^2 / 40 less beside it. Its middle takes
        // 2 (6 - 2 x 3^3 / 120) = 11.1, its ends together a disc's
        // 9 pi - (81 pi / 4) / 40 = 26.7: 37.8, to the width of the cells
        // along its floor (40 square) and its walls.
        let taken = whole - run.stock.unwrap().volume().remaining_upper_mm3;
        assert!((18. ..58.).contains(&taken), "{taken} at {degrees}");
    }
}

// Fine boring.

/// A boring bar as the engine models it: the bore's diameter over 1 mm on a
/// bar thinner than it.
fn boring_bar(id: &str, diameter: f64, bar: f64) -> ToolAssembly {
    let mut tool = end_mill(id, diameter, 1., 45.);
    tool.cutter.flutes = 1;
    tool.cutter.center_cutting = false;
    tool.cutter.shank_diameter_mm = diameter;
    tool.cutter.neck = Some(Neck {
        diameter_mm: bar,
        length_mm: 40.,
    });
    tool
}
/// `sizes`: the pilot's diameter, the depth, the clearance and the shift.
fn fine_bore(
    tool: &str,
    centers: &[[f64; 2]],
    sizes: [f64; 4],
    edge: f64,
    at: Place,
) -> MillTurnOperation {
    let [pilot, depth, clearance, shift] = sizes;
    let operation = serde_json::from_value(serde_json::json!({
        "kind": "reaming",
        "id": "bore",
        "tool": tool,
        "centers_mm": centers,
        "pilot_diameter_mm": pilot,
        "depth_z_mm": depth,
        "clearance_z_mm": clearance,
        "feed_mm_min": 60.,
        "retract_feed_mm_min": 60.,
        "spindle_rpm": 1000.,
        "tolerance_mm": 1e-4,
        "work_offset": 1,
        "tool_number": 8,
        "length_register": 8,
        "coolant": "flood",
        "fine_bore": {"shift_mm": shift, "edge_angle_deg": edge},
    }))
    .unwrap();
    MillTurnOperation::Mill {
        operation: Box::new(operation),
        at,
    }
}

/// The 6 mm cross hole bored to 7: the bar's edge points along the spindle
/// (+90 in the operation's plane is +Z), so it shifts 0.5 the other way, to
/// z -10.5, comes out there and goes back over the hole.
#[test]
fn a_cross_hole_is_fine_bored_with_a_live_tool() {
    let radial = Place::Radial {
        angles_rad: vec![0.],
        z_mm: None,
    };
    let with_edge = |edge: f64| {
        let [facing, rough] = face_and_rough();
        let sizes = [6., -11., 25., 0.5];
        let bore = fine_bore("bar", &[[0., -10.]], sizes, edge, radial.clone());
        let mut j = job(vec![facing, rough, finish(), cross_hole(0.), bore]);
        j.live_tools
            .push(live(boring_bar("bar", 7., 5.), 8, Station::Radial));
        j
    };
    let j = with_edge(90.);
    let run = plan(&j, &never).unwrap();
    let shifts: Vec<&MillBlock> = blocks(&run.events)
        .into_iter()
        .filter(|b| b.kind == MoveKind::Shift)
        .collect();
    assert_eq!(shifts.len(), 3);
    let places = [
        [-11., 0., -10.],
        [-11., 0., -10.5],
        [25., 0., -10.5],
        [25., 0., -10.],
    ];
    for (k, b) in shifts.iter().enumerate() {
        for (p, want) in [(b.curve.start(), places[k]), (b.curve.end(), places[k + 1])] {
            assert!((0..3).all(|i| (p[i] - want[i]).abs() < 1e-9), "{p:?} for {want:?}");
        }
    }
    // Along the spindle beside its centre line the bore is open from 3.5 to
    // 3.5 of its axis.
    let r = ray(run.stock.as_ref().unwrap(), 2, [5.25, 0.25]);
    let r = r.possible.as_slice();
    let (below, above) = (r[0][1], r[1][0]);
    assert!((below + 13.5).abs() < 0.36 && (above + 6.5).abs() < 0.36, "{r:?}");
    replay(&j, run.events.clone(), &never).unwrap();
    // The bar pulled out without its spindle stopped at the angle.
    let mut turning = run.events;
    turning.retain(|e| {
        !matches!(
            e,
            MillTurnEvent::Program {
                event: Event::SpindleOrient { .. }
            }
        )
    });
    let e = replay(&j, turning, &never).err().unwrap();
    assert!(e.contains("stopped at its angle"), "{e}");
    // Set with its edge round the part, the bar would have to leave the
    // centre line.
    let e = plan(&with_edge(0.), &never).err().unwrap();
    assert!(e.contains("no Y axis"), "{e}");
}

/// Two bores on the face without a Y axis: C brings each under the tool at X
/// 6, whose edge points along X there, so both shift to X 5.7.
#[test]
fn holes_of_the_face_are_fine_bored_by_c_and_x() {
    let face = || Place::Face {
        angles_rad: vec![0.],
        path: FacePath::Joints,
    };
    let centers = [[6., 0.], [0., 6.]];
    let mut pilots = cross_hole(0.);
    if let MillTurnOperation::Mill { operation, at } = &mut pilots
        && let Operation::Drilling(op) = &mut **operation
    {
        op.id = "pilots".into();
        op.tool = "face".into();
        op.centers_mm = centers.to_vec();
        (op.depth_z_mm, op.clearance_z_mm) = (-6., 5.);
        *at = face();
    }
    let bore = fine_bore("bar", &centers, [4., -5., 5., 0.3], 0., face());
    let [facing, rough] = face_and_rough();
    let mut j = job(vec![facing, rough, finish(), pilots, bore]);
    j.live_tools
        .push(live(boring_bar("bar", 5., 3.), 8, Station::Axial));
    let run = plan(&j, &never).unwrap();
    let shifts: Vec<&MillBlock> = blocks(&run.events)
        .into_iter()
        .filter(|b| b.kind == MoveKind::Shift)
        .collect();
    assert_eq!(shifts.len(), 6);
    for (hole, moves) in shifts.chunks(3).enumerate() {
        // A positive C turns the work about +Z, so the hole at 90 degrees
        // comes to X at C -90.
        let c = -FRAC_PI_2 * hole as f64;
        for b in moves {
            for v in b.c_rad {
                let turns = (v - c) / TAU;
                assert!((turns - turns.round()).abs() < 1e-9, "C {v} for hole {hole}");
            }
        }
        let shifted = moves[0].curve.end();
        assert!((shifted[0] - 5.7).abs() < 1e-9 && shifted[1] == 0., "{shifted:?}");
        let on = on_part(moves[0].curve.start(), moves[0].c_rad[0], true);
        for i in 0..2 {
            assert!((on[i] - centers[hole][i]).abs() < 1e-9, "{on:?}");
        }
    }
    replay(&j, run.events, &never).unwrap();
}
