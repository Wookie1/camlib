use super::*;
use crate::{stock_mesh::height_field_mesh, stream::StreamProducer};
use serde_json::{Value, json};
use std::sync::atomic::AtomicBool;

static NEVER: AtomicBool = AtomicBool::new(false);

fn spec(min: Vec3, max: Vec3, cell: f64) -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: min,
        max_mm: max,
        cell_size_mm: cell,
        max_cells: 1 << 20,
    }
}

/// A closed box's twelve facets, counter-clockwise seen from outside.
fn cuboid(a: Vec3, b: Vec3) -> Vec<[Vec3; 3]> {
    let p = |i: usize| {
        [
            if i & 1 == 0 { a[0] } else { b[0] },
            if i & 2 == 0 { a[1] } else { b[1] },
            if i & 4 == 0 { a[2] } else { b[2] },
        ]
    };
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    quads
        .iter()
        .flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]])
        .collect()
}

/// A 10 x 10 x 10 block on a 1 mm grid with a 4 x 4 pocket 4 deep cut
/// from its top, then turned over about X (y -> 10 - y, z -> 10 - z): the
/// pocket is now a cavity open at the bottom, X3..7 Y3..7 Z0..4, as the
/// stock a first setup leaves is carried into a flipped second one.
fn flipped_block() -> (StockSpec, StockMesh) {
    let grid = spec([0.; 3], [10.; 3], 1.);
    let cells: Vec<HeightBounds> = (0..100)
        .map(|c| {
            let (i, j) = (c % 10, c / 10);
            let z = if (3..7).contains(&i) && (3..7).contains(&j) {
                6.
            } else {
                10.
            };
            HeightBounds {
                lower_mm: z,
                upper_mm: z,
            }
        })
        .collect();
    let mesh = height_field_mesh(&grid, &cells, &NEVER).unwrap();
    let turned: Vec<[Vec3; 3]> = mesh
        .indices()
        .iter()
        .map(|t| t.map(|i| mesh.vertices()[i as usize]))
        .map(|t| t.map(|v| [v[0], 10. - v[1], 10. - v[2]]))
        .collect();
    (grid, StockMesh::from_triangles(&turned).unwrap())
}

fn triangles(mesh: &StockMesh) -> Vec<[Vec3; 3]> {
    mesh.indices()
        .iter()
        .map(|t| t.map(|i| mesh.vertices()[i as usize]))
        .collect()
}

#[test]
fn a_part_placed_past_the_box_is_found_with_side_and_amount() {
    let stock = spec([0., 0., -3.], [100., 60., 23.], 0.5);
    // ms04: the flipped part's origin 5 mm off in Y.
    let part = cuboid([0., 5., 0.], [100., 65., 20.]);
    let (first, count) = part_outside(&part, &stock, None, 0.006, &NEVER)
        .unwrap()
        .expect("found");
    assert!(first.empty.is_none() && count > 0);
    let text = message("part", &part, &stock, &first, count, 0.006);
    assert!(text.contains("5 mm past its +Y side"), "{text}");
    assert!(text.contains("Y 5..65"), "{text}");
    assert!(text.contains("placed(...)"), "{text}");
    // ms09: wholly beside the stock (zero on the wrong corner).
    let part = cuboid([-60., 0., 0.], [0., 100., 20.]);
    let stock = spec([0., 0., -3.], [60., 100., 20.], 0.5);
    let (first, count) = part_outside(&part, &stock, None, 0.006, &NEVER)
        .unwrap()
        .unwrap();
    let text = message("part", &part, &stock, &first, count, 0.006);
    assert!(text.contains("60 mm past its -X side"), "{text}");
}

#[test]
fn a_part_within_the_box_or_on_its_faces_passes() {
    let stock = spec([0., 0., -3.], [100., 60., 23.], 0.5);
    for part in [
        cuboid([0., 0., 0.], [100., 60., 20.]),
        cuboid([0., 0., -3.], [100., 60., 23.]),
        // Within the margin (gouge tolerance plus surface error).
        cuboid([-0.005, 0., 0.], [100.005, 60., 20.]),
    ] {
        assert!(
            part_outside(&part, &stock, None, 0.006, &NEVER)
                .unwrap()
                .is_none()
        );
    }
}

#[test]
fn mesh_stock_emptiness_reads_a_cavity_open_below() {
    let (grid, mesh) = flipped_block();
    let empty = mesh_emptiness(&mesh, &grid, &NEVER).unwrap();
    // Under the cavity (cell X4..5 Y4..5): empty below Z4 and above Z10.
    assert_eq!(
        empty[4 * 10 + 4],
        vec![[f64::NEG_INFINITY, 4.], [10., f64::INFINITY]]
    );
    // Beside it: solid from Z0 to Z10.
    assert_eq!(
        empty[0],
        vec![[f64::NEG_INFINITY, 0.], [10., f64::INFINITY]]
    );
}

#[test]
fn a_part_solid_where_the_carried_stock_has_a_cavity_is_found() {
    let (grid, mesh) = flipped_block();
    let empty = mesh_emptiness(&mesh, &grid, &NEVER).unwrap();
    // The part that stock was made for (its own shape) lies within it.
    assert!(
        part_outside(&triangles(&mesh), &grid, Some(&empty), 0.006, &NEVER)
            .unwrap()
            .is_none()
    );
    // A full block (the stock turned the other way, or a part that is
    // solid where the first setup cut): its bottom face crosses the cavity.
    let part = cuboid([0.; 3], [10.; 3]);
    let (first, count) = part_outside(&part, &grid, Some(&empty), 0.006, &NEVER)
        .unwrap()
        .expect("found");
    assert_eq!(first.empty, Some([f64::NEG_INFINITY, 4.]));
    assert_eq!(count, 16);
    let text = message("part", &part, &grid, &first, count, 0.006);
    assert!(text.contains("below Z 4"), "{text}");
    assert!(text.contains("over X 3..4 Y 3..4"), "{text}");
    // The same shape placed 2 mm off in Y: its cavity no longer over the
    // stock's, its bottom crosses the stock's cavity.
    let shifted: Vec<[Vec3; 3]> = triangles(&mesh)
        .into_iter()
        .map(|t| t.map(|v| [v[0], (v[1] + 2.).min(10.), v[2]]))
        .collect();
    assert!(
        part_outside(&shifted, &grid, Some(&empty), 0.006, &NEVER)
            .unwrap()
            .is_some()
    );
}

#[test]
fn whole_cell_stock_is_empty_above_its_upper_bounds() {
    let grid = spec([0.; 3], [10.; 3], 1.);
    let empty: Vec<Vec<[f64; 2]>> = (0..100)
        .map(|c| vec![[if c == 55 { 5. } else { 10. }, f64::INFINITY]])
        .collect();
    let part = cuboid([0.; 3], [10., 10., 8.]);
    let (first, count) = part_outside(&part, &grid, Some(&empty), 0.006, &NEVER)
        .unwrap()
        .unwrap();
    assert_eq!((first.empty, count), (Some([5., f64::INFINITY]), 1));
    let lower = cuboid([0.; 3], [10., 10., 5.]);
    assert!(
        part_outside(&lower, &grid, Some(&empty), 0.006, &NEVER)
            .unwrap()
            .is_none()
    );
}

#[test]
fn simulation_of_simplicity_counts_a_shared_edge_once() {
    // Two facets sharing the diagonal through the point.
    let a = [[0., 0., 1.], [2., 0., 1.], [2., 2., 1.]];
    let b = [[0., 0., 1.], [2., 2., 1.], [0., 2., 1.]];
    let c = [1., 1.];
    assert_eq!(usize::from(covers(a, c)) + usize::from(covers(b, c)), 1);
    // A vertical facet never.
    assert!(!covers([[0., 1., 0.], [2., 1., 0.], [2., 1., 2.]], c));
}

/// A pocket planned in a 26 x 26 x 10 box, with `checks`.
fn checked(checks: Value) -> StreamManifest {
    let mut manifest: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/adaptive-pocket.json")).unwrap();
    manifest.verification = Some(serde_json::from_value(checks).unwrap());
    manifest
}

/// A material check of a block's surface, whose base plane is at `base`.
fn block_check(id: &str, a: Vec3, b: Vec3, base: f64) -> Value {
    json!({"after_operation": null, "target": {
        "version": 1, "units": "mm", "id": id, "revision": "1", "base_z_mm": base,
        "surface": {"version": 1, "units": "mm", "surface_error_mm": 0., "source": null,
            "triangles": cuboid(a, b)}}})
}

fn limits(id: &str) -> Value {
    json!({"scene": {"version": 1, "units": "mm", "id": id, "revision": "1", "bodies": [],
        "work_to_machine": crate::motion::WorkFrame::identity(),
        "machine": {"min_tip_mm": [-100., -100., -100.], "max_tip_mm": [100., 100., 100.],
            "max_feed_mm_min": 10000.}}})
}

#[test]
fn checks_that_cannot_be_prepared_are_refused_in_the_words_of_the_run() {
    let (a, b) = ([0.; 3], [26., 26., 8.]);
    for (checks, words) in [
        (
            json!({"scene": limits("bad id!")}),
            "verification scene needs",
        ),
        // Refused by the target, by its proof, and with two faults by the one
        // the run comes to first.
        (
            json!({"material": [block_check("part", a, b, 1.)]}),
            "above the base plane",
        ),
        (
            json!({"material": [block_check("part", a, [2e6, 26., 8.], 0.)]}),
            "finite and bounded",
        ),
        (
            json!({"scene": limits("bad id!"),
                "material": [block_check("part", a, [2e6, 26., 8.], 0.)]}),
            "finite and bounded",
        ),
    ] {
        let manifest = checked(checks);
        let refused = check_manifest(&manifest, &NEVER).unwrap_err();
        assert!(refused.contains(words), "{refused}");
        assert_eq!(StreamProducer::new(manifest).err(), Some(refused));
    }
    // What can be prepared passes, and only then is the part looked for.
    let good = json!({"scene": limits("limits"), "material": [block_check("part", a, b, 0.)]});
    check_manifest(&checked(good), &NEVER).unwrap();
    let outside = json!({"material": [block_check("part", a, [27., 26., 8.], 0.)]});
    let refused = check_manifest(&checked(outside), &NEVER).unwrap_err();
    assert!(
        refused.contains("does not lie within the stock"),
        "{refused}"
    );
}

/// Wherever the caller stops it, it ends without an answer and says why.
#[test]
fn the_checks_before_planning_stop_at_every_look_at_the_signal() {
    let manifest = checked(json!({"scene": limits("limits"),
        "material": [block_check("part", [0.; 3], [26., 26., 8.], 0.)]}));
    let looks = std::cell::Cell::new(0);
    check_manifest(&manifest, &|| {
        looks.set(looks.get() + 1);
        false
    })
    .unwrap();
    let all = looks.get();
    // Each facet of the target is one look at the least.
    assert!(all > 12, "{all}");
    for stop in 0..all {
        looks.set(0);
        let refused = check_manifest(&manifest, &|| {
            looks.set(looks.get() + 1);
            looks.get() > stop
        })
        .unwrap_err();
        assert!(refused.contains("cancelled"), "{stop}: {refused}");
    }
}
