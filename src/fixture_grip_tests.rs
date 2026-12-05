use super::*;
use crate::{
    part_in_stock::{Emptiness, stretches},
    stock::HeightBounds,
    stock_mesh::{StockMesh, height_field_mesh},
};
use std::sync::atomic::AtomicBool;

static NEVER: AtomicBool = AtomicBool::new(false);

fn grid() -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0.; 3],
        max_mm: [10.; 3],
        cell_size_mm: 1.,
        max_cells: 1 << 20,
    }
}

/// A 10 mm cube whose first setup cut a step 2 wide along its Y0 side down
/// to Z4, turned over about X (y -> 10 - y, z -> 10 - z): the step is now
/// along Y8..10, and there the stock has material only from Z6 to Z10.
fn stepped_and_turned() -> (StockSpec, StockMesh) {
    let grid = grid();
    let cells: Vec<HeightBounds> = (0..100)
        .map(|c| {
            let z = if c / 10 < 2 { 4. } else { 10. };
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

#[test]
fn material_is_the_box_less_the_empty_stretches() {
    assert_eq!(material([0., 10.], None), vec![[0., 10.]]);
    assert_eq!(
        material(
            [0., 10.],
            Some(&[[f64::NEG_INFINITY, 6.], [10., f64::INFINITY]])
        ),
        vec![[6., 10.]]
    );
    assert_eq!(
        material(
            [0., 10.],
            Some(&[[f64::NEG_INFINITY, 0.], [4., 8.], [10., f64::INFINITY]])
        ),
        vec![[0., 4.], [8., 10.]]
    );
}

#[test]
fn a_jaw_on_a_face_the_first_setup_cut_away_meets_no_stock() {
    let (grid, mesh) = stepped_and_turned();
    let empty = stretches(&grid, &Emptiness::Mesh(&mesh), &NEVER)
        .unwrap()
        .unwrap();
    let tol = 1e-5;
    let grow = |lo: Vec3, hi: Vec3| [lo.map(|v| v - tol), hi.map(|v| v + tol)];
    // The moving jaw on the Y10 face, its top at Z5: below the material
    // the step left there (Z6..10).
    let (touch, near) = reaches(
        &grid,
        Some(&empty),
        grow([-5., 10., -20.], [15., 15., 5.]),
        &NEVER,
    )
    .unwrap();
    assert!(!touch);
    assert_eq!(near, Some([6., 10.]));
    // Its top at Z7: it meets the material from Z6.
    assert!(
        reaches(
            &grid,
            Some(&empty),
            grow([-5., 10., -20.], [15., 15., 7.]),
            &NEVER
        )
        .unwrap()
        .0
    );
    // The fixed jaw on the Y0 face (solid Z0..10 there).
    assert!(
        reaches(
            &grid,
            Some(&empty),
            grow([-5., -5., -20.], [15., 0., 5.]),
            &NEVER
        )
        .unwrap()
        .0
    );
    // A box stock is material all through: the same jaw grips it.
    assert!(
        reaches(&grid, None, grow([-5., 10., -20.], [15., 15., 5.]), &NEVER)
            .unwrap()
            .0
    );
    // A body clear of the stock's box meets nothing at all.
    assert_eq!(
        reaches(&grid, None, grow([-5., 11., -20.], [15., 15., 5.]), &NEVER).unwrap(),
        (false, None)
    );
}
