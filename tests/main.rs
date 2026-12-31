//! Every integration test, as one test binary (#194).
//!
//! The engine is generic over its cancel signal, so each crate that calls it
//! compiles the engine again for its own signal types. As 55 separate test
//! binaries that was about 10,000 CPU-seconds of building (37 of the Windows
//! CI job's 48 minutes); as one binary it happens once, if they all pass the
//! same type: every closure is one of its own, so tests pass `&NEVER`, a
//! function pointer, for a run nobody stops. With a closure at each of 454
//! calls the Windows job compiled for 83 minutes.
//!
//! Each file in this directory is a module here. Add a new file to the list
//! below: `every_test_file_is_a_module` fails if one is missing, so a test
//! file can never be silently left out of the run.
//!
//! Run one file's tests with `cargo test --test integration <file>::`.

macro_rules! modules {
    ($($name:ident),* $(,)?) => {
        $(mod $name;)*
        const MODULES: &[&str] = &[$(stringify!($name)),*];
    };
}

modules! {
    adaptive,
    adaptive_front_complete,
    area_order,
    assembly_reach,
    bevel,
    bound_sources,
    chamfer,
    contour,
    contracts,
    curved_surfaces,
    cutter_profiles,
    deburr,
    deep_levels,
    dexel,
    dexel_pose,
    dexel_stream,
    dynamics,
    engagement,
    facing,
    finishing_material,
    finishing_stock,
    geometry,
    helical_entry,
    holes,
    indexable,
    indexed_job,
    kinematics,
    machine,
    machine_rotary,
    material,
    material_budgets,
    material_resume,
    material_surface,
    mill_turn,
    multiaxis,
    nesting,
    no_entry,
    oblique,
    parallel,
    patterns,
    planar,
    pocket,
    pocket_top,
    pocket_wall_loop,
    pose_lowering,
    post_rounding,
    preparation,
    probe,
    progress,
    protocol,
    ramp_entry,
    ramp_entry_front,
    recessed_finishing,
    regeneration,
    rotary,
    roughing,
    rust_carvera_post,
    rust_fanuc_0imb_post,
    rust_haas_post,
    rust_lnc_x7_post,
    rust_post,
    shadow_closing,
    shared_geometry,
    silhouette,
    slot,
    stock,
    stock_contact,
    stock_mesh,
    stream,
    supplied,
    surface_validation,
    swarf,
    tapping,
    thermal,
    thermal_common_line,
    thermal_control,
    thermal_dogleg,
    thermal_laser,
    thermal_lead_proof,
    thermal_mark,
    thermal_sheet,
    thread_mill,
    trace,
    undercut,
    verification,
    waterline,
    waterline_flat_shadow,
    waterline_reach,
    waterline_support,
    waterline_window,
    wrap,
}

#[test]
fn every_test_file_is_a_module() {
    let directory = concat!(env!("CARGO_MANIFEST_DIR"), "/tests");
    let mut files: Vec<String> = std::fs::read_dir(directory)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .filter_map(|name| name.strip_suffix(".rs").map(str::to_string))
        .filter(|name| name != "main")
        .collect();
    files.sort();
    let mut modules: Vec<String> = MODULES.iter().map(|m| m.to_string()).collect();
    modules.sort();
    assert_eq!(
        files, modules,
        "tests/*.rs and the modules! list in tests/main.rs differ"
    );
}
