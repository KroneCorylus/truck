use truck_stepio::r#in::*;

const STEP_DIRECTORY: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../resources/step/");

#[test]
fn occt_assy() {
    let step_string = std::fs::read_to_string([STEP_DIRECTORY, "occt-assy.step"].concat()).unwrap();
    let table = Table::from_step(&step_string).unwrap();
    let (assy, skipped) = table.step_assy().unwrap();
    assert!(skipped.is_empty(), "{skipped:?}");
    assert_eq!(assy.len(), 3);
    let top = assy.top_nodes().next().unwrap();
    let paths = assy.maximal_paths_iter(top.index()).collect::<Vec<_>>();
    assert_eq!(paths.len(), 5);
}

#[test]
fn a_degenerate_placement_is_an_error() {
    use truck_geometry::prelude::{Matrix3, Matrix4};
    const AXIS: &str = "#13 = DIRECTION('',(0.,0.,1.));";
    let text = std::fs::read_to_string([STEP_DIRECTORY, "occt-assy.step"].concat()).unwrap();
    assert!(text.contains(AXIS));
    // All components are placed from this axis.
    for (axis, placed) in [
        ("0.,0.,1.", 5),
        ("0.,0.,0.", 0),
        ("1.,0.,0.", 0),
        ("0.,0.,1.E400", 0),
    ] {
        let text = text.replace(AXIS, &format!("#13 = DIRECTION('',({axis}));"));
        let table = Table::from_step(&text).unwrap();
        let (assy, _) = table.step_assy().unwrap();
        let matrices = || assy.all_edges().map(|edge| edge.matrix());
        assert_eq!(matrices().count(), 5);
        assert_eq!(
            matrices().filter_map(|m| Matrix4::try_from(m).ok()).count(),
            placed,
            "{axis}"
        );
        assert!(matrices().all(|m| Matrix3::try_from(m).is_err()));
    }
}
