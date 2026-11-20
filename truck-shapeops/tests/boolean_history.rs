mod common;
use common::{modeling::*, *};
use rustc_hash::FxHashMap;
use truck_modeling::*;
use truck_shapeops::{try_and_with_history, try_or_with_history, try_subtract_with_effect};

fn check_sources(
    result: &Solid,
    sources: &FxHashMap<FaceID, FaceID>,
    a: &Solid,
    b: &Solid,
    subtraction: bool,
) {
    assert_eq!(sources.len(), result.face_iter().count());
    for face in result.face_iter() {
        let id = sources[&face.id()];
        let (source, reversed) = a
            .face_iter()
            .find(|f| f.id() == id)
            .map(|f| (f, false))
            .or_else(|| {
                b.face_iter()
                    .find(|f| f.id() == id)
                    .map(|f| (f, subtraction))
            })
            .unwrap();
        assert_eq!(
            serde_json::to_string(&face.surface()).unwrap(),
            serde_json::to_string(&source.surface()).unwrap()
        );
        assert_eq!(face.orientation(), source.orientation() != reversed);
        // Trimmed-domain membership distinguishes coplanar faces of separate components.
        let bounds: BoundingBox<Point3> = source.vertex_iter().map(|v| v.point()).collect();
        for vertex in face.vertex_iter() {
            let p = vertex.point();
            for axis in 0..3 {
                assert!(p[axis] >= bounds.min()[axis] - TOLERANCE);
                assert!(p[axis] <= bounds.max()[axis] + TOLERANCE);
            }
        }
    }
}

#[test]
fn split_faces_retain_exact_operand_domains_and_subtraction_orientation() {
    let left = cuboid(Point3::origin(), Point3::new(2., 2., 2.));
    let right = builder::translated(&left, 4. * Vector3::unit_x());
    let a = Solid::new([left.into_boundaries(), right.into_boundaries()].concat());
    let b = cuboid(Point3::new(1., -1., -1.), Point3::new(5., 1., 3.));
    let before = serde_json::to_string(&[a.compress(), b.compress()]).unwrap();
    let mut sources = FxHashMap::default();
    let intersection = try_and_with_history(&a, &b, 0.01, &mut sources).unwrap();
    check_sources(&intersection, &sources, &a, &b, false);
    assert_solid(&intersection, 4., &[0, 0], 0.01);
    let union = try_or_with_history(&a, &b, 0.01, &mut sources).unwrap();
    check_sources(&union, &sources, &a, &b, false);
    assert_solid(&union, 44., &[0], 0.01);
    let difference = try_subtract_with_effect(&a, &b, 0.01).unwrap();
    check_sources(&difference.solid, &difference.face_sources, &a, &b, true);
    assert_solid(&difference.solid, 12., &[0, 0], 0.01);
    assert!(difference
        .solid
        .face_iter()
        .any(|f| !a.face_iter().any(|s| f.id() == s.id())));
    assert_eq!(
        before,
        serde_json::to_string(&[a.compress(), b.compress()]).unwrap()
    );
}

#[test]
fn empty_and_disjoint_history_contains_only_output_faces_and_retains_ids() {
    let a = cuboid(Point3::origin(), Point3::new(1., 1., 1.));
    let b = builder::translated(&a, 3. * Vector3::unit_x());
    let empty = Solid::new(vec![]);
    let mut sources = FxHashMap::default();
    for other in [&b, &empty] {
        let result = try_or_with_history(&a, other, 0.01, &mut sources).unwrap();
        check_sources(&result, &sources, &a, other, false);
        assert!(result
            .face_iter()
            .all(|face| sources[&face.id()] == face.id()));
        let result = try_and_with_history(&a, other, 0.01, &mut sources).unwrap();
        assert!(result.boundaries().is_empty());
        assert!(sources.is_empty());
        let result = try_subtract_with_effect(&a, other, 0.01).unwrap();
        check_sources(&result.solid, &result.face_sources, &a, other, true);
        assert!(result
            .solid
            .face_iter()
            .all(|face| result.face_sources[&face.id()] == face.id()));
    }
}

#[test]
fn analytic_holes_report_modified_caps_and_leave_generated_walls_unmapped() {
    let a = cuboid(Point3::origin(), Point3::new(4., 4., 2.));
    let wire = primitive::circle(
        Point3::new(3., 2., -1.),
        Point3::new(2., 2., -1.),
        Vector3::unit_z(),
        2,
    );
    let b = builder::tsweep(
        &builder::try_attach_plane(&[wire]).unwrap(),
        4. * Vector3::unit_z(),
    );
    let result = try_subtract_with_effect(&a, &b, 0.01).unwrap();
    assert_eq!(result.face_sources.len(), 6);
    let mut modified = 0;
    for face in result.solid.face_iter() {
        if let Some(&source) = result.face_sources.get(&face.id()) {
            let original = a.face_iter().find(|f| f.id() == source).unwrap();
            assert_eq!(
                serde_json::to_string(&face.surface()).unwrap(),
                serde_json::to_string(&original.surface()).unwrap()
            );
            if source != face.id() {
                modified += 1;
                assert_eq!(face.boundaries().len(), 2);
            }
        } else {
            assert!(matches!(face.surface(), Surface::Extruded(_)));
        }
    }
    assert_eq!(modified, 2);
    assert_solid(&result.solid, 32. - 2. * std::f64::consts::PI, &[1], 0.01);
}
