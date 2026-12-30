mod common;
use common::assert_solid;
use std::f64::consts::{FRAC_PI_2, PI};
use truck_modeling::*;

fn circle(radius: f64, z: f64) -> Wire {
    let vertices: Vec<_> = (0..4)
        .map(|i| {
            let t = FRAC_PI_2 * i as f64;
            builder::vertex(Point3::new(radius * t.cos(), radius * t.sin(), z))
        })
        .collect();
    (0..4)
        .map(|i| {
            let a = FRAC_PI_2 * i as f64;
            Edge::new(
                &vertices[i],
                &vertices[(i + 1) % 4],
                Curve::Conic(Processor::with_transform(
                    TrimmedCurve::new(UnitCircle::new(), (a, a + FRAC_PI_2)),
                    Matrix4::from_translation(Vector3::new(0., 0., z))
                        * Matrix4::from_nonuniform_scale(radius, radius, 1.),
                )),
            )
        })
        .collect()
}
fn tube(outer: f64, inner: f64, z: f64, height: f64) -> Solid {
    let mut wires = vec![circle(outer, z)];
    if inner > 0. {
        wires.push(circle(inner, z).inverse());
    }
    let face = builder::try_attach_plane(wires).unwrap();
    builder::tsweep(&face, Vector3::unit_z() * height)
}

#[test]
fn extending_a_notch_preserves_the_common_circular_rim() {
    let block = common::modeling::cuboid(Point3::new(-10., -10., 0.), Point3::new(10., 10., 10.));
    let mut tool = builder::translated(&tube(3., 0., 10., -10.), 10. * Vector3::unit_x());
    tool.not();
    let cut = truck_shapeops::try_subtract(&block, &tool, 0.01).unwrap();
    let top = cut
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - 10.).abs() < 1e-10))
        .unwrap();
    let extension = builder::tsweep(top, Vector3::unit_z());
    let joined = truck_shapeops::try_or(&cut, &extension, 0.01).unwrap();
    assert_solid(&joined, 11. * (400. - 4.5 * PI), &[0], 0.001);
}

#[test]
fn hole_exactly_matches_existing_bore() {
    let target = tube(5., 2., 0., 6.);
    for angle in [0., 0.17, PI / 4.] {
        let tool = builder::rotated(
            &tube(2., 0., 0., 6.),
            Point3::origin(),
            Vector3::unit_z(),
            Rad(angle),
        );
        let result = truck_shapeops::try_subtract_with_effect(&target, &tool, 0.01)
            .unwrap_or_else(|e| panic!("angle {angle}: {e:?}"));
        assert!(!result.removed_material);
        assert_solid(&result.solid, 126. * PI, &[1], 0.001);
    }
}

#[test]
fn coaxial_cylinders_partially_overlap() {
    let target = tube(2., 0., 0., 6.);
    for angle in [0., 0.17, PI / 4.] {
        let tool = builder::rotated(
            &tube(2., 0., 3., 6.),
            Point3::origin(),
            Vector3::unit_z(),
            Rad(angle),
        );
        let result = truck_shapeops::try_subtract_with_effect(&target, &tool, 0.01)
            .unwrap_or_else(|e| panic!("angle {angle}: {e:?}"));
        assert!(result.removed_material);
        assert_solid(&result.solid, 12. * PI, &[0], 0.001);
        assert_solid(
            &truck_shapeops::try_and(&target, &tool, 0.01).unwrap(),
            12. * PI,
            &[0],
            0.001,
        );
        assert_solid(
            &truck_shapeops::try_or(&target, &tool, 0.01).unwrap(),
            36. * PI,
            &[0],
            0.001,
        );
    }
}

fn housing_operands() -> [Solid; 2] {
    let compressed: [CompressedSolid; 2] =
        serde_json::from_str(include_str!("fixtures/annular-boss-bore.json")).unwrap();
    compressed.map(|s| Solid::extract(s).unwrap())
}

#[test]
fn bore_through_annular_boss() {
    let [target, tool] = housing_operands();
    assert_solid(&target, 22728. + 720. * PI, &[0], 0.001);
    assert_solid(&tool, 768. * PI, &[0], 0.001);
    let result = truck_shapeops::try_subtract_with_effect(&target, &tool, 0.01).unwrap();
    assert!(result.removed_material);
    // Box minus its 54 x 44 x 22 cavity, plus the radius 12/8 boss above z=3,
    // minus the radius-8 bore through the 3 mm floor.
    assert_solid(&result.solid, 22728. + 528. * PI, &[1], 0.001);
}

#[test]
fn longer_hole_extends_existing_bore_into_material() {
    let [target, tool] = housing_operands();
    let tool = builder::scaled(&tool, Point3::new(0., 0., 12.), Vector3::new(1., 1., 1.5));
    let result = truck_shapeops::try_subtract_with_effect(&target, &tool, 0.01).unwrap();
    assert!(result.removed_material);
    assert_solid(&result.solid, 22728. + 528. * PI, &[1], 0.001);
}
