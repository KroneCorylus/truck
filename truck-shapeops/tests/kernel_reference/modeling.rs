//! Feature chains for OCCT draft, offset, chamfer, thrusection, pipe and de/step,
//! and SMLib local operations, primitives, topology and tessellation.
use super::*;
use common::blend::{assert_step, edge_through, face_through};
use truck_shapeops::{fillet, local};

fn at(part: &Solid, p: [f64; 3]) -> FaceID {
    let shell = &part.boundaries()[0];
    shell[face_through(shell, p.into())].id()
}

fn assert_drafted_box(part: &Solid, expected_area: f64) {
    common::assert_counts(part, 8, 12, 6);
    let area: f64 = part
        .face_iter()
        .map(|face| {
            let wire = &face.absolute_boundaries()[0];
            wire.iter()
                .map(|e| e.front().point().to_vec().cross(e.back().point().to_vec()))
                .sum::<Vector3>()
                .magnitude()
                / 2.
        })
        .sum();
    assert!(
        (area - expected_area).abs() < 0.005,
        "DRAW surface area {expected_area}, got {area}"
    );
}

#[test]
fn draft_angle_a1() {
    let stock = block(10., 20., 30.);
    let side = at(&stock, [10., 10., 15.]);
    let neutral = Plane::new(
        Point3::new(5., 10., 30.),
        Point3::new(6., 10., 30.),
        Point3::new(5., 11., 30.),
    );
    // DRAW's positive draft narrows along the pull. Truck uses the opposite sign.
    let angle: Rad<f64> = Deg(-5.).into();
    let result = local::try_draft(&stock, &[side], &neutral, Vector3::unit_z(), angle).unwrap();
    check(
        &result,
        6000. - 20. * 30. * 30. * angle.0.tan() / 2.,
        &[0],
        TOL,
    );
    assert_drafted_box(&result, 2333.52);
    for v in result.vertex_iter() {
        let p = v.point();
        if p.x > 0. {
            assert!((p.x - (10. + (p.z - 30.) * angle.0.tan())).abs() < 1e-8);
        }
    }
}

fn yz_plane(x: f64) -> Plane {
    Plane::new(
        Point3::new(x, 0., 0.),
        Point3::new(x, 1., 0.),
        Point3::new(x, 0., 1.),
    )
}

#[test]
fn draft_angle_a3() {
    let mut part = block(10., 20., 30.);
    for (point, x, degrees) in [
        ([5., 0., 15.], 0., 4.),
        ([5., 20., 15.], 10., 6.),
        ([5., 10., 30.], 0., 5.),
    ] {
        let face = at(&part, point);
        part = local::try_draft(
            &part,
            &[face],
            &yz_plane(x),
            Vector3::unit_x(),
            Deg(-degrees).into(),
        )
        .unwrap();
    }
    let area = |x: f64| {
        let width = 20. - x * 4f64.to_radians().tan() + (10. - x) * 6f64.to_radians().tan();
        width * (30. - x * 5f64.to_radians().tan())
    };
    // The section area is quadratic, so Simpson's rule is exact.
    check(
        &part,
        10. * (area(0.) + 4. * area(5.) + area(10.)) / 6.,
        &[0],
        TOL,
    );
    assert_drafted_box(&part, 2191.56);
}

#[test]
fn draft_angle_a4() {
    let part = block(10., 20., 30.);
    let sides =
        [[5., 0., 15.], [5., 20., 15.], [5., 10., 0.], [5., 10., 30.]].map(|p| at(&part, p));
    let result = local::try_draft(
        &part,
        &sides,
        &yz_plane(0.),
        Vector3::unit_x(),
        Deg(-5.).into(),
    )
    .unwrap();
    let t = 5f64.to_radians().tan();
    check(&result, 6000. - 5000. * t + 4000. * t * t / 3., &[0], TOL);
    assert_drafted_box(&result, 2084.26);
}

#[test]
fn move_and_offset_back() {
    let stock = block(10., 20., 30.);
    let side = at(&stock, [10., 10., 15.]);
    let moved = local::try_move_faces(&stock, &[side], 2. * Vector3::unit_x()).unwrap();
    check(&moved, 7200., &[0], TOL);
    let side = at(&moved, [12., 10., 15.]);
    let restored = local::try_offset_faces(&moved, &[side], -2.).unwrap();
    check(&restored, 6000., &[0], TOL);
    common::assert_counts(&restored, 8, 12, 6);
    for v in stock.vertex_iter() {
        assert!(restored.vertex_iter().any(|w| v.point().near(&w.point())));
    }
}

#[test]
fn inward_and_outward_open_shell() {
    let part = block(10., 20., 30.);
    let top = at(&part, [5., 10., 30.]);
    let inside = local::try_shell(&part, &[top], 2.).unwrap();
    let outside = local::try_shell_outward(&part, &[top], 2.).unwrap();
    for (solid, volume) in [
        (&inside, 6000. - 6. * 16. * 28.),
        (&outside, 14. * 24. * 32. - 6000.),
    ] {
        check(solid, volume, &[0], TOL);
        assert_eq!(
            solid
                .face_iter()
                .filter(|f| f.absolute_boundaries().len() == 2)
                .count(),
            1
        );
        assert_step(solid, volume, TOL);
    }
    check(&part, 6000., &[0], TOL);
}

#[test]
fn failed_thickening_preserves_input() {
    let part = block(10., 20., 30.);
    let before = serde_json::to_string(&part.compress()).unwrap();
    let top = at(&part, [5., 10., 30.]);
    for t in [0., -1., f64::INFINITY, f64::NAN, 5., 6.] {
        assert!(
            local::try_shell(&part, &[top], t).is_err(),
            "accepted thickness {t}"
        );
    }
    assert_eq!(serde_json::to_string(&part.compress()).unwrap(), before);
    check(&part, 6000., &[0], TOL);
}

#[test]
fn unequal_chamfer_step() {
    let stock = block(10., 20., 30.);
    let edge = edge_through(&stock.boundaries()[0], Point3::new(10., 20., 15.));
    let result =
        fillet::try_chamfer_solid_edges_with_distances(&stock, &[(edge.id(), [1., 3.])], &[], TOL)
            .unwrap();
    assert_eq!(result.generated_faces.len(), 1);
    let volume = 6000. - 1.5 * 30.;
    check(&result.solid, volume, &[0], TOL);
    assert_step(&result.solid, volume, TOL);
}

#[test]
fn rounded_edge_step() {
    let stock = block(10., 20., 30.);
    let edge = edge_through(&stock.boundaries()[0], Point3::new(10., 20., 15.));
    let result =
        fillet::try_fillet_solid_edges_with_radii(&stock, &[(edge.id(), 2.)], TOL).unwrap();
    assert_eq!(result.generated_faces.len(), 1);
    let volume = 6000. - common::fillet_removed_volume(2., 30.);
    check(&result.solid, volume, &[0], TOL);
    assert_step(&result.solid, volume, TOL);
}

#[test]
fn tapered_loft_translated_sections() {
    let sections = [(0., 4., 0.), (2., 3., 5.), (4., 2., 10.)].map(|(x, r, z)| {
        let v = builder::vertices([(x - r, -r, z), (x + r, -r, z), (x + r, r, z), (x - r, r, z)]);
        (0..4)
            .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
            .collect::<Wire>()
    });
    let loft: Solid = builder::try_loft(&sections).unwrap();
    let volume = 10. * (64. + 32. + 16.) / 3.;
    check(&loft, volume, &[0], TOL);
    assert_step(&loft, volume, TOL);
}

#[test]
fn pipe_with_offset_profile_and_bore() {
    let center = Point3::new(14., 18., 30.);
    let [outer, inner] = [3., 1.].map(|r| {
        let vertex = builder::vertex(center + r * Vector3::unit_x());
        builder::rsweep(&vertex, center, Vector3::unit_z(), Rad(TAU), 2)
    });
    let profile = builder::try_attach_plane(&[outer, inner.inverse()]).unwrap();
    let ends = builder::vertices([(10., 20., 30.), (10., 20., 38.)]);
    let path = Wire::from(vec![builder::line(&ends[0], &ends[1])]);
    let result = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    check(&result, 64. * PI, &[1], TOL);
    for v in result.vertex_iter() {
        let p = v.point() - center;
        let radius = p.x.hypot(p.y);
        assert!((radius - 3.).abs() < TOL || (radius - 1.).abs() < TOL);
        assert!(p.z.abs() < TOL || (p.z - 8.).abs() < TOL);
    }
}

#[test]
fn mirrored_void_preserves_signed_mesh_volume() {
    let outer = block(10., 10., 10.);
    let mut void = cuboid(Point3::new(2., 2., 2.), Point3::new(8., 8., 8.));
    void.not();
    let part = Solid::new(vec![
        outer.boundaries()[0].clone(),
        void.boundaries()[0].clone(),
    ]);
    check(&part, 784., &[0, 0], TOL);
    let mut mirror = builder::scaled(&part, Point3::origin(), Vector3::new(-2., 1., 1.));
    mirror.not();
    check(&mirror, 1568., &[0, 0], TOL);
}

#[test]
fn drilled_stock_step_and_refinement() {
    let blank = block(24., 16., 6.);
    let bore = cylinder(Point3::new(6., 8., -1.), Vector3::unit_z(), 2., 8.);
    let blind = cylinder(Point3::new(18., 8., 3.), Vector3::unit_z(), 3., 4.);
    let through = try_subtract(&blank, &bore, TOL).unwrap();
    check(&through, 2304. - 24. * PI, &[1], TOL);
    let part = try_subtract(&through, &blind, TOL).unwrap();
    let expected = 2304. - 51. * PI;
    for tol in [0.01, TOL] {
        check(&part, expected, &[1], tol);
    }
    assert_step(&part, expected, TOL);
}

#[test]
#[cfg(feature = "step-test")]
fn repair_periodic_cylinder_twice() {
    use truck_shapeops::RobustSplitClosedEdgesAndFaces;
    use truck_stepio::r#in::Table;
    let table = Table::from_step(include_str!(
        "../fixtures/closed-face-splitting/tangent-stacked-cylinders.step"
    ))
    .unwrap();
    let (mut raw, skipped) = table
        .to_compressed_solid(table.manifold_solid_brep.values().next().unwrap())
        .unwrap();
    assert!(skipped.is_empty());
    assert!(raw
        .boundaries
        .iter()
        .any(|shell| shell.edges.iter().any(|e| e.vertices.0 == e.vertices.1)));
    raw.robust_split_closed_edges_and_faces(1e-5);
    let healed = serde_json::to_value(&raw).unwrap();
    raw.robust_split_closed_edges_and_faces(1e-5);
    assert_eq!(serde_json::to_value(&raw).unwrap(), healed);
    let mapped = raw
        .try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        )
        .unwrap();
    check(&Solid::extract(mapped).unwrap(), 2500. * PI, &[0], TOL);
}
