mod common;
use std::collections::HashSet;
use truck_modeling::*;
use truck_shapeops::fillet::*;

fn fixture(matrix: Matrix4, curvature: f64) -> (Solid, Edge) {
    let a = Vertex::new(Point3::new(0., 0., 1.));
    let b = Vertex::new(Point3::new(1., 0., 1. + curvature));
    let lo = [
        Vertex::new(Point3::origin()),
        Vertex::new(Point3::new(1., 0., 0.)),
    ];
    let curve = BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![a.point(), Point3::new(0.5, 0., 1.), b.point()],
    );
    let boundary: Wire = vec![
        builder::line(&lo[0], &a),
        Edge::new(&a, &b, curve.into()),
        builder::line(&b, &lo[1]),
        builder::line(&lo[1], &lo[0]),
    ]
    .into();
    let solid: Solid = builder::tsweep(
        &builder::try_attach_plane(&[boundary]).unwrap(),
        Vector3::unit_y(),
    );
    let solid = builder::transformed(&solid, matrix);
    let (a, b) = (
        matrix.transform_point(a.point()),
        matrix.transform_point(a.point() + Vector3::unit_y()),
    );
    let mut seen = HashSet::new();
    let selected: Vec<_> = solid
        .edge_iter()
        .filter(|e| seen.insert(e.id()))
        .filter_map(|e| {
            if e.front().point().near(&a) && e.back().point().near(&b) {
                Some(e.clone())
            } else if e.front().point().near(&b) && e.back().point().near(&a) {
                Some(e.inverse())
            } else {
                None
            }
        })
        .collect();
    assert_eq!(selected.len(), 1);
    (solid, selected[0].clone())
}

fn check(matrix: Matrix4) {
    let inverse = matrix.invert().unwrap();
    for curvature in [0.8, -0.4] {
        let (solid, selected) = fixture(matrix, curvature);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        common::assert_solid(&solid, 1. + curvature / 3., &[0], 1e-5);
        for wall_reference in [false, true] {
            for degrees in [30_f64, 45., 60.] {
                let distance = 0.1_f64;
                let tangent = degrees.to_radians().tan();
                let root = if wall_reference {
                    2. * distance
                        / (1. / tangent
                            + (1. / (tangent * tangent) - 4. * curvature * distance).sqrt())
                } else {
                    distance
                        * (2.
                            / (1. + (1. + 4. * curvature * curvature * distance * distance).sqrt()))
                        .sqrt()
                };
                let wall = if wall_reference {
                    distance
                } else {
                    root * (2. * curvature * root + tangent)
                        / (1. - 2. * curvature * root * tangent)
                        - curvature * root * root
                };
                let cap = (root * root + curvature * curvature * root.powi(4)).sqrt();
                // x^2 + (k*x^2)^2 = cap^2 on z=1+k*x^2; integrate the removed section exactly.
                let x =
                    cap * (2. / (1. + (1. + 4. * curvature * curvature * cap * cap).sqrt())).sqrt();
                let expected = 1. + curvature / 3. - wall * x / 2. + curvature * x.powi(3) / 6.;
                for edge in [selected.clone(), selected.inverse()] {
                    let supports: Vec<_> = solid
                        .face_iter()
                        .filter_map(|face| {
                            face.edge_iter().find(|e| e.id() == edge.id())?;
                            let wall_side = matches!(face.surface(), Surface::Plane(_));
                            Some((face.id(), wall_side))
                        })
                        .collect();
                    assert_eq!(supports.len(), 2);
                    let wire: Wire = vec![edge].into();
                    let reference = supports
                        .iter()
                        .find(|(_, wall)| *wall == wall_reference)
                        .unwrap()
                        .0;
                    let result = try_chamfer_solid_along_wire_angle(
                        &solid,
                        &wire,
                        reference,
                        distance,
                        Rad(degrees.to_radians()),
                        0.001,
                    )
                    .unwrap();
                    assert!(result.solid.is_geometric_consistent());
                    assert_eq!(result.generated_faces.len(), 1);
                    assert_eq!(
                        result.solid.face_iter().count(),
                        solid.face_iter().count() + 1
                    );
                    let mut count = 0;
                    for (id, wall_side) in supports {
                        let support = &result
                            .modified_faces
                            .iter()
                            .find(|(old, _)| *old == id)
                            .unwrap()
                            .1;
                        for edge in result.generated_faces[0]
                            .edge_iter()
                            .filter(|edge| support.edge_iter().any(|q| q.id() == edge.id()))
                        {
                            let c = edge.oriented_curve();
                            let (a, b) = c.range_tuple();
                            for i in 0..=128 {
                                let p =
                                    inverse.transform_point(c.subs(a + (b - a) * i as f64 / 128.));
                                let d = if wall_side { wall } else { cap };
                                let guide = Point3::new(0., p.y, 1.);
                                assert!(
                                    (p.distance(guide) - d).abs() < 1e-6,
                                    "normal-section chord is {}, expected {d}",
                                    p.distance(guide)
                                );
                                if wall_side {
                                    assert!(p.x.abs() < 1e-6);
                                    assert!((p.z - (1. - wall)).abs() < 1e-6);
                                } else {
                                    assert!((p.x - x).abs() < 1e-6);
                                    assert!((p.z - (1. + curvature * p.x * p.x)).abs() < 1e-6);
                                }
                                count += 1;
                            }
                        }
                    }
                    assert_eq!(count, 258);
                    common::assert_solid(&result.solid, expected, &[0], 1e-6);
                    common::blend::assert_step(&result.solid, expected, 2e-6);
                    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
                }
            }
        }
    }
}
#[test]
fn normal_section_angles_preserve_contacts_and_material() { check(Matrix4::identity()); }
#[test]
fn transformed_normal_section_angles_preserve_contacts_and_material() {
    check(
        Matrix4::from_translation(Vector3::new(0.3, -0.2, 0.1))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7)),
    );
}

#[test]
fn normal_section_angles_reject_invalid_parameters_and_nonlocal_contacts() {
    let (solid, edge) = fixture(Matrix4::identity(), 0.8);
    let before = serde_json::to_string(&solid.compress()).unwrap();
    let reference = solid
        .face_iter()
        .find(|f| {
            matches!(f.surface(), Surface::Plane(_)) && f.edge_iter().any(|e| e.id() == edge.id())
        })
        .unwrap()
        .id();
    let wire: Wire = vec![edge].into();
    let unrelated = solid
        .face_iter()
        .find(|f| !f.edge_iter().any(|e| e.id() == wire[0].id()))
        .unwrap()
        .id();
    let error = try_chamfer_solid_along_wire_angle(&solid, &wire, unrelated, 0.1, Rad(0.5), 0.001)
        .unwrap_err();
    assert_eq!(
        error.code,
        truck_base::diagnostics::Code::UnsupportedTopology
    );
    assert_eq!(error.stage, "validate_reference");
    let error =
        try_chamfer_solid_along_wire_angle(&solid, &Wire::new(), reference, 0.1, Rad(0.5), 0.001)
            .unwrap_err();
    assert_eq!(error.code, truck_base::diagnostics::Code::EmptySelection);
    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    for angle in [0., -0.1, std::f64::consts::FRAC_PI_2, f64::NAN] {
        let error =
            try_chamfer_solid_along_wire_angle(&solid, &wire, reference, 0.1, Rad(angle), 0.001)
                .unwrap_err();
        assert_eq!(error.code, truck_base::diagnostics::Code::InvalidParameter);
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
    // For z=1+0.8*x^2 this request has no real local intersection: cot(angle)^2-4*k*d<0.
    let error = try_chamfer_solid_along_wire_angle(
        &solid,
        &wire,
        reference,
        0.15,
        Rad(60_f64.to_radians()),
        0.001,
    )
    .unwrap_err();
    assert_eq!(
        error.code,
        truck_base::diagnostics::Code::BlendConstructionFailed
    );
    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
}

#[test]
fn changing_the_wedge_keeps_the_reference_setback_and_bevel_angle() {
    let distance = 0.75;
    let angle = 30_f64.to_radians();
    for opening in [60_f64, 110.] {
        let theta = opening.to_radians();
        let x = Vector3::unit_x();
        let slope = Vector3::new(theta.cos(), theta.sin(), 0.);
        let [o, a, b] =
            [Vector3::zero(), 4. * x, 4. * slope].map(|v| Vertex::new(Point3::from_vec(v)));
        let triangle = vec![
            builder::line(&o, &a),
            builder::line(&a, &b),
            builder::line(&b, &o),
        ];
        let solid: Solid = builder::tsweep(
            &builder::try_attach_plane(&[triangle.into()]).unwrap(),
            2. * Vector3::unit_z(),
        );
        let guide = common::blend::edge_through(&solid.boundaries()[0], Point3::new(0., 0., 1.));
        // Sine rule in the removed triangle. Its height along the guide is two.
        let other = distance * angle.sin() / (theta + angle).sin();
        let volume = (16. - distance * other) * theta.sin();
        for (reference_dir, opposite_dir) in [(x, slope), (slope, x)] {
            let reference = solid
                .face_iter()
                .find(|f| {
                    f.vertex_iter().all(|v| {
                        v.point()
                            .to_vec()
                            .dot(reference_dir.cross(Vector3::unit_z()))
                            .abs()
                            < TOLERANCE
                    })
                })
                .unwrap();
            for edge in [guide.clone(), guide.inverse()] {
                let wire: Wire = vec![edge].into();
                let result = try_chamfer_solid_along_wire_angle(
                    &solid,
                    &wire,
                    reference.id(),
                    distance,
                    Rad(angle),
                    0.001,
                )
                .unwrap();
                common::assert_solid(&result.solid, volume, &[0], 0.001);
                let [bevel] = result.generated_faces.as_slice() else {
                    panic!("expected one bevel")
                };
                for z in [0., 2.] {
                    let corner = Point3::new(0., 0., z);
                    let contact = |dir: Vector3| {
                        bevel
                            .vertex_iter()
                            .map(|v| v.point())
                            .find(|p| (*p - corner).cross(dir).magnitude() < TOLERANCE)
                            .unwrap()
                    };
                    let start = contact(reference_dir);
                    let end = contact(opposite_dir);
                    assert!((start.distance(corner) - distance).abs() < TOLERANCE);
                    assert!((end.distance(corner) - other).abs() < TOLERANCE);
                    let measured = (corner - start).angle(end - start);
                    assert!((measured.0 - angle).abs() < TOLERANCE);
                }
            }
        }
    }
}

/// The bevel fills the corner instead of cutting it.
#[test]
fn concave_edges_take_angles_too() {
    let points = [(0., 0.), (3., 0.), (3., 1.), (1., 1.), (1., 3.), (0., 3.)];
    let vertices = points.map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let profile: Wire = (0..6)
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % 6]))
        .collect();
    let face = builder::try_attach_plane(&[profile]).unwrap();
    let solid: Solid = builder::tsweep(&face, 2. * Vector3::unit_z());
    let base = Point3::new(1., 1., 0.);
    let edge = common::blend::edge_through(&solid.boundaries()[0], base + Vector3::unit_z());
    let sides = solid
        .face_iter()
        .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()));
    let sides: Vec<_> = sides.map(Face::id).collect();
    assert_eq!(sides.len(), 2);
    for (edge, reference) in [(edge.clone(), sides[0]), (edge.inverse(), sides[1])] {
        let angle = 30_f64.to_radians();
        let wire = vec![edge].into();
        let result =
            try_chamfer_solid_along_wire_angle(&solid, &wire, reference, 0.5, Rad(angle), 1e-3)
                .unwrap();
        let expected = 10. + 0.5 * 0.5 * angle.tan() / 2. * 2.;
        common::assert_solid(&result.solid, expected, &[0], 1e-3);
    }
}
