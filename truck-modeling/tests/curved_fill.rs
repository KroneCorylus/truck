use truck_modeling::*;

fn polygon(points: &[[f64; 3]]) -> Wire {
    let vertices: Vec<_> = points.iter().map(|p| builder::vertex(*p)).collect();
    (0..vertices.len())
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % vertices.len()]))
        .collect()
}

fn check_boundary(wire: &Wire) -> Face {
    let face = builder::try_fill(wire, 1e-6).unwrap();
    assert!(face.is_geometric_consistent());
    assert_eq!(face.boundaries()[0].len(), wire.len());
    let surface = face.surface();
    let Surface::NurbsSurface(ref nurbs) = surface else {
        panic!("expected NURBS")
    };
    let bsp = nurbs.non_rationalized();
    let controls = bsp.control_points();
    let n = controls.len() - 1;
    let m = controls[0].len() - 1;
    let sides = [
        NurbsCurve::new(BSplineCurve::new(
            bsp.knot_vecs().0.clone(),
            controls.iter().map(|row| row[0]).collect(),
        )),
        NurbsCurve::new(BSplineCurve::new(
            bsp.knot_vecs().1.clone(),
            controls[n].clone(),
        )),
        NurbsCurve::new(BSplineCurve::new(
            bsp.knot_vecs().0.clone(),
            controls.iter().map(|row| row[m]).collect(),
        )),
        NurbsCurve::new(BSplineCurve::new(
            bsp.knot_vecs().1.clone(),
            controls[0].clone(),
        )),
    ];
    let mut max_distance: f64 = 0.0;
    for (i, edge) in wire.iter().enumerate() {
        assert_eq!(edge.id(), face.boundaries()[0][i].id());
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        for k in 0..=100 {
            let p = curve.subs(a + (b - a) * k as f64 / 100.0);
            let t = sides[i].search_nearest_parameter(p, None, 100).unwrap();
            let distance = p.distance(sides[i].subs(t));
            max_distance = max_distance.max(distance);
            assert!(distance <= 1e-6, "edge {i}, sample {k}: {distance}");
        }
    }
    for i in 1..20 {
        for j in 1..20 {
            let (u, v) = (i as f64 / 20.0, j as f64 / 20.0);
            assert!(surface.subs(u, v).is_finite());
            assert!(surface.uder(u, v).cross(surface.vder(u, v)).magnitude() > 1e-8);
        }
    }
    println!(
        "{} sides: maximum sampled boundary distance {max_distance:e}",
        wire.len()
    );
    face
}

#[test]
fn coplanar_lines_are_flat_with_exact_area() {
    let face = check_boundary(&polygon(&[
        [0., 0., 2.],
        [3., 0., 2.],
        [3., 4., 2.],
        [0., 4., 2.],
    ]));
    let s = face.surface();
    let mut area = 0.0;
    for i in 0..20 {
        for j in 0..20 {
            let (u, v) = ((i as f64 + 0.5) / 20.0, (j as f64 + 0.5) / 20.0);
            assert!((s.subs(u, v).z - 2.0).abs() < 1e-12);
            area += s.uder(u, v).cross(s.vder(u, v)).magnitude() / 400.0;
        }
    }
    assert!((area - 12.0).abs() < 1e-12);
}

#[test]
fn four_skew_lines_reproduce_hyperbolic_paraboloid() {
    let face = check_boundary(&polygon(&[
        [-1., -1., 1.],
        [1., -1., -1.],
        [1., 1., 1.],
        [-1., 1., -1.],
    ]));
    let s = face.surface();
    for i in 0..=40 {
        for j in 0..=40 {
            let p = s.subs(i as f64 / 40.0, j as f64 / 40.0);
            assert!((p.z - p.x * p.y).abs() < 1e-12);
        }
    }
}

#[test]
fn mixed_arc_multispan_spline_and_line_boundaries_are_exact() {
    let v = builder::vertices([[0., 0., 0.], [4., 0., 0.], [4., 4., 2.], [0., 4., 0.]]);
    let spline = BSplineCurve::new(
        KnotVec::from(vec![0., 0., 0., 0.2, 0.7, 1., 1., 1.]),
        vec![
            v[2].point(),
            Point3::new(3., 4., 3.),
            Point3::new(2., 5., 2.),
            Point3::new(1., 4., 1.),
            v[3].point(),
        ],
    );
    let wire: Wire = vec![
        builder::circle_arc(&v[0], &v[1], Point3::new(2., -1., 0.)),
        builder::line(&v[1], &v[2]),
        Edge::new(&v[2], &v[3], spline.into()),
        builder::line(&v[3], &v[0]),
    ]
    .into();
    check_boundary(&wire);
    check_boundary(&wire.inverse());
}

#[test]
fn curved_triangle_has_three_edges_without_a_phantom_seam() {
    let v = builder::vertices([[0., 0., 0.], [4., 0., 0.], [2., 3., 1.]]);
    let wire: Wire = vec![
        builder::line(&v[0], &v[1]),
        builder::bezier(&v[1], &v[2], vec![Point3::new(4., 2., 3.)]),
        builder::line(&v[2], &v[0]),
    ]
    .into();
    check_boundary(&wire);
}

#[test]
fn unequal_rational_endpoint_weights_keep_the_exact_curve() {
    let mut wire = polygon(&[[0., 0., 0.], [4., 0., 0.], [4., 4., 1.], [0., 4., 0.]]);
    let edge = &wire[0];
    let curve = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(0., 0., 0., 2.),
            Vector4::new(2., -1., 1., 1.),
            Vector4::new(12., 0., 0., 3.),
        ],
    ));
    wire[0] = Edge::new(edge.front(), edge.back(), curve.into());
    check_boundary(&wire);
}

#[test]
fn unsupported_boundaries_return_errors() {
    let wire = polygon(&[
        [0., 0., 0.],
        [1., 0., 0.],
        [2., 1., 0.],
        [1., 2., 1.],
        [0., 1., 0.],
    ]);
    assert!(builder::try_fill(&wire, 1e-6)
        .unwrap_err()
        .to_string()
        .contains("three or four"));
    let open: Wire = wire.iter().take(3).cloned().collect();
    assert!(builder::try_fill(&open, 1e-6).is_err());
    assert!(builder::try_fill(&wire, f64::NAN).is_err());
    let crossed = polygon(&[[0., 0., 0.], [1., 1., 0.], [0., 1., 0.], [1., 0., 0.]]);
    assert!(builder::try_fill(&crossed, 1e-6)
        .unwrap_err()
        .to_string()
        .contains("singular interior"));
    let mut bad = polygon(&[[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]]);
    let edge = &bad[0];
    bad[0] = Edge::new(
        edge.front(),
        edge.back(),
        Line(Point3::new(0., 0., 1.), Point3::new(1., 0., 0.)).into(),
    );
    assert!(builder::try_fill(&bad, 1e-6)
        .unwrap_err()
        .to_string()
        .contains("endpoints"));
}

#[test]
fn unequal_endpoint_weights_preserve_every_spline_span() {
    let mut wire = polygon(&[[0., 0., 0.], [4., 0., 0.], [4., 4., 1.], [0., 4., 0.]]);
    let curve = NurbsCurve::new(BSplineCurve::new(
        KnotVec::from(vec![0., 0., 0., 0.4, 1., 1., 1.]),
        vec![
            Vector4::new(0., 0., 0., 2.),
            Vector4::new(1., -1., 1., 1.),
            Vector4::new(3., -1., 1., 1.5),
            Vector4::new(12., 0., 0., 3.),
        ],
    ));
    wire[0] = Edge::new(wire[0].front(), wire[0].back(), curve.into());
    check_boundary(&wire);
}
