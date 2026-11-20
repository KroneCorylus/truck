use truck_modeling::*;

fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
    Line(Point3::from(a), Point3::from(b)).into()
}
fn saddle() -> (Vec<Curve>, Vec<Curve>) {
    let u = [-1.0, -0.3, 1.0]
        .map(|y| line([-1., y, -y], [1., y, y]))
        .to_vec();
    let v = [-1.0, 0.2, 1.0]
        .map(|x| line([x, -1., -x], [x, 1., x]))
        .to_vec();
    (u, v)
}
fn check_curves(face: &Face, curves: impl Iterator<Item = Curve>) {
    assert!(face.is_geometric_consistent());
    assert_eq!(face.boundaries()[0].len(), 4);
    let surface = face.surface();
    for (k, c) in curves.enumerate() {
        let (a, b) = c.range_tuple();
        for i in 0..=64 {
            let point = c.subs(a + (b - a) * i as f64 / 64.0);
            let uv = surface.search_nearest_parameter(point, None, 100).unwrap();
            let distance = point.distance(surface.subs(uv.0, uv.1));
            assert!(distance < 1e-6, "curve {k} sample {i}: {distance}");
        }
    }
}
#[test]
fn two_by_two_equals_coons() {
    let (u, v) = saddle();
    let u = vec![u[0].clone(), u[2].clone()];
    let v = vec![v[0].clone(), v[2].clone()];
    let boundary = builder::try_boundary(&u, &v, 1e-6).unwrap();
    let fill = builder::try_fill(&boundary.boundaries()[0], 1e-6).unwrap();
    for i in 0..=32 {
        for j in 0..=32 {
            let (s, t) = (i as f64 / 32.0, j as f64 / 32.0);
            assert!(
                boundary
                    .surface()
                    .subs(s, t)
                    .distance(fill.surface().subs(s, t))
                    < 1e-12
            );
        }
    }
    check_curves(&boundary, u.into_iter().chain(v));
}
#[test]
fn three_by_three_saddle_interpolates_nonuniform_crossings_and_reversed_curves() {
    let (mut u, mut v) = saddle();
    u[1].invert();
    v[2].invert();
    let face = builder::try_boundary(&u, &v, 1e-6).unwrap();
    for i in 0..=40 {
        for j in 0..=40 {
            let p = face.surface().subs(i as f64 / 40.0, j as f64 / 40.0);
            assert!((p.z - p.x * p.y).abs() < 1e-12);
        }
    }
    check_curves(&face, u.into_iter().chain(v));
}
#[test]
fn cylinder_network_preserves_rational_arcs() {
    let u = [0., 0.4, 2.]
        .map(|z| {
            let a = builder::vertex([2., 0., z]);
            let b = builder::vertex([0., 2., z]);
            builder::circle_arc(&a, &b, Point3::new(2.0_f64.sqrt(), 2.0_f64.sqrt(), z))
                .oriented_curve()
        })
        .to_vec();
    let v = [0., 0.37, std::f64::consts::FRAC_PI_2]
        .map(|a| {
            line(
                [2. * a.cos(), 2. * a.sin(), 0.],
                [2. * a.cos(), 2. * a.sin(), 2.],
            )
        })
        .to_vec();
    let face = builder::try_boundary(&u, &v, 1e-6).unwrap();
    for i in 0..=40 {
        for j in 0..=40 {
            let p = face.surface().subs(i as f64 / 40.0, j as f64 / 40.0);
            assert!((p.x * p.x + p.y * p.y - 4.).abs() < 1e-10);
        }
    }
    check_curves(&face, u.into_iter().chain(v));
}
#[test]
fn invalid_networks_are_diagnostic_errors() {
    let (mut u, v) = saddle();
    assert!(builder::try_boundary(&u, &v, 0.).is_err());
    assert!(builder::try_boundary(&u[..1], &v, 1e-6).is_err());
    u[1] = line([-1., -0.3, 4.], [1., -0.3, 4.]);
    let err = builder::try_boundary(&u, &v, 1e-6).unwrap_err();
    assert_eq!(err.code(), "TRUCK_MODELING_INVALID_BOUNDARY");
    assert!(err.to_string().contains("U curve 2 and V curve 1"), "{err}");
    let (u, mut v) = saddle();
    v.swap(1, 2);
    assert!(builder::try_boundary(&u, &v, 1e-6)
        .unwrap_err()
        .to_string()
        .contains("out-of-order"));
}

#[test]
fn interior_curves_shape_the_surface_and_two_by_two_curved_matches_fill() {
    let u = vec![
        line([-1., -1., 0.], [1., -1., 0.]),
        BSplineCurve::new(
            KnotVec::bezier_knot(2),
            vec![
                Point3::new(-1., 0., 0.),
                Point3::new(0., 0., 2.),
                Point3::new(1., 0., 0.),
            ],
        )
        .into(),
        line([-1., 1., 0.], [1., 1., 0.]),
    ];
    let v = vec![
        line([-1., -1., 0.], [-1., 1., 0.]),
        BSplineCurve::new(
            KnotVec::bezier_knot(2),
            vec![
                Point3::new(0., -1., 0.),
                Point3::new(0., 0., 2.),
                Point3::new(0., 1., 0.),
            ],
        )
        .into(),
        line([1., -1., 0.], [1., 1., 0.]),
    ];
    let face = builder::try_boundary(&u, &v, 1e-6).unwrap();
    assert!(
        face.surface()
            .subs(0.5, 0.5)
            .distance(Point3::new(0., 0., 1.))
            < 1e-12
    );
    check_curves(&face, u.into_iter().chain(v));

    let vertices = builder::vertices([[0., 0., 0.], [4., 0., 0.], [4., 4., 1.], [0., 4., 0.]]);
    let wire: Wire = vec![
        builder::circle_arc(&vertices[0], &vertices[1], Point3::new(2., -1., 0.)),
        builder::line(&vertices[1], &vertices[2]),
        builder::bezier(&vertices[2], &vertices[3], vec![Point3::new(2., 5., 2.)]),
        builder::line(&vertices[3], &vertices[0]),
    ]
    .into();
    let fill = builder::try_fill(&wire, 1e-6).unwrap();
    let u = vec![wire[0].oriented_curve(), wire[2].oriented_curve()];
    let v = vec![wire[3].oriented_curve(), wire[1].oriented_curve()];
    let boundary = builder::try_boundary(&u, &v, 1e-6).unwrap();
    for i in 0..=32 {
        for j in 0..=32 {
            let (s, t) = (i as f64 / 32.0, j as f64 / 32.0);
            assert!(
                boundary
                    .surface()
                    .subs(s, t)
                    .distance(fill.surface().subs(s, t))
                    < 1e-10
            );
        }
    }
    check_curves(&boundary, u.into_iter().chain(v));
}
