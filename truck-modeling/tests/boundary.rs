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
    for scale in [1e-20, 1e20] {
        let scaled = |curves: &[Curve]| {
            curves
                .iter()
                .map(|c| {
                    let mut c = c.try_lift_up().unwrap();
                    for p in c.control_points_mut() {
                        *p *= scale;
                    }
                    Curve::from(NurbsCurve::new(c))
                })
                .collect::<Vec<_>>()
        };
        let other = builder::try_boundary(&scaled(&u), &scaled(&v), 1e-6)
            .unwrap()
            .surface();
        for i in 0..=20 {
            for j in 0..=20 {
                let (a, b) = (i as f64 / 20., j as f64 / 20.);
                assert!(
                    face.surface().subs(a, b).distance(other.subs(a, b)) < 1e-8,
                    "homogeneous scale {scale} at {a},{b}"
                );
            }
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

fn dome() -> (Vec<Curve>, Vec<Curve>) {
    let sections = |swap: bool| {
        [-1.0_f64, 0., 1.]
            .map(|y| {
                let points = [(-1., 0.), (0., 2. * (1. - y * y)), (1., 0.)].map(|(x, z)| {
                    if swap {
                        Point3::new(y, x, z)
                    } else {
                        Point3::new(x, y, z)
                    }
                });
                let mut c = BSplineCurve::new(KnotVec::bezier_knot(2), points.to_vec());
                c.elevate_degree();
                Curve::from(c)
            })
            .to_vec()
    };
    (sections(false), sections(true))
}

#[test]
fn cubic_network_reproduces_biquadratic_dome_with_continuous_normals() {
    let (u, v) = dome();
    let face = builder::try_boundary(&u, &v, 1e-6).unwrap();
    let s = face.surface();
    let mut error = 0.0_f64;
    let mut jump = 0.0_f64;
    for i in 0..=100 {
        for j in 0..=100 {
            let (a, b) = (i as f64 / 100., j as f64 / 100.);
            let p = s.subs(a, b);
            error = error.max((p.z - (1. - p.x * p.x) * (1. - p.y * p.y)).abs());
        }
    }
    for i in 0..=100 {
        let t = i as f64 / 100.;
        for ((a, b), (c, d)) in [
            ((0.5 - 1e-8, t), (0.5 + 1e-8, t)),
            ((t, 0.5 - 1e-8), (t, 0.5 + 1e-8)),
        ] {
            jump = jump.max(s.normal(a, b).cross(s.normal(c, d)).magnitude());
        }
    }
    assert!(error < 1e-10, "analytic error {error}");
    assert!(jump < 1e-6, "normal jump {jump}");
    check_curves(&face, u.into_iter().chain(v));
    println!("biquadratic dome: max analytic error {error:e}, normal jump {jump:e}");
}

#[test]
fn different_curve_speeds_are_reconciled_without_an_interior_crease() {
    let (mut u, mut v) = dome();
    // Cubic curves on the flat outer sides have different parameter speeds.
    u[0] = BSplineCurve::new(
        KnotVec::bezier_knot(3),
        vec![
            Point3::new(-1., -1., 0.),
            Point3::new(-0.9, -1., 0.),
            Point3::new(0., -1., 0.),
            Point3::new(1., -1., 0.),
        ],
    )
    .into();
    v[2] = BSplineCurve::new(
        KnotVec::bezier_knot(3),
        vec![
            Point3::new(1., -1., 0.),
            Point3::new(1., 0., 0.),
            Point3::new(1., 0.9, 0.),
            Point3::new(1., 1., 0.),
        ],
    )
    .into();
    let face = builder::try_boundary(&u, &v, 1e-6).unwrap();
    check_curves(&face, u.into_iter().chain(v));
    let Surface::NurbsSurface(s) = face.surface() else {
        panic!()
    };
    let mut worst = 0.0_f64;
    for knots in [
        s.non_rationalized().uknot_vec(),
        s.non_rationalized().vknot_vec(),
    ] {
        for &k in knots.iter().filter(|&&k| k > 1e-6 && k < 1. - 1e-6) {
            for j in 0..=20 {
                let t = j as f64 / 20.;
                for ((a, b), (c, d)) in [
                    ((k - 1e-8, t), (k + 1e-8, t)),
                    ((t, k - 1e-8), (t, k + 1e-8)),
                ] {
                    worst = worst.max(s.normal(a, b).cross(s.normal(c, d)).magnitude());
                }
            }
        }
    }
    assert!(worst < 1e-5, "normal jump {worst}");
    println!("unequal parameter speeds: normal jump {worst:e}");
}

#[test]
fn spherical_network_tangency_preserves_all_sections() {
    let point =
        |a: f64, b: f64| Point3::new(2. * b.cos() * a.cos(), 2. * b.cos() * a.sin(), 2. * b.sin());
    let u = [0.1, 0.5, 0.9]
        .map(|b| {
            builder::circle_arc(
                &builder::vertex(point(-0.7, b)),
                &builder::vertex(point(0.8, b)),
                point(0.05, b),
            )
            .oriented_curve()
        })
        .to_vec();
    let v = [-0.7, 0.05, 0.8]
        .map(|a| {
            builder::circle_arc(
                &builder::vertex(point(a, 0.1)),
                &builder::vertex(point(a, 0.9)),
                point(a, 0.5),
            )
            .oriented_curve()
        })
        .to_vec();
    let support: Surface = Processor::new(Sphere::new(Point3::origin(), 2.)).into();
    let before = builder::try_boundary(&u, &v, 1e-6).unwrap().surface();
    let face = builder::try_boundary_with_tangency(
        &u,
        &v,
        &vec![Some(support); 4],
        1e-6,
        0.1_f64.to_radians(),
    )
    .unwrap();
    check_curves(&face, u.into_iter().chain(v));
    let s = face.surface();
    let mut worst = 0.0_f64;
    let mut g0 = 0.0_f64;
    let mut jump = 0.0_f64;
    for i in 0..=400 {
        let t = i as f64 / 400.;
        for (a, b) in [(t, 0.), (1., t), (t, 1.), (0., t)] {
            g0 = g0.max(
                before
                    .normal(a, b)
                    .cross(before.subs(a, b).to_vec().normalize())
                    .magnitude()
                    .asin(),
            );
            worst = worst.max(
                s.normal(a, b)
                    .cross(s.subs(a, b).to_vec().normalize())
                    .magnitude()
                    .asin(),
            );
        }
    }
    for k in 0..=100 {
        let t = k as f64 / 100.;
        for ((a, b), (c, d)) in [
            ((0.5 - 1e-8, t), (0.5 + 1e-8, t)),
            ((t, 0.5 - 1e-8), (t, 0.5 + 1e-8)),
        ] {
            jump = jump.max(s.normal(a, b).cross(s.normal(c, d)).magnitude());
        }
    }
    assert!(jump < 1e-5, "tangent network normal jump {jump}");
    println!(
        "sphere G0 normal error {} degrees; corrected normal jump {jump:e}",
        g0.to_degrees()
    );
    assert!(worst < 0.1_f64.to_radians(), "normal error {worst}");
    println!(
        "sphere network: max support normal error {} degrees",
        worst.to_degrees()
    );
}

#[test]
fn boundary_tangency_rejects_incompatible_interior_tangents_and_invalid_conditions() {
    let (u, v) = dome();
    let plane: Surface = Plane::new(
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(0., 1., 0.),
    )
    .into();
    let error =
        builder::try_boundary_with_tangency(&u, &v, &[Some(plane), None, None, None], 1e-6, 0.001)
            .unwrap_err();
    assert_eq!(error.code(), "TRUCK_MODELING_INVALID_BOUNDARY");
    assert!(
        error.to_string().contains("interior network curve"),
        "{error}"
    );
    assert!(builder::try_boundary_with_tangency(&u, &v, &[None], 1e-6, 0.001).is_err());
    assert!(
        builder::try_boundary_with_tangency(&u, &v, &[None, None, None, None], 1e-6, 0.).is_err()
    );
    let a = builder::try_boundary(&u, &v, 1e-6).unwrap().surface();
    let b = builder::try_boundary_with_tangency(&u, &v, &[None, None, None, None], 1e-6, 0.001)
        .unwrap()
        .surface();
    assert_eq!(
        serde_json::to_value(a).unwrap(),
        serde_json::to_value(b).unwrap()
    );
}
