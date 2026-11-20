use truck_modeling::*;

fn cylinder_hole() -> (Wire, Surface, Shell) {
    let xs = [-1.0_f64, -0.7, 0.8, 1.0];
    let zs = [-1.0_f64, 0.0, 3.0, 4.0];
    let point = |u: f64, z: f64| Point3::new(2. * u.cos(), 2. * u.sin(), z);
    let vertices = xs
        .iter()
        .map(|&u| {
            zs.iter()
                .map(|&z| builder::vertex(point(u, z)))
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let u = (0..3)
        .map(|i| {
            (0..4)
                .map(|j| {
                    builder::circle_arc(
                        &vertices[i][j],
                        &vertices[i + 1][j],
                        point((xs[i] + xs[i + 1]) * 0.5, zs[j]),
                    )
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let v = (0..4)
        .map(|i| {
            (0..3)
                .map(|j| builder::line(&vertices[i][j], &vertices[i][j + 1]))
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let arc = builder::circle_arc(&vertices[0][0], &vertices[3][0], point(0., -1.));
    let source: Face = builder::tsweep(&arc, Vector3::new(0., 0., 5.));
    let support = source.surface();
    let mut shell = Shell::new();
    let mut hole = Wire::new();
    for i in 0..3 {
        for j in 0..3 {
            let wire: Wire = vec![
                u[i][j].clone(),
                v[i + 1][j].clone(),
                u[i][j + 1].inverse(),
                v[i][j].inverse(),
            ]
            .into();
            if i == 1 && j == 1 {
                hole = wire;
            } else {
                shell.push(Face::new(vec![wire], support.clone()));
            }
        }
    }
    (hole, support, shell)
}

#[test]
fn cylinder_hole_matches_support_normals_and_sews_with_original_edges() {
    let (wire, support, mut shell) = cylinder_hole();
    let patch = builder::try_fill_with_tangency(
        &wire,
        &vec![Some(support.clone()); 4],
        1e-6,
        0.1_f64.to_radians(),
    )
    .unwrap();
    assert!(patch.is_geometric_consistent());
    let s = patch.surface();
    let mut max_angle: f64 = 0.0;
    let mut max_distance: f64 = 0.0;
    for side in 0..4 {
        assert_eq!(wire[side].id(), patch.boundaries()[0][side].id());
        for k in 0..=400 {
            let t = k as f64 / 400.;
            let (u, v) = match side {
                0 => (t, 0.),
                1 => (1., t),
                2 => (t, 1.),
                _ => (0., t),
            };
            let p = s.subs(u, v);
            let expected = Vector3::new(p.x, p.y, 0.).normalize();
            let n = s.uder(u, v).cross(s.vder(u, v)).normalize();
            let angle = n.cross(expected).magnitude().asin();
            max_angle = max_angle.max(angle);
            assert!(angle < 0.1_f64.to_radians(), "side {side} t {t}: {angle}");
            for inward in [1e-5, 1e-4, 1e-3] {
                let (u, v) = match side {
                    0 => (t, inward),
                    1 => (1. - inward, t),
                    2 => (t, 1. - inward),
                    _ => (inward, t),
                };
                let p = s.subs(u, v);
                let distance = ((p.x * p.x + p.y * p.y).sqrt() - 2.).abs();
                max_distance = max_distance.max(distance);
                assert!(distance < 1e-5, "near side {side}: {distance}");
            }
        }
    }
    shell.push(patch);
    assert_eq!(
        shell.shell_condition(),
        truck_topology::shell::ShellCondition::Oriented
    );
    assert_eq!(shell.extract_boundaries().len(), 1);
    assert!(shell.is_geometric_consistent());
    println!(
        "max normal error {} degrees; near-boundary radial error {max_distance:e}",
        max_angle.to_degrees()
    );
}

#[test]
fn position_conditions_are_identical_to_original_coons() {
    let (wire, _, _) = cylinder_hole();
    let a = builder::try_fill(&wire, 1e-6).unwrap().surface();
    let b = builder::try_fill_with_tangency(&wire, &[None, None, None, None], 1e-6, 0.001)
        .unwrap()
        .surface();
    assert_eq!(
        serde_json::to_value(a).unwrap(),
        serde_json::to_value(b).unwrap()
    );
}

#[test]
fn incompatible_corner_planes_and_missing_support_return_errors() {
    let (wire, support, _) = cylinder_hole();
    let plane: Surface = Plane::new(
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(0., 1., 0.),
    )
    .into();
    let error = builder::try_fill_with_tangency(
        &wire,
        &[Some(plane), Some(support.clone()), None, None],
        1e-6,
        0.001,
    )
    .unwrap_err();
    assert!(error.to_string().contains("corner"), "{error}");
    let shifted = support.transformed(Matrix4::from_translation(Vector3::new(10., 0., 0.)));
    assert!(builder::try_fill_with_tangency(
        &wire,
        &[Some(shifted), None, None, None],
        1e-6,
        0.001
    )
    .unwrap_err()
    .to_string()
    .contains("support"));
}

fn sphere_hole() -> (Wire, Surface, Shell) {
    let xs = [-1.0_f64, -0.7, 0.8, 1.0];
    let ys = [-0.2_f64, 0.1, 0.9, 1.1];
    let point =
        |u: f64, v: f64| Point3::new(2. * v.cos() * u.cos(), 2. * v.cos() * u.sin(), 2. * v.sin());
    let vertices = xs
        .iter()
        .map(|&u| {
            ys.iter()
                .map(|&v| builder::vertex(point(u, v)))
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let u = (0..3)
        .map(|i| {
            (0..4)
                .map(|j| {
                    builder::circle_arc(
                        &vertices[i][j],
                        &vertices[i + 1][j],
                        point((xs[i] + xs[i + 1]) * 0.5, ys[j]),
                    )
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let v = (0..4)
        .map(|i| {
            (0..3)
                .map(|j| {
                    builder::circle_arc(
                        &vertices[i][j],
                        &vertices[i][j + 1],
                        point(xs[i], (ys[j] + ys[j + 1]) * 0.5),
                    )
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let support: Surface = Processor::new(Sphere::new(Point3::origin(), 2.)).into();
    let mut shell = Shell::new();
    let mut hole = Wire::new();
    for i in 0..3 {
        for j in 0..3 {
            let wire: Wire = vec![
                u[i][j].clone(),
                v[i + 1][j].clone(),
                u[i][j + 1].inverse(),
                v[i][j].inverse(),
            ]
            .into();
            if i == 1 && j == 1 {
                hole = wire;
            } else {
                shell.push(Face::new(vec![wire], support.clone()));
            }
        }
    }
    (hole, support, shell)
}

#[test]
fn spherical_hole_improves_g0_and_sews_into_valid_neighbour_shell() {
    let (wire, support, mut shell) = sphere_hole();
    let g0 = builder::try_fill(&wire, 1e-6).unwrap().surface();
    let face =
        builder::try_fill_with_tangency(&wire, &vec![Some(support); 4], 1e-6, 0.1_f64.to_radians())
            .unwrap();
    let s = face.surface();
    let mut worst: f64 = 0.;
    let mut before: f64 = 0.;
    let mut radial: f64 = 0.;
    for side in 0..4 {
        for k in 0..=400 {
            let t = k as f64 / 400.;
            let (u, v) = match side {
                0 => (t, 0.),
                1 => (1., t),
                2 => (t, 1.),
                _ => (0., t),
            };
            let n = s.uder(u, v).cross(s.vder(u, v)).normalize();
            let expected = s.subs(u, v).to_vec().normalize();
            assert!(n.dot(expected) > 0.);
            worst = worst.max(n.cross(expected).magnitude().asin());
            before = before.max(
                g0.uder(u, v)
                    .cross(g0.vder(u, v))
                    .normalize()
                    .cross(expected)
                    .magnitude()
                    .asin(),
            );
            let (u, v) = match side {
                0 => (t, 1e-3),
                1 => (1. - 1e-3, t),
                2 => (t, 1. - 1e-3),
                _ => (1e-3, t),
            };
            radial = radial.max((s.subs(u, v).to_vec().magnitude() - 2.).abs());
        }
    }
    assert!(before > 1_f64.to_radians(), "G0 already tangent? {before}");
    assert!(worst < 0.1_f64.to_radians(), "normal error {worst}");
    assert!(radial < 1e-5, "near-boundary distance {radial}");
    assert!(face.is_geometric_consistent());
    shell.push(face);
    assert_eq!(
        shell.shell_condition(),
        truck_topology::shell::ShellCondition::Oriented
    );
    assert_eq!(shell.extract_boundaries().len(), 1);
    assert!(shell.is_geometric_consistent());
    println!(
        "sphere G0 {} degrees -> G1 {} degrees, near-boundary radial {radial:e}",
        before.to_degrees(),
        worst.to_degrees()
    );
}

#[test]
fn mixed_and_reversed_conditions_follow_their_edges() {
    let (wire, support, _) = sphere_hole();
    for (wire, conditions) in [
        (
            wire.clone(),
            vec![Some(support.clone()), None, Some(support.clone()), None],
        ),
        (wire.inverse(), vec![Some(support); 4]),
    ] {
        let face = builder::try_fill_with_tangency(&wire, &conditions, 1e-6, 0.1_f64.to_radians())
            .unwrap();
        assert!(face.is_geometric_consistent());
        for (i, edge) in wire.iter().enumerate() {
            assert_eq!(edge.id(), face.boundaries()[0][i].id());
        }
        let s = face.surface();
        for (side, condition) in conditions.iter().enumerate() {
            if condition.is_none() {
                continue;
            }
            for k in 0..=200 {
                let t = k as f64 / 200.;
                let (u, v) = match side {
                    0 => (t, 0.),
                    1 => (1., t),
                    2 => (t, 1.),
                    _ => (0., t),
                };
                let n = s.uder(u, v).cross(s.vder(u, v)).normalize();
                assert!(
                    n.cross(s.subs(u, v).to_vec().normalize()).magnitude()
                        < 0.1_f64.to_radians().sin()
                );
            }
        }
    }
}

#[test]
fn three_sided_tangent_fill_has_no_extra_edge() {
    let vertices = builder::vertices([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]);
    let q = 0.5_f64.sqrt();
    let wire: Wire = vec![
        builder::circle_arc(&vertices[0], &vertices[1], Point3::new(q, q, 0.)),
        builder::circle_arc(&vertices[1], &vertices[2], Point3::new(0., q, q)),
        builder::circle_arc(&vertices[2], &vertices[0], Point3::new(q, 0., q)),
    ]
    .into();
    let support: Surface = Processor::new(Sphere::new(Point3::origin(), 1.)).into();
    let face =
        builder::try_fill_with_tangency(&wire, &vec![Some(support); 3], 1e-6, 0.1_f64.to_radians())
            .unwrap();
    assert_eq!(face.boundaries()[0].len(), 3);
    assert!(face.is_geometric_consistent());
    let s = face.surface();
    for side in 0..3 {
        for k in 1..200 {
            let t = k as f64 / 200.;
            let (u, v) = match side {
                0 => (t, 0.),
                1 => (1., t),
                _ => (t, 1.),
            };
            let n = s.uder(u, v).cross(s.vder(u, v)).normalize();
            assert!(
                n.cross(s.subs(u, v).to_vec().normalize()).magnitude() < 0.1_f64.to_radians().sin()
            );
        }
    }
}
