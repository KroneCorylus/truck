mod common;
use std::{f64::consts::PI, time::Instant};
use truck_modeling::*;
use truck_shapeops::local::try_shell_with_history;

fn latency(label: &str, mut run: impl FnMut()) {
    run();
    let mut times: Vec<_> = (0..31)
        .map(|_| {
            let start = Instant::now();
            run();
            start.elapsed()
        })
        .collect();
    times.sort_unstable();
    eprintln!("{label}: median {:?} (31 warmed operations)", times[15]);
}

fn hemisphere_cylinder() -> Solid {
    let equator = builder::vertex(Point3::new(3., 0., 4.));
    let meridian: Wire = builder::rsweep(
        &equator,
        Point3::new(0., 0., 4.),
        -Vector3::unit_y(),
        Rad(PI / 2.),
        2,
    );
    let mut generator = Wire::from(vec![builder::line(
        &builder::vertex(Point3::new(3., 0., 0.)),
        &equator,
    )]);
    generator.extend(meridian);
    let mut shell: Shell = builder::cone(&generator.inverse(), Vector3::unit_z(), Rad(7.), 4);
    let boundaries = shell.extract_boundaries();
    assert_eq!(boundaries.len(), 1);
    shell.push(builder::try_attach_plane(&[boundaries[0].inverse()]).unwrap());
    let solid = Solid::new(vec![shell]);
    common::assert_solid(&solid, PI * 9. * 4. + 2. * PI * 27. / 3., &[0], 0.001);
    solid
}

fn frustum() -> Solid {
    let bottom: Wire = builder::rsweep(
        &builder::vertex(Point3::new(2., 0., 0.)),
        Point3::origin(),
        Vector3::unit_z(),
        Rad(7.),
        4,
    );
    let top = builder::transformed(
        &bottom,
        Matrix4::from_translation(Vector3::new(0., 0., 4.))
            * Matrix4::from_nonuniform_scale(2., 2., 1.),
    );
    let mut shell: Shell = builder::try_wire_homotopy(&bottom, &top).unwrap();
    let mut surface: Surface = Processor::new(RevolutedCurve::by_revolution(
        Curve::Line(Line(Point3::new(2., 0., 0.), Point3::new(4., 0., 4.))),
        Point3::origin(),
        Vector3::unit_z(),
    ))
    .into();
    if !surface.elementary().unwrap().1 {
        surface.invert();
    }
    for face in &shell {
        face.set_surface(surface.clone());
    }
    shell.push(builder::try_attach_plane(&[bottom]).unwrap().inverse());
    shell.push(builder::try_attach_plane(&[top]).unwrap());
    Solid::new(vec![shell])
}

fn check(source: &Solid, opening_z: f64, expected: impl Fn(bool) -> f64, label: &str) {
    let transform = Matrix4::from_translation(Vector3::new(13., -7., 23.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for placement in [Matrix4::identity(), transform] {
        let solid = builder::transformed(source, placement);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        let inverse = placement.invert().unwrap();
        let opening = solid
            .face_iter()
            .find(|f| {
                f.vertex_iter()
                    .all(|v| (inverse.transform_point(v.point()).z - opening_z).abs() < 1e-8)
            })
            .unwrap()
            .id();
        for outward in [false, true] {
            let history = try_shell_with_history(&solid, &[opening], 0.2, outward).unwrap();
            assert!(history.solid.is_geometric_consistent());
            common::assert_solid(&history.solid, expected(outward), &[0], 0.001);
            let ids: std::collections::HashSet<_> =
                history.solid.face_iter().map(Face::id).collect();
            let mapped: std::collections::HashSet<_> = history
                .outer_faces
                .iter()
                .chain(&history.inner_faces)
                .map(|&(id, _)| id)
                .collect();
            assert_eq!(ids, mapped);
            assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
        }
    }
    let opening = source
        .face_iter()
        .find(|f| {
            f.vertex_iter()
                .all(|v| (v.point().z - opening_z).abs() < 1e-8)
        })
        .unwrap()
        .id();
    latency(label, || {
        std::hint::black_box(try_shell_with_history(source, &[opening], 0.2, false).unwrap());
    });
}

#[test]
fn cylinder_with_hemispherical_end_shells_from_flat_end() {
    check(
        &hemisphere_cylinder(),
        0.,
        |outward| {
            let volume = |r: f64| PI * r * r * 4. + 2. * PI * r.powi(3) / 3.;
            if outward {
                volume(3.2) - volume(3.)
            } else {
                volume(3.) - volume(2.8)
            }
        },
        "hemisphere cylinder shell",
    );
}

#[test]
fn cone_frustum_shells_from_larger_end() {
    check(
        &frustum(),
        4.,
        |outward| {
            let d = if outward { 0.2 } else { -0.2 };
            let lo = -d;
            let r0 = 2. + 0.5 * lo + d * 1.25_f64.sqrt();
            let r1 = 4. + d * 1.25_f64.sqrt();
            let original = PI * 4. / 3. * (4. + 8. + 16.);
            let changed = PI * (4. - lo) / 3. * (r0 * r0 + r0 * r1 + r1 * r1);
            if outward {
                changed - original
            } else {
                original - changed
            }
        },
        "cone frustum shell",
    );
}

#[test]
fn collapsed_vertical_fillets_leave_sharp_inner_edges() {
    for (a, b, height) in [(10., 10., 10.), (20., 30., 6.)] {
        let cube = primitive::cuboid(BoundingBox::from_iter([
            Point3::origin(),
            Point3::new(a, b, height),
        ]));
        let mut ids: Vec<_> = cube
            .edge_iter()
            .filter(|e| (e.front().point().z - e.back().point().z).abs() > height - 1.)
            .map(|e| e.id())
            .collect();
        let mut seen = std::collections::HashSet::new();
        ids.retain(|id| seen.insert(*id));
        let solid = truck_shapeops::fillet::try_fillet_solid_edges(&cube, &ids, 1., 0.001)
            .unwrap()
            .solid;
        let top = solid
            .face_iter()
            .find(|f| f.vertex_iter().all(|v| (v.point().z - height).abs() < 1e-8))
            .unwrap()
            .id();
        for t in [1., 1.1, 2.] {
            let result = try_shell_with_history(&solid, &[top], t, false).unwrap();
            assert!(result.solid.is_geometric_consistent());
            assert_eq!(result.inner_faces.len(), 5);
            common::assert_solid(
                &result.solid,
                (a * b - 4. * (1. - PI / 4.)) * height - (a - 2. * t) * (b - 2. * t) * (height - t),
                &[0],
                0.001,
            );
        }
        let k = 1. - PI / 4.;
        let area = a * b - 4. * k;
        let perimeter = 2. * (a + b) - 8. * k;
        let result = try_shell_with_history(&solid, &[top], 0.2, false).unwrap();
        common::assert_solid(
            &result.solid,
            area * height - (area - perimeter * 0.2 + PI * 0.04) * (height - 0.2),
            &[0],
            0.001,
        );
        latency("vertical fillets shell", || {
            std::hint::black_box(try_shell_with_history(&solid, &[top], 0.2, false).unwrap());
        });
    }
}

#[test]
fn closed_torus_shell_preserves_periodic_contacts() {
    let meridian: Wire = builder::rsweep(
        &builder::vertex(Point3::new(5., 0., 0.)),
        Point3::new(4., 0., 0.),
        Vector3::unit_y(),
        Rad(7.),
        4,
    );
    let shell: Shell = builder::rsweep(&meridian, Point3::origin(), Vector3::unit_z(), Rad(7.), 4);
    let solid = Solid::new(vec![shell]);
    common::assert_solid(&solid, 8. * PI * PI, &[1], 0.001);
    for outward in [false, true] {
        let result = try_shell_with_history(&solid, &[], 0.2, outward).unwrap();
        let changed = if outward { 1.2_f64 } else { 0.8_f64 };
        let expected = 8. * PI * PI * (changed * changed - 1.).abs();
        assert!(result.solid.is_geometric_consistent());
        common::assert_solid(&result.solid, expected, &[1, 1], 0.001);
    }
}

#[test]
fn collapsed_all_twelve_fillets_leave_sharp_inner_corners() {
    check_collapsed_all_twelve_fillets(2.);
}

#[test]
fn equal_radius_all_twelve_fillets_leave_sharp_inner_corners() {
    check_collapsed_all_twelve_fillets(1.);
}

fn check_collapsed_all_twelve_fillets(t: f64) {
    let cube = primitive::cuboid(BoundingBox::from_iter([
        Point3::origin(),
        Point3::new(20., 30., 10.),
    ]));
    let mut seen = std::collections::HashSet::new();
    let edges: Vec<_> = cube
        .edge_iter()
        .map(|e| e.id())
        .filter(|id| seen.insert(*id))
        .collect();
    let source = truck_shapeops::fillet::try_fillet_solid_edges(&cube, &edges, 1., 0.001)
        .unwrap()
        .solid;
    let outer_volume = 18. * 28. * 8.
        + 2. * (18. * 28. + 28. * 8. + 8. * 18.)
        + PI * (18. + 28. + 8.)
        + 4. * PI / 3.;
    let transform = Matrix4::from_translation(Vector3::new(13., -7., 23.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for placement in [Matrix4::identity(), transform] {
        let solid = builder::transformed(&source, placement);
        let inverse = placement.invert().unwrap();
        let top = solid
            .face_iter()
            .find(|f| {
                f.vertex_iter()
                    .all(|v| (inverse.transform_point(v.point()).z - 10.).abs() < 1e-8)
            })
            .unwrap()
            .id();
        let before = serde_json::to_string(&solid.compress()).unwrap();
        for open in [true, false] {
            let removed = if open { vec![top] } else { vec![] };
            let result = try_shell_with_history(&solid, &removed, t, false).unwrap();
            let expected = outer_volume
                - (20. - 2. * t) * (30. - 2. * t) * (10. - if open { t } else { 2. * t });
            assert!(result.solid.is_geometric_consistent());
            common::assert_solid(
                &result.solid,
                expected,
                if open { &[0] } else { &[0, 0] },
                0.001,
            );
            let ids: std::collections::HashSet<_> =
                result.solid.face_iter().map(Face::id).collect();
            let mapped: std::collections::HashSet<_> = result
                .outer_faces
                .iter()
                .chain(&result.inner_faces)
                .map(|&(id, _)| id)
                .collect();
            assert_eq!(ids, mapped);
            assert_eq!(result.inner_faces.len(), if open { 5 } else { 6 });
            assert_eq!(
                result.outer_faces.len(),
                if open && t == 1. { 25 } else { 26 }
            );
            let inner: std::collections::HashSet<_> =
                result.inner_faces.iter().map(|&(id, _)| id).collect();
            assert!(result
                .solid
                .face_iter()
                .filter(|f| inner.contains(&f.id()))
                .all(|f| matches!(f.surface(), Surface::Plane(_))));
            assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
        }
    }
}

#[test]
fn mixed_vertical_fillets_collapse_only_the_small_radius() {
    let r = 3.;
    let s = r / f64::sqrt(2.);
    let v: Vec<_> = [
        (1., 0.),
        (17., 0.),
        (20., 3.),
        (20., 30.),
        (0., 30.),
        (0., 1.),
    ]
    .map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)))
    .into();
    let wire = Wire::from(vec![
        builder::line(&v[0], &v[1]),
        builder::circle_arc(&v[1], &v[2], Point3::new(17. + s, 3. - s, 0.)),
        builder::line(&v[2], &v[3]),
        builder::line(&v[3], &v[4]),
        builder::line(&v[4], &v[5]),
        builder::circle_arc(
            &v[5],
            &v[0],
            Point3::new(1. - 1. / f64::sqrt(2.), 1. - 1. / f64::sqrt(2.), 0.),
        ),
    ]);
    let solid = builder::tsweep(
        &builder::try_attach_plane(&[wire]).unwrap(),
        Vector3::unit_z() * 10.,
    );
    let top = solid
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - 10.).abs() < 1e-8))
        .unwrap()
        .id();
    let result = try_shell_with_history(&solid, &[top], 2., false).unwrap();
    assert!(result.solid.is_geometric_consistent());
    common::assert_solid(
        &result.solid,
        (600. - (1. - PI / 4.) * 10.) * 10. - (16. * 26. - (1. - PI / 4.)) * 8.,
        &[0],
        0.001,
    );
    assert_eq!(result.inner_faces.len(), 6);
    let inner: std::collections::HashSet<_> =
        result.inner_faces.iter().map(|&(id, _)| id).collect();
    let radii: Vec<_> = result
        .solid
        .face_iter()
        .filter(|f| inner.contains(&f.id()))
        .filter_map(|f| match f.surface().elementary() {
            Some((Elementary::Cylinder { radius, .. }, _)) => Some(radius),
            _ => None,
        })
        .collect();
    assert_eq!(radii.len(), 1);
    assert!((radii[0] - 1.).abs() < 1e-8);
}

#[test]
fn concave_vertical_fillet_grows_when_thickness_exceeds_radius() {
    let vertices = [
        (0., 0.),
        (30., 0.),
        (30., 15.),
        (15., 15.),
        (15., 30.),
        (0., 30.),
    ]
    .map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let wire: Wire = (0..6)
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % 6]))
        .collect();
    let source = builder::tsweep(
        &builder::try_attach_plane(&[wire]).unwrap(),
        Vector3::unit_z() * 10.,
    );
    let edge = source
        .edge_iter()
        .find(|e| {
            [e.front(), e.back()]
                .iter()
                .all(|v| (v.point().x - 15.).abs() < 1e-8 && (v.point().y - 15.).abs() < 1e-8)
        })
        .unwrap()
        .id();
    let solid = truck_shapeops::fillet::try_fillet_solid_edges(&source, &[edge], 1., 0.001)
        .unwrap()
        .solid;
    let top = solid
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - 10.).abs() < 1e-8))
        .unwrap()
        .id();
    let result = try_shell_with_history(&solid, &[top], 2., false).unwrap();
    assert!(result.solid.is_geometric_consistent());
    let k = 1. - PI / 4.;
    common::assert_solid(
        &result.solid,
        (675. + k) * 10. - (451. + 9. * k) * 8.,
        &[0],
        0.001,
    );
    let inner: std::collections::HashSet<_> =
        result.inner_faces.iter().map(|&(id, _)| id).collect();
    let radii: Vec<_> = result
        .solid
        .face_iter()
        .filter(|f| inner.contains(&f.id()))
        .filter_map(|f| match f.surface().elementary() {
            Some((Elementary::Cylinder { radius, .. }, _)) => Some(radius),
            _ => None,
        })
        .collect();
    assert_eq!(radii.len(), 1);
    assert!((radii[0] - 3.).abs() < 1e-8);
}
