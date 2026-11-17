mod common;
use std::{f64::consts::PI, time::Instant};
use truck_base::diagnostics::Code;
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
fn collapsed_inside_fillet_is_rejected_explicitly() {
    let cube = primitive::cuboid(BoundingBox::from_iter([
        Point3::origin(),
        Point3::new(10., 10., 10.),
    ]));
    let mut ids: Vec<_> = cube
        .edge_iter()
        .filter(|e| (e.front().point().z - e.back().point().z).abs() > 9.)
        .map(|e| e.id())
        .collect();
    let mut seen = std::collections::HashSet::new();
    ids.retain(|id| seen.insert(*id));
    let solid = truck_shapeops::fillet::try_fillet_solid_edges(&cube, &ids, 1., 0.001)
        .unwrap()
        .solid;
    let top = solid
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - 10.).abs() < 1e-8))
        .unwrap()
        .id();
    for t in [1., 1.1] {
        let err = try_shell_with_history(&solid, &[top], t, false).unwrap_err();
        assert_eq!(err.code, Code::NoOffset);
        assert_eq!(err.stage, "offset_surface");
        assert_eq!(
            err.cause.unwrap().code,
            "TRUCK_MODELING_OFFSET_RADIUS_NOT_POSITIVE"
        );
    }
    latency("collapsed fillet rejection", || {
        std::hint::black_box(try_shell_with_history(&solid, &[top], 1.1, false).unwrap_err());
    });
    let k = 1. - PI / 4.;
    let area = 100. - 4. * k;
    let perimeter = 40. - 8. * k;
    let result = try_shell_with_history(&solid, &[top], 0.2, false).unwrap();
    common::assert_solid(
        &result.solid,
        area * 10. - (area - perimeter * 0.2 + PI * 0.04) * 9.8,
        &[0],
        0.001,
    );
    latency("vertical fillets shell", || {
        std::hint::black_box(try_shell_with_history(&solid, &[top], 0.2, false).unwrap());
    });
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
