//! Exact normal prisms: volume oracles integrate cylindrical/spherical coordinates.
mod common;
use common::assert_solid;
use std::{f64::consts::PI, time::Instant};
use truck_base::diagnostics::Code;
use truck_modeling::*;
use truck_shapeops::local::try_thicken;

fn cylinder_patch() -> Shell {
    let v = builder::vertex(Point3::new(3., 0., 0.));
    let arc: Wire = builder::rsweep(&v, Point3::origin(), Vector3::unit_z(), Rad(PI / 2.), 2);
    builder::tsweep(&arc, Vector3::unit_z() * 4.)
}

fn sphere_cap(native: bool) -> Shell {
    let v = builder::vertex(Point3::new(0., 0., 3.));
    let meridian: Wire = builder::rsweep(&v, Point3::origin(), Vector3::unit_y(), Rad(PI / 3.), 2);
    let cap: Shell = builder::cone(&meridian, Vector3::unit_z(), Rad(7.), 4);
    if native {
        for face in cap.iter() {
            face.set_surface(Surface::Sphere(Processor::new(Sphere::new(
                Point3::origin(),
                3.,
            ))));
        }
    }
    cap
}

fn latency(label: &str, mut run: impl FnMut()) {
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

fn check(shell: &Shell, expected: f64, label: &str) {
    let solid = try_thicken(shell, 0.2).unwrap();
    latency(label, || {
        std::hint::black_box(try_thicken(shell, 0.2).unwrap());
    });
    assert!(solid.is_geometric_consistent());
    assert_solid(&solid, expected, &[0], 0.001);
}

#[test]
fn thickened_cylinder_patch() {
    check(
        &cylinder_patch(),
        PI / 4. * (3.2_f64.powi(2) - 9.) * 4.,
        "cylinder patch",
    );
}

#[test]
fn thickened_sphere_cap() {
    let volume = 2. * PI * (1. - (PI / 3.).cos()) * (3.2_f64.powi(3) - 27.) / 3.;
    for native in [false, true] {
        check(
            &sphere_cap(native),
            volume,
            if native { "native cap" } else { "revolved cap" },
        );
    }
}

#[test]
fn analytic_fold_has_a_diagnostic() {
    let shell: Shell = cylinder_patch().iter().map(Face::inverse).collect();
    let err = try_thicken(&shell, 3.).unwrap_err();
    latency("fold rejection", || {
        std::hint::black_box(try_thicken(&shell, 3.).unwrap_err());
    });
    assert_eq!(err.code, Code::NoOffset);
    assert_eq!(err.stage, "offset_surface");
    assert!(err.context.face_index.is_some());
    assert_eq!(
        err.cause.unwrap().code,
        "TRUCK_MODELING_OFFSET_RADIUS_NOT_POSITIVE"
    );
}

fn nurbs_patch(surface: NurbsSurface<Vector4>) -> Shell {
    let corners =
        [(0., 0.), (1., 0.), (1., 1.), (0., 1.)].map(|(u, v)| builder::vertex(surface.subs(u, v)));
    let curves: [Curve; 4] = [
        surface.row_curve(0).into(),
        surface.column_curve(2).into(),
        surface.row_curve(1).inverse().into(),
        surface.column_curve(0).inverse().into(),
    ];
    let boundary: Wire = curves
        .into_iter()
        .enumerate()
        .map(|(i, c)| Edge::new(&corners[i], &corners[(i + 1) % 4], c))
        .collect();
    vec![Face::new(vec![boundary], surface.into())].into()
}

fn rational_cylinder_patch() -> Shell {
    let w = 0.5_f64.sqrt();
    let rows = [(3., 0., 1.), (3. * w, 3. * w, w), (0., 3., 1.)]
        .into_iter()
        .map(|(x, y, w)| vec![Vector4::new(x, y, 0., w), Vector4::new(x, y, 4. * w, w)])
        .collect();
    nurbs_patch(NurbsSurface::new(BSplineSurface::new(
        (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
        rows,
    )))
}

#[test]
fn thickened_exact_rational_cylinder_patch() {
    check(
        &rational_cylinder_patch(),
        PI / 4. * (3.2_f64.powi(2) - 9.) * 4.,
        "rational cylinder patch",
    );
}

#[test]
fn distances_and_placement_preserve_exact_normal_thickness() {
    use truck_shapeops::local::try_thicken_between;
    let placement = Matrix4::from_translation(Vector3::new(13., -7., 23.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for original in [
        cylinder_patch(),
        rational_cylinder_patch(),
        sphere_cap(false),
        sphere_cap(true),
    ] {
        let spherical = matches!(
            original[0].surface().elementary(),
            Some((Elementary::Sphere { .. }, _))
        );
        for reversed in [false, true] {
            let shell: Shell = original
                .iter()
                .map(|f| if reversed { f.inverse() } else { f.clone() })
                .collect();
            let shell = builder::transformed(&shell, placement);
            for (lower, upper) in [(-0.2, 0.), (-0.1, 0.1), (0.1, 0.3)] {
                let solid = try_thicken_between(&shell, lower, upper).unwrap();
                let (a, b) = if reversed {
                    (3. - upper, 3. - lower)
                } else {
                    (3. + lower, 3. + upper)
                };
                let expected = if spherical {
                    PI * (b.powi(3) - a.powi(3)) / 3.
                } else {
                    PI * (b.powi(2) - a.powi(2))
                };
                assert!(solid.is_geometric_consistent());
                let faces: Vec<_> = solid.face_iter().collect();
                for (i, source) in shell.iter().enumerate() {
                    let raw = source.surface();
                    let sign = if source.orientation() { 1. } else { -1. };
                    let (u, v) = raw.try_range_tuple();
                    let (u, v) = (u.unwrap(), v.unwrap());
                    let (u, v) = ((u.0 + u.1) / 2., (v.0 + v.1) / 2.);
                    for (j, d) in [(i, lower), (faces.len() - shell.len() + i, upper)] {
                        let expected = raw.subs(u, v) + raw.normal(u, v) * (sign * d);
                        assert!(faces[j].surface().subs(u, v).distance(expected) < 1e-9);
                    }
                }
                assert_solid(&solid, expected, &[0], 0.001);
            }
        }
    }
}

#[test]
fn closed_cylindrical_seam_has_two_free_boundary_loops() {
    let v = builder::vertex(Point3::new(3., 0., 0.));
    let circle: Wire = builder::rsweep(&v, Point3::origin(), Vector3::unit_z(), Rad(7.), 4);
    let shell: Shell = builder::tsweep(&circle, Vector3::unit_z() * 4.);
    let solid = try_thicken(&shell, 0.2).unwrap();
    assert!(solid.is_geometric_consistent());
    assert_solid(&solid, PI * (3.2_f64.powi(2) - 9.) * 4., &[1], 0.001);
}

#[test]
fn unsupported_nurbs_and_invalid_inputs_are_diagnostic() {
    use truck_shapeops::local::try_thicken_between;
    let rows = [(0., 0.), (1., 0.), (2., 1.)]
        .into_iter()
        .map(|(x, z)| vec![Vector4::new(x, 0., z, 1.), Vector4::new(x, 2., z, 1.)])
        .collect();
    let shell = nurbs_patch(NurbsSurface::new(BSplineSurface::new(
        (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
        rows,
    )));
    assert!(shell.is_geometric_consistent());
    assert_eq!(
        try_thicken(&shell, 0.2).unwrap_err().code,
        Code::UnsupportedGeometry
    );
    for (a, b) in [(0., 0.), (1., -1.), (f64::NAN, 0.2), (-0.2, f64::INFINITY)] {
        assert_eq!(
            try_thicken_between(&cylinder_patch(), a, b)
                .unwrap_err()
                .code,
            Code::InvalidParameter
        );
    }
    assert_eq!(
        try_thicken(&Shell::new(), 0.2).unwrap_err().code,
        Code::EmptySelection
    );
    let sphere = common::modeling::sphere(Point3::origin(), 3.);
    assert_eq!(
        try_thicken(&sphere.boundaries()[0], 0.2).unwrap_err().code,
        Code::InvalidInputTopology
    );
}
