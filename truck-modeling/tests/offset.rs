//! `Surface::offset` on the five elementary kinds, against exact parameters.

use std::f64::consts::PI;
use truck_modeling::{errors::Error, *};

const EPS: f64 = 1e-12;

fn polygon_face(points: &[Point3]) -> Face {
    let vertices: Vec<Vertex> = points.iter().map(|p| builder::vertex(*p)).collect();
    let wire: Wire = (0..vertices.len())
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % vertices.len()]))
        .collect();
    builder::try_attach_plane(&[wire]).unwrap()
}

/// The elementary kind of `surface` and whether its normal points the canonical way.
fn kind(surface: &Surface) -> (Elementary, bool) { surface.elementary().unwrap() }

#[test]
fn plane_moves_along_its_normal() {
    let plane = Plane::new(
        Point3::new(1.0, 2.0, 3.0),
        Point3::new(2.0, 2.0, 3.0),
        Point3::new(1.0, 3.0, 4.0),
    );
    let Surface::Plane(moved) = Surface::Plane(plane).offset(0.7).unwrap() else {
        panic!()
    };
    assert!((moved.normal() - plane.normal()).magnitude() < EPS);
    assert!(((moved.origin() - plane.origin()).dot(plane.normal()) - 0.7).abs() < EPS);
    assert!((moved.origin() - plane.origin()).magnitude() - 0.7 < EPS);
}

#[test]
fn extruded_circle_changes_radius() {
    let (radius, height) = (1.5, 2.0);
    let vertex = builder::vertex(Point3::new(radius, 0.0, 0.0));
    let circle: Wire = builder::rsweep(&vertex, Point3::origin(), Vector3::unit_z(), Rad(7.0), 2);
    let disc: Face = builder::try_attach_plane(&[circle]).unwrap();
    let cylinder: Solid = builder::tsweep(&disc, Vector3::unit_z() * height);
    for face in cylinder.face_iter() {
        let Surface::Extruded(_) = face.surface() else {
            continue;
        };
        for surface in [face.surface(), face.oriented_surface()] {
            let (Elementary::Cylinder { origin, axis, .. }, outward) = kind(&surface) else {
                panic!()
            };
            let sign = if outward { 1.0 } else { -1.0 };
            for d in [0.3, -0.3] {
                let offset = surface.offset(d).unwrap();
                assert!(matches!(offset, Surface::Extruded(_)));
                let (
                    Elementary::Cylinder {
                        origin: o,
                        axis: a,
                        radius: r,
                    },
                    out,
                ) = kind(&offset)
                else {
                    panic!()
                };
                assert!((r - (radius + sign * d)).abs() < EPS, "{r}");
                assert!(
                    a.cross(axis).magnitude() < EPS && (o - origin).cross(axis).magnitude() < EPS
                );
                assert_eq!(out, outward);
            }
            assert_eq!(
                surface.offset(-sign * radius).unwrap_err(),
                Error::OffsetRadiusNotPositive
            );
        }
    }
}

/// A ring with a conical outer face, as in the elementary tests: the offset cone keeps its
/// half angle and its apex moves along the axis by `d / sin`.
#[test]
fn revolved_line_moves_a_cylinder_and_a_cone() {
    let (r0, r1, r2, z0, h) = (1.0, 2.0, 3.0, 0.5, 2.0);
    let profile = polygon_face(&[
        Point3::new(r0, 0.0, z0),
        Point3::new(r0, 0.0, z0 + h),
        Point3::new(r2, 0.0, z0 + h),
        Point3::new(r1, 0.0, z0),
    ]);
    let ring: Solid = builder::rsweep(
        &profile,
        Point3::new(0.0, 0.0, -1.0),
        Vector3::unit_z(),
        Rad(7.0),
        2,
    );
    let d = 0.25;
    for face in ring.face_iter() {
        let surface = face.oriented_surface();
        match kind(&surface) {
            (Elementary::Cylinder { radius, .. }, outward) => {
                let (Elementary::Cylinder { radius: r, .. }, _) = kind(&surface.offset(d).unwrap())
                else {
                    panic!()
                };
                let sign = if outward { 1.0 } else { -1.0 };
                assert!((r - (radius + sign * d)).abs() < EPS, "{r}");
                assert!(matches!(
                    surface.offset(-sign * (radius + 0.1)),
                    Err(Error::OffsetRadiusNotPositive)
                ));
            }
            (
                Elementary::Cone {
                    apex,
                    axis,
                    half_angle,
                },
                outward,
            ) => {
                let (
                    Elementary::Cone {
                        apex: a,
                        axis: ax,
                        half_angle: half,
                    },
                    out,
                ) = kind(&surface.offset(d).unwrap())
                else {
                    panic!()
                };
                assert!((half.0 - half_angle.0).abs() < EPS && (ax - axis).magnitude() < EPS);
                assert_eq!(out, outward);
                let sign = if outward { -1.0 } else { 1.0 };
                let expected = apex + axis * (sign * d / half_angle.0.sin());
                assert!(a.distance(expected) < EPS, "{a:?} against {expected:?}");
            }
            (Elementary::Plane(plane), _) => {
                // the flat ends are revolved lines, and stay so
                let (Elementary::Plane(moved), _) = kind(&surface.offset(d).unwrap()) else {
                    panic!()
                };
                assert!(moved.normal().cross(plane.normal()).magnitude() < EPS);
                let shift = (moved.origin() - plane.origin()).dot(plane.normal());
                assert!((shift.abs() - d).abs() < EPS, "{shift}");
            }
            other => panic!("{other:?}"),
        }
    }
}

#[test]
fn revolved_circles_give_a_sphere_and_a_torus() {
    let (center, radius) = (Point3::new(1.0, -2.0, 3.0), 2.5);
    let vertex = builder::vertex(center + Vector3::unit_y() * radius);
    let meridian: Wire = builder::rsweep(&vertex, center, Vector3::unit_x(), Rad(PI), 3);
    let shell: Shell = builder::cone(&meridian, Vector3::unit_y(), Rad(7.0), 4);
    for face in shell.iter() {
        let surface = face.oriented_surface();
        let (Elementary::Sphere { .. }, outward) = kind(&surface) else {
            panic!()
        };
        assert!(outward);
        let (
            Elementary::Sphere {
                center: c,
                radius: r,
            },
            _,
        ) = kind(&surface.offset(0.5).unwrap())
        else {
            panic!()
        };
        assert!(c.distance(center) < EPS && (r - 3.0).abs() < EPS);
        assert!(matches!(
            surface.offset(-3.0),
            Err(Error::OffsetRadiusNotPositive)
        ));
    }

    let (major, minor) = (3.0, 1.0);
    let vertex = builder::vertex(Point3::new(major + minor, 0.0, 0.0));
    let tube: Wire = builder::rsweep(
        &vertex,
        Point3::new(major, 0.0, 0.0),
        Vector3::unit_y(),
        Rad(7.0),
        2,
    );
    let torus: Shell = builder::rsweep(&tube, Point3::origin(), Vector3::unit_z(), Rad(7.0), 2);
    for face in torus.iter() {
        let surface = face.oriented_surface();
        let (Elementary::Torus { .. }, outward) = kind(&surface) else {
            panic!()
        };
        let sign = if outward { 1.0 } else { -1.0 };
        let (
            Elementary::Torus {
                major: big,
                minor: small,
                ..
            },
            _,
        ) = kind(&surface.offset(0.25).unwrap())
        else {
            panic!()
        };
        assert!((big - major).abs() < EPS && (small - (minor + sign * 0.25)).abs() < EPS);
    }
}

#[test]
fn splines_have_no_typed_offset() {
    let square = polygon_face(&[
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    ]);
    let Surface::Plane(plane) = square.surface() else {
        panic!()
    };
    let spline = Surface::BSplineSurface(BSplineSurface::from(plane));
    assert_eq!(spline.offset(0.1).unwrap_err(), Error::NoTypedOffset);
}

#[test]
fn inverted_revolution_offsets_along_the_inverted_normal() {
    for top_radius in [3.0, 4.0] {
        let generator = Curve::Line(Line(
            Point3::new(3., 0., 0.),
            Point3::new(top_radius, 0., 5.),
        ));
        let surface = Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
            generator,
            Point3::origin(),
            Vector3::unit_z(),
        )));
        for surface in [surface.clone(), surface.inverse()] {
            for distance in [-0.2, 0.2] {
                let offset = surface.offset(distance).unwrap();
                for (u, v) in [(0.2, 0.4), (0.7, 2.0)] {
                    let point = surface.subs(u, v);
                    let normal = surface.normal(u, v);
                    let expected = point + normal * distance;
                    let (s, t) = offset
                        .search_nearest_parameter(expected, None, 100)
                        .unwrap();
                    assert!(offset.subs(s, t).near(&expected));
                    assert!(offset.normal(s, t).dot(normal) > 1. - EPS);
                }
            }
        }
    }
}

#[test]
fn native_sphere_offset_preserves_chart_and_rejects_fold() {
    let center = Point3::new(4., -2., 7.);
    let base = Surface::Sphere(Processor::new(Sphere::new(center, 3.)));
    let placed = base.transformed(
        Matrix4::from_translation(Vector3::new(11., 23., -7.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7))
            * Matrix4::from_scale(2.),
    );
    for surface in [
        base.clone(),
        base.inverse(),
        placed.clone(),
        placed.inverse(),
    ] {
        for distance in [-0.4, 0.4] {
            let moved = surface.offset(distance).unwrap();
            assert!(matches!(moved, Surface::Sphere(_)));
            for (u, v) in [(0.3, 0.7), (1.2, 2.5), (2.4, 5.8)] {
                let expected = surface.subs(u, v) + distance * surface.normal(u, v);
                assert!(moved.subs(u, v).distance(expected) < EPS);
                assert!(moved.normal(u, v).dot(surface.normal(u, v)) > 1. - EPS);
            }
        }
        let (Elementary::Sphere { radius, .. }, outward) = surface.elementary().unwrap() else {
            panic!()
        };
        let inward = if outward { -radius } else { radius };
        assert_eq!(
            surface.offset(inward).unwrap_err(),
            Error::OffsetRadiusNotPositive
        );
    }
}

#[test]
fn torus_offset_rejects_axis_crossing() {
    let vertex = builder::vertex(Point3::new(4., 0., 0.));
    let meridian: Wire = builder::rsweep(
        &vertex,
        Point3::new(3., 0., 0.),
        Vector3::unit_y(),
        Rad(7.),
        2,
    );
    let shell: Shell = builder::rsweep(&meridian, Point3::origin(), Vector3::unit_z(), Rad(7.), 2);
    for face in shell.iter() {
        let original = face.oriented_surface();
        for surface in [original.clone(), original.inverse()] {
            let (_, outward) = surface.elementary().unwrap();
            let sign = if outward { 1. } else { -1. };
            for d in [2., 2.1] {
                assert_eq!(
                    surface.offset(sign * d).unwrap_err(),
                    Error::OffsetRadiusNotPositive
                );
            }
        }
    }
}

#[test]
fn analytic_revolutions_offset_under_similarities() {
    let line = Curve::Line(Line(Point3::new(2., 0., 0.), Point3::new(4., 0., 4.)));
    let cone: Surface = Processor::new(RevolutedCurve::by_revolution(
        line,
        Point3::origin(),
        Vector3::unit_z(),
    ))
    .into();
    let meridian: Wire = builder::rsweep(
        &builder::vertex(Point3::new(5., 0., 0.)),
        Point3::new(4., 0., 0.),
        Vector3::unit_y(),
        Rad(PI / 2.),
        2,
    );
    let torus: Surface = Processor::new(RevolutedCurve::by_revolution(
        meridian[0].curve(),
        Point3::origin(),
        Vector3::unit_z(),
    ))
    .into();
    for original in [cone, torus] {
        for scale in [0.5, 2.] {
            for mirror in [1., -1.] {
                let transform = Matrix4::from_translation(Vector3::new(13., -7., 23.))
                    * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                    * Matrix4::from_nonuniform_scale(scale * mirror, scale, scale);
                let surface = original.transformed(transform);
                for surface in [surface.clone(), surface.inverse()] {
                    for d in [-0.1, 0.2] {
                        let moved = surface.offset(d).unwrap();
                        let (u, v) = surface.try_range_tuple();
                        let (u, v) = (u.unwrap(), v.unwrap());
                        for a in [0.1, 0.5, 0.9] {
                            let (u, v) = (u.0 + (u.1 - u.0) * a, v.0 + (v.1 - v.0) * a);
                            assert!(
                                moved
                                    .subs(u, v)
                                    .distance(surface.subs(u, v) + surface.normal(u, v) * d)
                                    < 1e-9
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn extruded_line_offsets_exactly() {
    let surface: Surface = ExtrudedCurve::by_extrusion(
        Curve::Line(Line(Point3::new(1., 2., 3.), Point3::new(4., 2., 5.))),
        Vector3::new(0., 3., 1.),
    )
    .into();
    for surface in [surface.clone(), surface.inverse()] {
        for d in [-0.2, 0.3] {
            let moved = surface.offset(d).unwrap();
            for (u, v) in [(0., 0.), (0.3, 0.7), (1., 1.)] {
                assert!(
                    moved
                        .subs(u, v)
                        .distance(surface.subs(u, v) + surface.normal(u, v) * d)
                        < 1e-12
                );
            }
        }
    }
}

#[test]
fn trimmed_inverted_generators_retain_their_parameter_chart() {
    let curve: Wire = builder::rsweep(
        &builder::vertex(Point3::new(5., 0., 0.)),
        Point3::new(4., 0., 0.),
        Vector3::unit_y(),
        Rad(PI / 2.),
        1,
    );
    let mut generator = curve[0].curve().inverse();
    let mut tail = generator.cut(0.2);
    tail.cut(1.1);
    for surface in [
        Surface::Extruded(ExtrudedCurve::by_extrusion(
            tail.clone(),
            Vector3::unit_y() * 3.,
        )),
        Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
            tail,
            Point3::origin(),
            Vector3::unit_z(),
        ))),
    ] {
        let moved = surface.offset(0.2).unwrap();
        let (u, v) = surface.try_range_tuple();
        let (u, v) = (u.unwrap(), v.unwrap());
        for a in [0., 0.3, 0.9, 1.] {
            let (u, v) = (u.0 + (u.1 - u.0) * a, v.0 + (v.1 - v.0) * a);
            assert!(
                moved
                    .subs(u, v)
                    .distance(surface.subs(u, v) + surface.normal(u, v) * 0.2)
                    < 1e-12
            );
        }
    }
}
