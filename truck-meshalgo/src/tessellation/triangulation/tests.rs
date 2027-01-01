use super::*;
use proptest::prelude::*;

#[test]
fn nonperiodic_closed_profile_boundaries_keep_their_parameter_branch() {
    use truck_geometry::prelude::*;
    let cubic = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(3),
        vec![
            Vector4::new(0., 0., 0., 1.),
            Vector4::new(0., 10., 0., 1.),
            Vector4::new(10., 0., 0., 1.),
            Vector4::new(0., 0., 0., 1.),
        ],
    ));
    let quartic = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(4),
        vec![
            Vector4::new(0., 0., 0., 1.),
            Vector4::new(0., -10., 0., 1.),
            Vector4::new(50., 50., 0., 1.),
            Vector4::new(-10., 0., 0., 1.),
            Vector4::new(0., 0., 0., 1.),
        ],
    ));
    let ellipse: NurbsCurve<Vector4> = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), (0., std::f64::consts::TAU)),
        Matrix4::from_nonuniform_scale(10., 5., 1.),
    )
    .to_same_geometry();
    for curve in [cubic, quartic, ellipse] {
        for matrix in [
            Matrix4::identity(),
            Matrix4::from_translation(Vector3::new(2., -3., 5.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                * Matrix4::from_nonuniform_scale(0.1, 0.2, 0.15),
        ] {
            let reference = Processor::with_transform(
                ExtrudedCurve::by_extrusion(curve.clone(), Vector3::new(2., -1., 10.)),
                matrix,
            );
            assert_eq!(reference.u_period(), None);
            let (ur, _) = reference.range_tuple();
            let mid = (ur.0 + ur.1) / 2.;
            for (a, b) in [(ur.0, mid), (mid, ur.1)] {
                let corners = [
                    Point2::new(a, 0.),
                    Point2::new(b, 0.),
                    Point2::new(b, 1.),
                    Point2::new(a, 1.),
                ];
                let wire: Vec<PolylineCurve> = (0..4)
                    .map(|i| {
                        let line = Line(corners[i], corners[(i + 1) % 4]);
                        (0..=64)
                            .map(|j| {
                                let uv = line.subs(j as f64 / 64.);
                                reference.subs(uv.x, uv.y)
                            })
                            .collect()
                    })
                    .collect();
                for reversed in [false, true] {
                    for start in 0..4 {
                        let mut surface = reference.clone();
                        let mut wire = wire.clone();
                        wire.rotate_left(start);
                        if reversed {
                            surface.invert();
                            wire.reverse();
                            wire.iter_mut().for_each(|p| p.0.reverse());
                        }
                        let points: Vec<_> = wire
                            .iter()
                            .flat_map(|poly| poly.iter().take(poly.len() - 1))
                            .copied()
                            .collect();
                        let piece = PolyBoundaryPiece::try_new(
                            &surface,
                            wire.into_iter(),
                            by_search_parameter,
                        )
                        .unwrap();
                        assert_eq!(piece.0.len(), points.len() + 1);
                        let axis = usize::from(reversed);
                        for (actual, expected) in
                            piece.0.iter().zip(points.iter().chain(points.first()))
                        {
                            assert_eq!(actual.point, *expected);
                            assert!(surface.subs(actual.x, actual.y).distance(*expected) < 1e-7);
                            assert!(
                                actual.uv[axis] >= a - 1e-7 && actual.uv[axis] <= b + 1e-7,
                                "start={start} reversed={reversed} uv={:?} range={a}..{b}",
                                actual.uv
                            );
                        }
                        let area: f64 = piece
                            .0
                            .windows(2)
                            .map(|p| p[0].x * p[1].y - p[1].x * p[0].y)
                            .sum::<f64>()
                            / 2.;
                        assert!((area - (b - a)).abs() < 1e-7, "{area}");
                        assert_eq!(loop_orientation(&piece.0), Some(true));
                    }
                }
            }
        }
    }
}

#[test]
fn polar_ellipsoid_boundaries_keep_the_large_angular_sector() {
    use std::f64::consts::{FRAC_PI_2, PI};
    use truck_geometry::prelude::*;
    let meridian = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), (0., FRAC_PI_2)),
        Matrix4::from_cols(
            Vector4::new(1.5, 0., 0., 0.),
            Vector4::new(0., 0., 1., 0.),
            Vector4::new(0., -1., 0., 0.),
            Vector4::unit_w(),
        ),
    );
    let reference = Processor::<_, Matrix4>::new(RevolutedCurve::by_revolution(
        meridian,
        Point3::origin(),
        Vector3::unit_z(),
    ))
    .inverse();
    let angle = 1.5 * PI;
    let lines = [
        Line(Point2::new(0., 0.), Point2::new(angle, 0.)),
        Line(Point2::new(angle, 0.), Point2::new(angle, FRAC_PI_2)),
        Line(Point2::new(0., FRAC_PI_2), Point2::new(0., 0.)),
    ];
    let wire: Vec<PolylineCurve> = lines
        .iter()
        .map(|line| {
            (0..=64)
                .map(|i| {
                    let p = line.subs(i as f64 / 64.);
                    reference.subs(p.x, p.y)
                })
                .collect()
        })
        .collect();
    for reversed in [false, true] {
        for start in 0..3 {
            let mut surface = reference;
            let mut wire = wire.clone();
            wire.rotate_left(start);
            if reversed {
                surface.invert();
                wire.reverse();
                for edge in &mut wire {
                    edge.0.reverse();
                }
            }
            let piece = PolyBoundaryPiece::try_new(&surface, wire.into_iter(), by_search_parameter)
                .unwrap();
            let boundary = PolyBoundary::new(vec![piece], &surface, 0.001).unwrap();
            let bounds: BoundingBox<Point2> =
                boundary.loops.iter().flatten().map(|p| p.uv).collect();
            let span = bounds.max() - bounds.min();
            let (major, minor) = if reversed {
                (span.y, span.x)
            } else {
                (span.x, span.y)
            };
            assert!(
                (major - angle).abs() < 1e-8,
                "start={start} reversed={reversed} bounds={bounds:?}"
            );
            assert!(
                (minor - FRAC_PI_2).abs() < 1e-8,
                "start={start} reversed={reversed} bounds={bounds:?}"
            );
            assert_eq!(boundary.loops.len(), 1);
            assert_eq!(loop_orientation(&boundary.loops[0]), Some(true));
        }
    }
}

#[test]
fn polar_cap_meshes_close_the_periodic_seam_at_the_boundary_start() {
    use crate::analyzers::Topology;
    use crate::filters::*;
    use std::f64::consts::{PI, TAU};
    use truck_geometry::prelude::*;
    let reference = Processor::with_transform(
        Sphere::new(Point3::origin(), 1.),
        Matrix4::from_nonuniform_scale(1.5, 1.5, 1.),
    );
    for north in [true, false] {
        for reversed in [false, true] {
            for start in [0., 0.37, 2.1] {
                let latitude = if north { 0.7 } else { PI - 0.7 };
                let samples: Vec<_> = (0..=64)
                    .map(|i| {
                        let angle = start + if north { 1. } else { -1. } * TAU * i as f64 / 64.;
                        reference.subs(latitude, angle)
                    })
                    .collect();
                let mut wire = PolylineCurve(samples.clone());
                let surface = if reversed {
                    wire.0.reverse();
                    reference.inverse()
                } else {
                    reference
                };
                let piece = PolyBoundaryPiece::try_new(
                    &surface,
                    std::iter::once(wire),
                    by_search_parameter,
                )
                .unwrap();
                let boundary = PolyBoundary::new(vec![piece], &surface, 0.005).unwrap();
                let mut mesh = trimming_tessellation(&surface, &boundary, 0.005).unwrap();
                assert!(consistent_winding(&mesh));
                mesh.put_together_same_attrs(TOLERANCE)
                    .remove_degenerate_faces()
                    .remove_unused_attrs();
                let boundaries = mesh.extract_boundaries();
                assert_eq!(
                    boundaries.len(),
                    1,
                    "north={north} reversed={reversed} start={start}"
                );
                assert_eq!(
                    boundaries[0].len(),
                    64,
                    "north={north} reversed={reversed} start={start}"
                );
                for &i in &boundaries[0] {
                    assert!(samples.iter().any(|p| p.near(&mesh.positions()[i])));
                }
                let z = latitude.cos();
                for p in mesh.positions() {
                    assert!(if north {
                        p.z >= z - 1e-8
                    } else {
                        p.z <= z + 1e-8
                    });
                }
            }
        }
    }
}

#[test]
fn polar_cap_meridians_keep_the_shared_boundary_samples() {
    use crate::analyzers::Topology;
    use crate::filters::*;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    use truck_geometry::prelude::*;
    let reference = Processor::with_transform(
        Sphere::new(Point3::origin(), 1.),
        Matrix4::from_nonuniform_scale(1.5, 1.5, 1.),
    );
    let corners = [
        Point2::new(FRAC_PI_2, 0.),
        Point2::new(FRAC_PI_2, 1.5 * PI),
        Point2::new(0.2, 1.5 * PI),
        Point2::new(0.2, TAU),
        Point2::new(FRAC_PI_2, TAU),
    ];
    let wire: Vec<PolylineCurve> = corners
        .windows(2)
        .map(|ends| {
            let line = Line(ends[0], ends[1]);
            (0..=64)
                .map(|i| {
                    let p = line.subs(i as f64 / 64.);
                    reference.subs(p.x, p.y)
                })
                .collect()
        })
        .collect();
    for reversed in [false, true] {
        for start in 0..4 {
            let mut wire = wire.clone();
            wire.rotate_left(start);
            let surface = if reversed {
                wire.reverse();
                for curve in &mut wire {
                    curve.0.reverse();
                }
                reference.inverse()
            } else {
                reference
            };
            let samples: Vec<_> = wire
                .iter()
                .flat_map(|curve| curve.iter().copied().take(curve.len() - 1))
                .collect();
            let piece = PolyBoundaryPiece::try_new(&surface, wire.into_iter(), by_search_parameter)
                .unwrap();
            let boundary = PolyBoundary::new(vec![piece], &surface, 0.005).unwrap();
            let mut mesh = trimming_tessellation(&surface, &boundary, 0.005).unwrap();
            assert!(consistent_winding(&mesh));
            mesh.put_together_same_attrs(TOLERANCE)
                .remove_degenerate_faces()
                .remove_unused_attrs();
            let outlines = mesh.extract_boundaries();
            assert_eq!(outlines.len(), 1, "start={start} reversed={reversed}");
            assert_eq!(
                outlines[0].len(),
                samples.len(),
                "start={start} reversed={reversed}"
            );
            for &i in &outlines[0] {
                assert!(samples.iter().any(|p| p.near(&mesh.positions()[i])));
            }
        }
    }
}

#[test]
fn polar_cap_seams_preserve_fitted_trim_positions() {
    use crate::analyzers::Topology;
    use crate::filters::*;
    use std::f64::consts::{PI, TAU};
    use truck_geometry::prelude::*;
    for north in [true, false] {
        for reversed in [false, true] {
            for start in [0., 0.37, 2.1] {
                let reference = Processor::with_transform(
                    Sphere::new(Point3::origin(), 1.),
                    Matrix4::from_translation(Vector3::new(1., -2., 3.))
                        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                        * Matrix4::from_nonuniform_scale(1.5, 1.5, 1.),
                );
                let latitude = if north { 0.7 } else { PI - 0.7 };
                let samples: Vec<_> = (0..=64)
                    .map(|i| {
                        let angle = start + if north { 1. } else { -1. } * TAU * i as f64 / 64.;
                        reference.subs(latitude, angle)
                            + reference.normal(latitude, angle) * (8e-6 + 2e-6 * (3. * angle).cos())
                    })
                    .collect();
                let mut wire = PolylineCurve(samples.clone());
                let surface = if reversed {
                    wire.0.reverse();
                    reference.inverse()
                } else {
                    reference
                };
                let piece = PolyBoundaryPiece::try_new(
                    &surface,
                    std::iter::once(wire),
                    by_search_nearest_parameter,
                )
                .unwrap();
                let boundary = PolyBoundary::new(vec![piece], &surface, 0.005).unwrap();
                let mut mesh = trimming_tessellation(&surface, &boundary, 0.005).unwrap();
                assert!(consistent_winding(&mesh));
                mesh.put_together_same_attrs(TOLERANCE)
                    .remove_degenerate_faces()
                    .remove_unused_attrs();
                let outlines = mesh.extract_boundaries();
                assert_eq!(
                    outlines.len(),
                    1,
                    "north={north} reversed={reversed} start={start}"
                );
                assert_eq!(
                    outlines[0].len(),
                    64,
                    "north={north} reversed={reversed} start={start}"
                );
                for &i in &outlines[0] {
                    assert!(samples
                        .iter()
                        .any(|p| p.distance(mesh.positions()[i]) < 1e-12));
                }
            }
        }
    }
}

#[test]
fn thin_planar_faces_keep_all_nonzero_triangles() {
    let plane = truck_geometry::prelude::Plane::new(
        Point3::origin(),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    );
    for (width, height) in [(2e-7, 1.0), (2e-7, 2e-7)] {
        let boundary = PolyBoundary::from_loops(vec![rectangle(0.0, 0.0, width, height)]);
        let mesh = trimming_tessellation(&plane, &boundary, 0.001).unwrap();
        let area: f64 = mesh
            .faces()
            .triangle_iter()
            .map(|tri| {
                let [a, b, c] = [0, 1, 2].map(|i| mesh.positions()[tri[i].pos]);
                (b - a).cross(c - a).magnitude() / 2.0
            })
            .sum();
        assert!(
            (area - width * height).abs() <= width * height * 1e-9,
            "{area}"
        );
    }
}

#[test]
#[cfg(not(target_arch = "wasm32"))]
fn one_worker_and_parallel_tessellation_are_identical() {
    use truck_modeling::{builder, primitive, Face, Solid};
    let circle = builder::rsweep(
        &builder::vertex(Point3::new(1.0, 0.0, 0.0)),
        Point3::origin(),
        Vector3::unit_z(),
        Rad(std::f64::consts::TAU),
        2,
    );
    let face: Face = builder::try_attach_plane(vec![circle]).unwrap();
    let cylinder: Solid = builder::tsweep(&face, Vector3::unit_z() * 2.0);
    let cube: Solid = primitive::cuboid(BoundingBox::from_iter([
        Point3::origin(),
        Point3::new(2.0, 2.0, 2.0),
    ]));
    let serial = rayon::ThreadPoolBuilder::new()
        .num_threads(1)
        .build()
        .unwrap();
    let parallel = rayon::ThreadPoolBuilder::new()
        .num_threads(4)
        .build()
        .unwrap();
    for solid in [cube, cylinder] {
        for tol in [0.1, 0.01, 0.001] {
            let run = || solid.triangulation(tol).to_polygon();
            assert_eq!(serial.install(run), parallel.install(run));
        }
    }
}

fn polygon(points: &[[f64; 2]]) -> Vec<SurfacePoint> {
    points
        .iter()
        .map(|&[x, y]| (Point2::new(x, y), Point3::new(x, y, 0.0)).into())
        .collect()
}

fn rectangle(x: f64, y: f64, width: f64, height: f64) -> Vec<SurfacePoint> {
    polygon(&[
        [x, y],
        [x + width, y],
        [x + width, y + height],
        [x, y + height],
    ])
}

fn without_culling(boundary: &PolyBoundary) -> PolyBoundary {
    let mut unculled = boundary.clone();
    let everywhere = BoundingBox::from_iter([
        Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        Point2::new(f64::INFINITY, f64::INFINITY),
    ]);
    unculled.bounds.fill(everywhere);
    unculled
}

#[test]
fn holes_islands_disconnected_and_concave_loops() {
    let mut hole = rectangle(1.0, 1.0, 4.0, 4.0);
    hole.reverse();
    let boundary = PolyBoundary::from_loops(vec![
        rectangle(0.0, 0.0, 6.0, 6.0),
        hole,
        rectangle(2.0, 2.0, 1.0, 1.0),
        polygon(&[
            [8.0, 0.0],
            [11.0, 0.0],
            [11.0, 1.0],
            [9.0, 1.0],
            [9.0, 3.0],
            [8.0, 3.0],
        ]),
    ]);
    for (point, expected) in [
        ([0.5, 0.5], true),
        ([1.5, 1.5], false),
        ([2.5, 2.5], true),
        ([7.0, 0.5], false),
        ([8.5, 2.0], true),
        ([10.0, 2.0], false),
    ] {
        assert_eq!(boundary.include(Point2::from(point)), expected);
    }
    let unculled = without_culling(&boundary);
    for x in -10..130 {
        for y in -10..80 {
            let point = Point2::new(x as f64 / 10.0, y as f64 / 10.0);
            assert_eq!(
                boundary.include(point),
                unculled.include(point),
                "{point:?}"
            );
        }
    }
}

#[test]
fn culling_preserves_near_boundary_rejection() {
    let mut hole = rectangle(1.0, 1.0, 2.0, 2.0);
    hole.reverse();
    let boundary = PolyBoundary::from_loops(vec![rectangle(0.0, 0.0, 4.0, 4.0), hole]);
    let unculled = without_culling(&boundary);
    for points in &boundary.loops {
        for (a, b) in points.iter().circular_tuple_windows() {
            let normal = Vector2::new(b.y - a.y, a.x - b.x).normalize();
            for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
                for distance in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0] {
                    let point = a.uv + (b.uv - a.uv) * t + normal * distance * TOLERANCE;
                    assert_eq!(
                        boundary.include(point),
                        unculled.include(point),
                        "{point:?}"
                    );
                }
            }
        }
    }
}

proptest! {
    #[test]
    fn culling_matches_full_winding_scan(
        loops in prop::collection::vec(
            (prop::collection::vec((-20.0..20.0, -20.0..20.0), 3..24), any::<bool>()), 0..16),
        x in -30.0..30.0,
        y in -30.0..30.0,
    ) {
        let loops = loops.into_iter().map(|(points, reversed)| {
            let mut points = polygon(&points.into_iter().map(|(x, y)| [x, y]).collect::<Vec<_>>());
            if reversed {
                points.reverse();
            }
            points
        }).collect();
        let boundary = PolyBoundary::from_loops(loops);
        let point = Point2::new(x, y);
        prop_assert_eq!(boundary.include(point), without_culling(&boundary).include(point));
    }
}

#[test]
fn fitted_edge_endpoints_use_shared_topology_vertices() {
    use crate::analyzers::Topology;
    use crate::filters::OptimizingFilter;
    use truck_modeling::{primitive, Curve, Matrix4, Solid};
    let solid: Solid = primitive::cuboid(BoundingBox::from_iter([
        Point3::origin(),
        Point3::new(2.0, 3.0, 4.0),
    ]));
    let solid = solid.mapped(
        |p| *p,
        |c: &Curve| c.transformed(Matrix4::from_translation((c.back() - c.front()) * 1e-7)),
        Clone::clone,
    );
    for compressed in [false, true] {
        let mut mesh = if compressed {
            solid.compress().robust_triangulation(0.001).to_polygon()
        } else {
            solid.robust_triangulation(0.001).to_polygon()
        };
        mesh.put_together_same_attrs(1e-9).remove_degenerate_faces();
        assert_eq!(mesh.shell_condition(), shell::ShellCondition::Closed);
    }
}

#[test]
fn normal_orientation_preserves_ambiguous_meridian_facets_and_flips_reliable_ones() {
    let positions = vec![
        Point3::new(1.8011179551484724, 2.8000098658731867, 3.124827034989286e-6),
        Point3::new(1.8022358753627803, 2.800019731438082, 1.2499210494482105e-5),
        Point3::new(1.8, 2.8000000000000003, -5.551115123125783e-16),
    ];
    let normals = vec![
        Vector3::new(
            0.005589775742362419,
            4.932936593385396e-5,
            -0.9999843758648252,
        ),
        Vector3::new(
            0.011179376813901243,
            9.8657190410345e-5,
            -0.9999375039475277,
        ),
        Vector3::new(0., 0., -1.),
    ];
    let triangle = [0, 1, 2].map(|pos| StandardVertex {
        pos,
        uv: None,
        nor: Some(pos),
    });
    let check = |positions, normals, expected| {
        let mut mesh = PolygonMesh::new(
            StandardAttributes {
                positions,
                normals,
                ..Default::default()
            },
            Faces::from_iter([triangle]),
        );
        orient_to_normals(&mut mesh);
        let face = mesh.faces().triangle_iter().next().unwrap();
        assert_eq!([face[0].pos, face[1].pos, face[2].pos], expected);
    };
    check(positions, normals, [0, 1, 2]);
    for height in [0.0001, 0.1] {
        check(
            vec![
                Point3::origin(),
                Point3::new(1., 0., 0.),
                Point3::new(0.5, height, 0.),
            ],
            vec![-Vector3::unit_z(); 3],
            [2, 1, 0],
        );
    }
}

#[test]
fn refinement_uses_shared_pole_positions() {
    check_pole_refinement(0.);
    check_pole_refinement(1.8e-10);
}

fn check_pole_refinement(pole_roundoff: f64) {
    use std::f64::consts::PI;
    use truck_geometry::prelude::*;
    let surface = Processor::with_transform(
        RevolutedCurve::by_revolution(
            Line(
                Point3::new(0., 0., -200.0000000001819),
                Point3::new(201.000001, 0., 1.000001),
            ),
            Point3::origin(),
            Vector3::unit_z(),
        ),
        Matrix4::from_translation(Vector3::new(0., 0., -50.)),
    )
    .inverse();
    let tol = 0.01;
    let top = 200. / 201.000001;
    let divisions = surface
        .parameter_division(((0., 1.5 * PI), (0., top)), tol)
        .0;
    let pole = Point3::new(0., 0., -250.);
    let mut points: Vec<SurfacePoint> = divisions
        .iter()
        .map(|angle| (Point2::new(*angle, 0.), pole).into())
        .collect();
    points.last_mut().unwrap().point.z -= pole_roundoff;
    points.extend(
        divisions
            .iter()
            .rev()
            .map(|angle| SurfacePoint::from((Point2::new(*angle, top), surface.subs(*angle, top)))),
    );
    let boundary = PolyBoundary::from_loops(vec![points]);
    let mesh = trimming_tessellation(&surface, &boundary, tol).unwrap();
    assert!(
        mesh.positions().len() <= 2 * divisions.len(),
        "{} vertices for {} angular divisions",
        mesh.positions().len(),
        divisions.len(),
    );
    for (point, uv) in mesh.positions().iter().zip(mesh.uv_coords()) {
        assert!(point.distance(surface.subs(uv.x, uv.y)) < 1e-8);
        if uv.y == 0. {
            assert!(point.distance(pole) <= 1.81e-10);
        }
    }
    use crate::analyzers::WithPointCloud;
    let mut samples = Vec::new();
    for tri in mesh.tri_faces() {
        for (u, v) in [(0.25, 0.25), (0.5, 0.25), (0.25, 0.5)] {
            let [p, q, r] = tri.map(|v| mesh.uv_coords()[v.uv.unwrap()]);
            let uv = p + u * (q - p) + v * (r - p);
            samples.push(surface.subs(uv.x, uv.y));
        }
    }
    for angle in divisions.windows(2).map(|pair| (pair[0] + pair[1]) / 2.) {
        for i in 0..=32 {
            samples.push(surface.subs(angle, top * i as f64 / 32.));
        }
    }
    assert!(mesh.neighborhood_include(&samples, tol));
}

#[test]
fn twisted_bilinear_patch_is_refined_within_tolerance() {
    use crate::analyzers::WithPointCloud;
    use truck_geometry::prelude::*;
    let surface = BSplineSurface::new(
        (KnotVec::bezier_knot(1), KnotVec::bezier_knot(1)),
        vec![
            vec![Point3::new(0., 0., 0.), Point3::new(0., 1., 0.)],
            vec![Point3::new(1., 0., 0.), Point3::new(1., 1., 1.)],
        ],
    );
    let tol = 0.01;
    let points = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
        .map(|(u, v)| SurfacePoint::from((Point2::new(u, v), surface.subs(u, v))));
    let boundary = PolyBoundary::from_loops(vec![points.to_vec()]);
    let mesh = trimming_tessellation(&surface, &boundary, tol).unwrap();
    let samples: Vec<_> = (0..=16)
        .flat_map(|i| (0..=16).map(move |j| (i as f64 / 16., j as f64 / 16.)))
        .map(|(u, v)| surface.subs(u, v))
        .collect();
    assert!(mesh.neighborhood_include(&samples, tol));
}

#[test]
fn division_metric_preserves_anisotropic_parabolic_geometry() {
    use crate::analyzers::Topology;
    use truck_geometry::prelude::*;
    let tol = 0.001;
    for length in [10000., 1., 0.001] {
        for (shift, span) in [(0., 1.), (7., 0.125), (-3., 32.)] {
            for (reversed, reflected) in
                [(true, false), (false, false), (false, true), (true, true)]
            {
                let mut surface = BSplineSurface::new(
                    (
                        KnotVec::from(vec![
                            shift,
                            shift,
                            shift,
                            shift + span,
                            shift + span,
                            shift + span,
                        ]),
                        KnotVec::from(vec![-2., -2., 3., 3.]),
                    ),
                    {
                        let mut controls = vec![
                            vec![Point3::new(0., 0., 0.), Point3::new(0., length, 0.)],
                            vec![Point3::new(0.5, 0., 0.), Point3::new(0.5, length, 0.)],
                            vec![Point3::new(1., 0., 1.), Point3::new(1., length, 1.)],
                        ];
                        if reflected {
                            controls.reverse();
                        }
                        controls
                    },
                );
                if reversed {
                    surface.invert();
                }
                let transform = Matrix4::from_translation(Vector3::new(2., -3., 5.))
                    * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
                let inverse = transform.invert().unwrap();
                let surface = surface.transformed(transform);
                let uv = |x: f64, y: f64| {
                    let p = Point2::new(
                        shift + span * if reflected { 1. - x } else { x },
                        -2. + 5. * y,
                    );
                    if reversed {
                        Point2::new(p.y, p.x)
                    } else {
                        p
                    }
                };
                let corners = [(0., 0.), (1., 0.), (0.8, 1.), (0.2, 1.)];
                let mut points = Vec::new();
                for i in 0..4 {
                    let (a, b) = (corners[i], corners[(i + 1) % 4]);
                    for j in 0..64 {
                        let t = j as f64 / 64.;
                        let (x, y) = (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1));
                        points.push(SurfacePoint::from((
                            uv(x, y),
                            transform.transform_point(Point3::new(x, length * y, x * x)),
                        )));
                    }
                }
                if reversed != reflected {
                    points.reverse();
                }
                let boundary = PolyBoundary::from_loops(vec![points]);
                let mesh = trimming_tessellation(&surface, &boundary, tol).unwrap();
                eprintln!(
                    "vertices length={length} shift={shift} reversed={reversed}: {}",
                    mesh.positions().len()
                );
                // A generous resource budget: sixteen times the shared boundary size.
                assert!(
                    mesh.positions().len() < 4096,
                    "length={length}: {} vertices",
                    mesh.positions().len()
                );
                assert!(consistent_winding(&mesh));
                assert_eq!(mesh.extract_boundaries().len(), 1);
                assert_eq!(mesh.extract_boundaries()[0].len(), 256);
                for p in mesh.positions() {
                    let p = inverse.transform_point(*p);
                    assert!((p.z - p.x * p.x).abs() < 1e-10);
                    assert!(p.x >= 0.2 * p.y / length - 1e-10);
                    assert!(p.x <= 1. - 0.2 * p.y / length + 1e-10);
                }
                // Intersect vertical rays with the facets in normalized XY coordinates;
                // this avoids a scale-dependent degenerate-triangle distance predicate.
                for i in 0..=16 {
                    for j in 0..=16 {
                        let y = j as f64 / 16.;
                        let x = 0.2 * y + (1. - 0.4 * y) * i as f64 / 16.;
                        assert!(mesh.tri_faces().iter().any(|tri| {
                            let p = tri.map(|v| inverse.transform_point(mesh.positions()[v.pos]));
                            let [a, b, c] = p.map(|p| Point2::new(p.x, p.y / length));
                            let d = (b - a).perp_dot(c - a);
                            let q = Point2::new(x, y) - a;
                            let u = q.perp_dot(c - a) / d;
                            let v = (b - a).perp_dot(q) / d;
                            u >= -1e-8
                                && v >= -1e-8
                                && u + v <= 1. + 1e-8
                                && (p[0].z + u * (p[1].z - p[0].z) + v * (p[2].z - p[0].z) - x * x)
                                    .abs()
                                    <= tol
                        }));
                    }
                }
                let mut projected_area = 0.;
                for tri in mesh.tri_faces() {
                    let [a, b, c] = tri.map(|v| inverse.transform_point(mesh.positions()[v.pos]));
                    projected_area += (b - a).cross(c - a).z.abs() / 2.;
                    for (s, t) in [(0.5, 0.), (0., 0.5), (0.5, 0.5), (1. / 3., 1. / 3.)] {
                        let p = a + s * (b - a) + t * (c - a);
                        let mut x = p.x;
                        // Closest point on the independent analytic parabola z=x².
                        for _ in 0..12 {
                            x -= (x - p.x + 2. * x * (x * x - p.z)) / (1. + 6. * x * x - 2. * p.z);
                        }
                        assert!(
                            Point2::new(p.x, p.z).distance(Point2::new(x, x * x)) <= tol,
                            "{p:?}"
                        );
                    }
                }
                assert!((projected_area / length - 0.8).abs() < 1e-8);
            }
        }
    }
}

/// The search for the last sample of a boundary can end beside its first one.
#[test]
fn boundaries_that_almost_close_keep_their_side() {
    use truck_geometry::prelude::Plane;
    let plane = Plane::xy();
    let square = |far: f64, size: f64, gap: f64, forward: bool| {
        let (from, to) = (far - size, far + size);
        let mut corners = [(from, from), (to, from), (to, to), (from, to)];
        if !forward {
            corners.reverse();
        }
        let last = (corners[0].0 + gap, corners[0].1 - gap);
        let points = corners.into_iter().chain([last]).map(|(u, v)| {
            let uv = Point2::new(u, v);
            SurfacePoint::from((uv, plane.subs(u, v)))
        });
        PolyBoundaryPiece(points.collect())
    };
    for far in [0., 1e6, -1e9] {
        for gap in [0., 5e-4, -5e-4] {
            let outer = |forward| square(far, 2., 0., forward);
            let hole = |forward| square(far, 1., gap, forward);
            let agree = |pieces: [PolyBoundaryPiece; 2]| trims::agree(&pieces, &plane);
            assert_eq!(agree([outer(true), hole(false)]), Some(true));
            assert_eq!(agree([outer(true), hole(true)]), Some(false));
            assert_eq!(agree([outer(false), hole(true)]), Some(false));
            assert_eq!(agree([outer(false), hole(false)]), Some(false));
        }
    }
}
