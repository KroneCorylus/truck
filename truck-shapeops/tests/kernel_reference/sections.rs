//! Analytic and trimmed intersection cases inspired by smAdvancedTest.cpp
//! and OCCT's geometry and lowalgos groups.
use super::*;
use truck_shapeops::local::try_intersect_surfaces;

fn circle(center: Point3, r: f64, normal: Vector3) -> Curve {
    let x = Vector3::unit_x() * r;
    let y = normal.cross(x);
    let matrix = Matrix4::from_cols(
        x.extend(0.),
        y.extend(0.),
        normal.extend(0.),
        center.to_homogeneous(),
    );
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), (0., TAU)),
        matrix,
    ))
}

#[test]
fn close_rim_crossings() {
    // As in my_test_cci_rim_crossings, require two solutions about 0.0033 apart.
    // Truck exposes a local solver. Seed from opposite sides of the contact.
    let a = circle(Point3::origin(), 0.122, Vector3::unit_z());
    let b = circle(Point3::new(0.13185, 0., 0.), 0.01, Vector3::unit_z());
    let [p, q] = [-1., 1.].map(|sign| {
        let (t, u) =
            algo::curve::search_intersection_parameter(&a, &b, (0.04 * sign, PI - 0.4 * sign), 50)
                .unwrap();
        let p = a.subs(t);
        assert!(p.distance(b.subs(u)) < 1e-6);
        p
    });
    assert!((0.003..0.0036).contains(&p.distance(q)));
}

fn ball(z: f64) -> Surface {
    Surface::Sphere(Processor::new(Sphere::new(Point3::new(0., 0., z), 2.)))
}

fn plane(z: f64) -> Surface {
    Surface::Plane(Plane::new(
        Point3::new(0., 0., z),
        Point3::new(1., 0., z),
        Point3::new(0., 1., z),
    ))
}

const BALL: ((f64, f64), (f64, f64)) = ((0., PI), (0., TAU));
const SQUARE: ((f64, f64), (f64, f64)) = ((-5., 5.), (-5., 5.));

fn polyline(c: &Curve) -> Vec<Point3> { c.parameter_division(c.range_tuple(), TOL / 8.).1 }

fn covers(lines: &[Vec<Point3>], p: Point3) -> bool {
    lines.iter().any(|line| {
        line.windows(2).any(|pair| {
            let (a, b) = (pair[0], pair[1]);
            let v = b - a;
            let t = ((p - a).dot(v) / v.magnitude2()).clamp(0., 1.);
            p.distance(a + v * t) < TOL
        })
    })
}

// Check both directions. A short fragment on the correct circle cannot pass.
fn circular_sections(curves: &[Curve], z: f64, radii: &[f64], angle: f64) {
    for c in curves {
        let (t0, t1) = c.range_tuple();
        assert!(t0 < t1);
        for i in 0..=32 {
            let p = c.subs(t0 + (t1 - t0) * f64::from(i) / 32.);
            assert!((p.z - z).abs() < TOL);
            assert!(
                radii.iter().any(|r| (p.x.hypot(p.y) - r).abs() < TOL),
                "{p:?}"
            );
            if angle == PI {
                assert!(p.y >= -TOL, "outside trim {p:?}");
            }
        }
    }
    let lines: Vec<_> = curves.iter().map(polyline).collect();
    for &r in radii {
        for i in 0..=64 {
            let (s, c) = (angle * f64::from(i) / 64.).sin_cos();
            let p = Point3::new(r * c, r * s, z);
            assert!(covers(&lines, p), "missing section through {p:?}");
        }
    }
}

#[test]
fn plane_sphere() {
    let curves = try_intersect_surfaces(&plane(0.75), SQUARE, &ball(0.), BALL, TOL).unwrap();
    circular_sections(&curves, 0.75, &[(4. - 0.75f64.powi(2)).sqrt()], TAU);
}

#[test]
fn trimmed_hemisphere() {
    let curves =
        try_intersect_surfaces(&ball(0.), ((0., PI), (0., PI)), &plane(0.5), SQUARE, TOL).unwrap();
    circular_sections(&curves, 0.5, &[3.75f64.sqrt()], PI);
}

#[test]
fn separated_surfaces() {
    let curves = try_intersect_surfaces(&plane(2.1), SQUARE, &ball(0.), BALL, TOL).unwrap();
    assert!(curves.is_empty());
}

#[test]
fn sphere_sphere() {
    let curves = try_intersect_surfaces(&ball(-1.), BALL, &ball(1.), BALL, TOL).unwrap();
    circular_sections(&curves, 0., &[3f64.sqrt()], TAU);
}

fn torus_section(z: f64) {
    let profile = circle(Point3::new(3., 0., 0.), 1., Vector3::unit_y());
    let torus = Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
        profile,
        Point3::origin(),
        Vector3::unit_z(),
    )));
    let curves =
        try_intersect_surfaces(&torus, ((0., TAU), (0., TAU)), &plane(z), SQUARE, TOL).unwrap();
    let d = (1. - z * z).sqrt();
    circular_sections(&curves, z, &[3. - d, 3. + d], TAU);
}

#[test]
fn torus_equator() { torus_section(0.); }
#[test]
fn torus_off_equator() { torus_section(0.6); }

#[test]
fn trimmed_nurbs_patch() {
    let knots = KnotVec::bezier_knot(2);
    // Quadratic Bezier patch (x,y,x²), restricted to the middle half in y.
    let net = [(-1., 1.), (0., -1.), (1., 1.)].map(|(x, z)| {
        [-1., 0., 1.]
            .map(|y| Point3::new(x, y, z).to_homogeneous())
            .to_vec()
    });
    let patch = Surface::NurbsSurface(NurbsSurface::new(BSplineSurface::new(
        (knots.clone(), knots),
        net.to_vec(),
    )));
    let curves =
        try_intersect_surfaces(&patch, ((0., 1.), (0.25, 0.75)), &plane(0.25), SQUARE, TOL)
            .unwrap();
    let lines: Vec<_> = curves.iter().map(polyline).collect();
    for x in [-0.5, 0.5] {
        for y in [-0.5, 0., 0.5] {
            let p = Point3::new(x, y, 0.25);
            assert!(covers(&lines, p), "missing trimmed intersection at {p:?}");
        }
    }
    for c in curves {
        let (a, b) = c.range_tuple();
        for i in 0..=16 {
            let p = c.subs(a + (b - a) * f64::from(i) / 16.);
            assert!(
                (p.x.abs() - 0.5).abs() < TOL && p.y.abs() <= 0.5 + TOL && (p.z - 0.25).abs() < TOL
            );
        }
    }
}
