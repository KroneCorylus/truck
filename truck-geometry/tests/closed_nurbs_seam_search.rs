//! Parameter search beside the seam of closed ruled NURBS surfaces.
use truck_geometry::prelude::*;

const HEIGHT: f64 = 7.;

/// A circle of radius 3 as a rational quadratic with four double knots.
fn circle() -> NurbsCurve<Vector4> {
    let corners = [(1., 0.), (1., 1.), (0., 1.), (-1., 1.), (-1., 0.)];
    let mirrored = [(-1., -1.), (0., -1.), (1., -1.), (1., 0.)];
    let points = corners
        .iter()
        .chain(&mirrored)
        .enumerate()
        .map(|(i, &(x, y))| {
            let weight = if i % 2 == 0 { 1. } else { 0.5_f64.sqrt() };
            Vector4::new(3. * x * weight, 3. * y * weight, 0., weight)
        });
    let knots = vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.];
    NurbsCurve::new(BSplineCurve::new(KnotVec::from(knots), points.collect()))
}

/// An oval of four cubic arcs with one tangent where they meet.
fn oval() -> NurbsCurve<Vector4> {
    let (a, b, c) = (4.5, 3.5, 0.6);
    let quarter = [(a, 0.), (a, c * b), (c * a, b)];
    let turns = [
        (1., 1., false),
        (-1., 1., true),
        (-1., -1., false),
        (1., -1., true),
    ];
    let mut points: Vec<_> = turns
        .into_iter()
        .flat_map(|(x, y, back)| {
            let mut arc = quarter;
            if back {
                arc = [(0., b), (c * a, b), (a, c * b)];
            }
            arc.map(|(px, py)| Vector4::new(x * px, y * py, 0., 1.))
        })
        .collect();
    points.push(points[0]);
    let knots = [0, 1, 2, 3, 4].map(|i| vec![i as f64 / 4.; if i % 4 == 0 { 4 } else { 3 }]);
    NurbsCurve::new(BSplineCurve::new(KnotVec::from(knots.concat()), points))
}

fn extruded(curve: &NurbsCurve<Vector4>) -> NurbsSurface<Vector4> {
    let lifted = curve.transformed(Matrix4::from_translation(HEIGHT * Vector3::unit_z()));
    let [base, lifted] = [curve, &lifted].map(|curve| curve.non_rationalized().clone());
    NurbsSurface::new(BSplineSurface::homotopy(base, lifted))
}

/// The same surface with its parameters in either order, moved off the coordinate planes.
fn surfaces(curve: &NurbsCurve<Vector4>) -> [NurbsSurface<Vector4>; 2] {
    let turn = Matrix4::from_translation(Vector3::new(5., -2., 9.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7));
    let surface = extruded(curve);
    let mut swapped = surface.clone();
    swapped.swap_axes();
    [surface, swapped.transformed(turn)]
}

fn inside(surface: &NurbsSurface<Vector4>, (u, v): (f64, f64)) -> bool {
    let ((u0, u1), (v0, v1)) = surface.range_tuple();
    let near = |t: f64, a: f64, b: f64| (a - TOLERANCE..=b + TOLERANCE).contains(&t);
    near(u, u0, u1) && near(v, v0, v1)
}

/// Parameters beside the seam and elsewhere, as fractions around the surface and along it.
fn stations() -> impl Iterator<Item = (f64, f64)> {
    let around = [
        1e-6,
        1e-4,
        0.003,
        0.02,
        0.4,
        0.98,
        0.997,
        1. - 1e-4,
        1. - 1e-6,
    ];
    around
        .into_iter()
        .flat_map(|a| [0., 0.3, 1.].map(|b| (a, b)))
}

#[test]
fn unhinted_search_beside_the_seam_stays_in_the_domain() {
    for curve in [circle(), oval()] {
        for (i, surface) in surfaces(&curve).iter().enumerate() {
            for (a, b) in stations() {
                let (u, v) = if i == 0 { (a, b) } else { (b, a) };
                let p = surface.subs(u, v);
                let found = surface.search_parameter(p, None, 100).unwrap();
                assert!(inside(surface, found), "{i} {u} {v}: {found:?}");
                assert_near!(surface.subs(found.0, found.1), p);
                // Off the surface there is nothing to find, from either side of the seam.
                for offset in [-1e-3, 1e-3] {
                    let q = p + surface.normal(u, v) * offset;
                    assert_eq!(surface.search_parameter(q, None, 100), None);
                }
            }
        }
    }
}

#[test]
fn hinted_search_starts_from_its_hint_alone() {
    for surface in surfaces(&oval()) {
        for (u, v) in stations() {
            let p = surface.subs(u, v);
            for hint in [(0., 0.), (1., 1.), (0.5, 0.5), (u, v)] {
                assert_eq!(
                    surface.search_parameter(p, hint, 100),
                    algo::surface::search_parameter(&surface, p, hint, 100)
                );
            }
        }
    }
}

/// A point beyond the ends of a surface, or in the gap of one that is not closed, may be found on
/// its continuation but never inside its domain.
#[test]
fn points_outside_the_domain_are_not_found_inside() {
    for curve in [circle(), oval()] {
        let closed = extruded(&curve);
        let beyond = [-0.5, HEIGHT + 0.5].map(|z| stations().map(move |(a, _)| (a, z)));
        for (a, z) in beyond.into_iter().flatten() {
            let p = closed.subs(a, 0.) + z * Vector3::unit_z();
            let found = closed.search_parameter(p, None, 100);
            assert!(
                !found.is_some_and(|found| inside(&closed, found)),
                "{a} {z}"
            );
        }
        let mut open = curve.clone();
        let gap = open.cut(0.8);
        let (open, gap) = (extruded(&open), extruded(&gap));
        for a in [0.01, 0.1, 0.5, 0.9, 0.99] {
            let ((u0, u1), _) = gap.range_tuple();
            let p = gap.subs(u0 + a * (u1 - u0), 0.4);
            let found = open.search_parameter(p, None, 100);
            assert!(
                !found.is_some_and(|found| inside(&open, found)),
                "{a}: {found:?}"
            );
        }
    }
}
