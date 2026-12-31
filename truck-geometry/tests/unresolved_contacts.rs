//! Contacts of a ball that rolls between a floor and a wall, where the spine or the edge it has to
//! meet is an intersection curve without a point at some parameter.

use truck_geometry::prelude::*;

type Section = IntersectionCurve<BSplineCurve<Point3>, Plane, Plane>;

fn floor() -> Plane {
    Plane::xy()
}
fn wall() -> Plane {
    Plane::new(
        Point3::origin(),
        Point3::new(0., 1., 0.),
        Point3::new(0., 0., 1.),
    )
}
fn end() -> Plane {
    Plane::new(
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(0., 0., 1.),
    )
}

/// The curve from the origin to `back`. A broken one has no point halfway, where its leader
/// stands still.
fn section(surfaces: [Plane; 2], back: Point3, broken: bool) -> Section {
    let front = Point3::origin();
    let middle = front.midpoint(back);
    let poles = match broken {
        true => vec![front, middle, middle, middle, back],
        false => (0..5)
            .map(|i| front + (back - front) * i as f64 / 4.)
            .collect(),
    };
    let [first, second] = surfaces;
    let leader = BSplineCurve::new(KnotVec::uniform_knot(2, 3), poles);
    let section = Section::new(first, second, leader);
    assert_eq!(section.try_subs(0.5).is_none(), broken);
    section
}

/// Where the ball of radius 1 touches the edge `y = 0` of the floor. The search starts at these
/// parameters of the spine and the edge.
fn contact(broken_spine: bool, broken_edge: bool, (t, s): (f64, f64)) -> Option<Point3> {
    let spine = section([floor(), wall()], Point3::new(0., 4., 0.), broken_spine);
    let edge = section([floor(), end()], Point3::new(-2., 0., 0.), broken_edge);
    RbfSurface::new(spine, floor(), wall(), 1.)
        .search_contact_curve0_cross_point_with_adjacent_edge(t, edge, s, 100)
        .map(|(contact, ..)| contact.point)
}

#[test]
fn a_search_that_visits_a_missing_point_finds_no_contact() {
    let touch = Point3::new(-1., 0., 0.);
    for start in [(0., 0.), (0.5, 0.), (0., 0.5), (0.5, 0.5)] {
        assert_near!(contact(false, false, start).unwrap(), touch);
    }
    assert!(contact(false, true, (0., 0.5)).is_none());
    assert!(contact(true, false, (0.5, 0.)).is_none());
    // The search passes by the gap.
    assert_near!(contact(false, true, (0., 0.)).unwrap(), touch);
}
