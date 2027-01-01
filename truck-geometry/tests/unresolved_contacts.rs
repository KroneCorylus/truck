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

/// The lengths along the corner of a floor and a wall where the blend has a section, by every
/// evaluation of the blend and its contact curves. They have to agree.
fn sections<C, S>(blend: RbfSurface<C, S, Plane, f64>) -> Vec<f64>
where
    C: ParametricCurve3D + BoundedCurve + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>, {
    let radius = blend.radius().abs();
    let center = |v: f64| blend.edge_curve().subs(v) + Vector3::new(-radius, 0., -radius);
    let contacts = [blend.contact_curve0(), blend.contact_curve1()];
    let has_section = |v: &f64| {
        let v = *v;
        let resolved = blend.is_resolved(0.3, v);
        assert_eq!(blend.try_subs(0.3, v).is_some(), resolved);
        assert_eq!(blend.try_ders(2, 0.3, v).is_some(), resolved);
        for contact in &contacts {
            assert_eq!(contact.is_resolved(v), resolved);
            assert_eq!(contact.try_subs(v).is_some(), resolved);
            assert_eq!(contact.try_ders(2, v).is_some(), resolved);
        }
        if resolved {
            let point = blend.try_subs(0.3, v).unwrap();
            assert_eq!(point, blend.subs(0.3, v));
            assert!(point.distance(center(v)).near(&radius));
            let [on_floor, on_wall] = [0, 1].map(|i| contacts[i].try_subs(v).unwrap());
            assert_near!(on_floor, center(v) + Vector3::new(0., 0., radius));
            assert_near!(on_wall, center(v) + Vector3::new(radius, 0., 0.));
        }
        resolved
    };
    let found: Vec<f64> = (1..8).map(|i| i as f64 / 8.).filter(has_section).collect();
    let whole = found.len() == 7;
    let range = ((0., 1.), (0.125, 0.875));
    // From a start that lacks a section, a search finds nothing, or the right place.
    let places = found
        .iter()
        .flat_map(|v| found.iter().map(move |w| (*v, *w)));
    for (v, start) in places.chain(found.iter().map(|v| (*v, 0.5))) {
        let point = blend.subs(0.3, v);
        let place = blend.search_parameter(point, (0.3, start), 100);
        let on_floor = contacts[0].search_parameter(contacts[0].subs(v), start, 100);
        assert!(place.is_none_or(|(u, v)| blend.subs(u, v).near(&point)));
        assert!(on_floor.is_none_or(|t| t.near(&v)));
        if whole || v == start {
            assert!(place.is_some() && on_floor.is_some(), "{v} from {start}");
        }
    }
    let division = blend.try_parameter_division(range, 0.01);
    assert_eq!(division.is_some(), whole);
    for contact in &contacts {
        let samples = contact.try_parameter_division(range.1, 0.01);
        assert_eq!(samples.is_some(), whole);
    }
    if whole {
        assert_eq!(division, Some(blend.parameter_division(range, 0.01)));
    }
    found
}

/// The line from the origin to `back`. A broken one has no point between the parameters 0.4 and
/// 0.7, where its leader stands still.
fn straight(surfaces: [Plane; 2], back: Point3, broken: bool) -> Section {
    let front = Point3::origin();
    let stops = if broken { [0.45, 0.45] } else { [0.4, 0.7] };
    let [before, after] = stops.map(|t| front + (back - front) * t);
    let knots = KnotVec::from(vec![0., 0., 0.4, 0.7, 1., 1.]);
    let leader = BSplineCurve::new(knots, vec![front, before, after, back]);
    let [first, second] = surfaces;
    Section::new(first, second, leader)
}

#[test]
fn a_blend_has_no_section_where_its_spine_or_support_lacks_the_point() {
    let length = Point3::new(0., 4., 0.);
    let everywhere: Vec<f64> = (1..8).map(|i| i as f64 / 8.).collect();
    for broken in [false, true] {
        let spine = straight([floor(), wall()], length, broken);
        let mut expected = everywhere.clone();
        expected.retain(|v| !broken || !(0.4..0.7).contains(v));
        let blend = RbfSurface::new(spine, floor(), wall(), 1.);
        assert_eq!(sections(blend), expected);

        // From the corner, the contact of the larger ball lies where a broken floor has no points.
        let front = straight([floor(), end()], Point3::new(-2., 0., 0.), broken);
        let support = ExtrudedCurve::by_extrusion(front, Vector3::new(0., -4., 0.));
        for (radius, missing) in [(0.5, false), (1., broken)] {
            let spine = Line(Point3::origin(), length);
            let blend = RbfSurface::new(spine, support.clone(), wall(), radius);
            let expected = if missing { vec![] } else { everywhere.clone() };
            assert_eq!(sections(blend), expected);
        }
    }
}
