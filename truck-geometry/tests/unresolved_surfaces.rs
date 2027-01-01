//! Surfaces made of an intersection curve without a point at some parameters.

use truck_geometry::prelude::*;

type Profile = IntersectionCurve<BSplineCurve<Point3>, Plane, Plane>;

const GAP: (f64, f64) = (0.4, 0.7);

/// The part of the line y = 0, z = 2 with x from 1 to 2, without a point in the gap if its leader
/// stands still there.
fn profile(stop: bool) -> Profile {
    let at = |x: f64| Point3::new(x, 0., 2.);
    let (start, end) = if stop { (1.5, 1.5) } else { (1.4, 1.7) };
    let knots = KnotVec::from(vec![0., 0., GAP.0, GAP.1, 1., 1.]);
    let leader = BSplineCurve::new(knots, vec![at(1.), at(start), at(end), at(2.)]);
    let level = Plane::new(at(0.), at(1.), at(0.) + Vector3::unit_y());
    IntersectionCurve::new(level, Plane::zx(), leader)
}

fn swap<T>(along: usize, u: T, v: T) -> (T, T) {
    if along == 0 {
        (u, v)
    } else {
        (v, u)
    }
}

/// Evaluates and searches the surface, which has the profile in the direction `along`. Returns how
/// many parameters it cannot resolve.
fn check<S>(surface: &S, along: usize, stop: bool) -> usize
where S: ParametricSurface3D
        + ParameterDivision2D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3> {
    let mut missing = 0;
    for i in 0..=20 {
        for j in 0..=4 {
            let (u, v) = (i as f64 / 20., j as f64 / 4.);
            if u == GAP.0 || u == GAP.1 {
                continue;
            }
            let at = |u, v| swap(along, u, v);
            let (s, t) = at(u, v);
            let resolved = !(stop && GAP.0 < u && u < GAP.1);
            assert_eq!(surface.is_resolved(s, t), resolved);
            assert_eq!(surface.try_subs(s, t).is_some(), resolved);
            let ders = surface.try_ders(3, s, t);
            assert_eq!(ders.is_some(), resolved);
            for (m, n) in (0..=3).flat_map(|m| (0..=3 - m).map(move |n| (m, n))) {
                let expected = || surface.der_mn(m, n, s, t);
                assert!(ders.is_none_or(|ders| ders[m][n] == expected()));
            }
            if !resolved {
                missing += 1;
                let healthy = at(0.3, v);
                let point = surface.subs(healthy.0, healthy.1);
                // A search from the gap finds nothing, or a better start.
                for found in [
                    surface.search_parameter(point, (s, t), 100),
                    surface.search_nearest_parameter(point, (s, t), 100),
                ] {
                    assert!(found.is_none_or(|(s, t)| surface.subs(s, t).near(&point)));
                }
                continue;
            }
            let point = surface.subs(s, t);
            assert_eq!(surface.try_subs(s, t), Some(point));
            assert!(surface.normal(s, t).magnitude().near(&1.));
            let around = swap(along, (u - 0.05, u + 0.05), (v - 0.1, v + 0.1));
            for hint in [SPHint2D::None, at(u, 0.9 * v).into(), around.into()] {
                for found in [
                    surface.search_parameter(point, hint, 100),
                    surface.search_nearest_parameter(point, hint, 100),
                ] {
                    let (s, t) = found.unwrap();
                    assert_near!(surface.subs(s, t), point);
                }
            }
        }
    }
    // A range inside the gap leads nowhere, rather than to a place outside it.
    let inside = swap(along, (0.45, 0.65), (0.2, 0.9));
    for (u, v, off) in [(0., 0., 0.), (0., 0., 0.1), (0.3, 0.5, 0.), (0.55, 0.5, 0.)] {
        let (s, t) = swap(along, 0.3, v);
        let normal = surface.normal(s, t);
        let (s, t) = swap(along, u, v);
        let point = surface.try_subs(s, t).map(|point| point + normal * off);
        let Some(point) = point else { continue };
        let found = [
            surface.search_parameter(point, inside, 100),
            surface.search_nearest_parameter(point, inside, 100),
        ];
        assert!(!stop || found == [None; 2], "{found:?}");
        let found = found.map(|uv| uv.is_some_and(|(s, t)| surface.subs(s, t).near(&point)));
        assert_eq!(found, [!stop && off == 0.; 2]);
    }
    let range = ((0., 1.), (0., 1.));
    assert_eq!(surface.try_parameter_division(range, 0.01).is_none(), stop);
    if !stop {
        let division = surface.parameter_division(range, 0.01);
        assert_eq!(surface.try_parameter_division(range, 0.01), Some(division));
    }
    missing
}

#[test]
fn swept_surfaces_have_no_points_where_their_profile_has_none() {
    let place = Matrix4::from_translation(Vector3::new(1., -2., 3.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        * Matrix4::from_scale(2.);
    for (stop, missing) in [(false, 0), (true, 25)] {
        let extruded = ExtrudedCurve::by_extrusion(profile(stop), Vector3::new(0., 3., 1.));
        assert_eq!(check(&extruded, 0, stop), missing);
        assert_eq!(check(&&extruded, 0, stop), missing);
        assert_eq!(check(&Box::new(extruded.clone()), 0, stop), missing);
        let placed = Processor::with_transform(extruded, place);
        assert_eq!(check(&placed, 0, stop), missing);
        assert_eq!(check(&placed.inverse(), 1, stop), missing);

        let revolved =
            RevolutedCurve::by_revolution(profile(stop), Point3::origin(), Vector3::unit_z());
        assert!(!revolved.is_front_fixed() && !revolved.is_back_fixed());
        assert_eq!(check(&revolved, 0, stop), missing);
        let placed = Processor::with_transform(revolved, place);
        assert_eq!(check(&placed.inverse(), 1, stop), missing);
    }
}

#[test]
fn homotopies_and_curves_on_a_surface_miss_the_points_of_its_profile() {
    for stop in [false, true] {
        let across = Vector3::new(0., 3., 1.);
        let extruded = ExtrudedCurve::by_extrusion(profile(stop), across);
        let moved = profile(stop).transformed(Matrix4::from_translation(across));
        let whole = profile(false).transformed(Matrix4::from_translation(across));
        for homotopy in [
            HomotopySurface::new(profile(stop), moved.clone()),
            HomotopySurface::new(profile(stop), whole.clone()),
            HomotopySurface::new(whole, profile(stop)),
        ] {
            assert!(homotopy.is_resolved(0.2, 0.5) && homotopy.is_resolved(0.5, 0.5) != stop);
            assert_eq!(homotopy.try_subs(0.5, 0.5).is_none(), stop);
            let division = homotopy.try_parameter_division(((0., 1.), (0., 1.)), 0.01);
            assert_eq!(division.is_none(), stop);
        }

        let raised = NormalField::new(extruded.clone(), 0.5);
        let offset = Offset::new(extruded.clone(), raised);
        let side = |v: f64| {
            let line = Line(Point2::new(0., v), Point2::new(1., v));
            PCurve::new(line, extruded.clone())
        };
        let blend = EdgeBlendSurface::new(side(0.1), 0.2, side(0.9), 0.2);
        for (u, v) in [(0.2, 0.5), (0.5, 0.5)] {
            let missing = stop && u == 0.5;
            assert_eq!(offset.try_subs(u, v).is_none(), missing);
            assert_eq!(blend.try_subs(u, v).is_none(), missing);
        }
        let range = ((0., 1.), (0., 1.));
        assert_eq!(offset.try_parameter_division(range, 0.01).is_none(), stop);
        assert_eq!(blend.try_parameter_division(range, 0.01).is_none(), stop);

        let path = Line(Point2::new(0., 0.1), Point2::new(1., 0.9));
        let curve = PCurve::new(path, extruded.clone());
        let point = extruded.subs(0.2, 0.26);
        assert_near!(curve.try_subs(0.2).unwrap(), point);
        assert!(curve.is_resolved(0.2) && curve.is_resolved(0.5) != stop);
        assert_eq!(curve.try_subs(0.5).is_none(), stop);
        assert!(curve.try_parameter_division((0., 0.3), 0.01).is_some());
        assert_eq!(curve.try_parameter_division((0., 1.), 0.01).is_none(), stop);
        let found = curve.search_nearest_parameter(point, None, 100);
        assert!(found.unwrap().near(&0.2));
        let found = curve.search_nearest_parameter(point, 0.5, 100);
        assert_eq!(found.is_none(), stop);

        // The profile leaves out parameters, but no place on the surface.
        let leader = Line(extruded.subs(0., 0.1), extruded.subs(1., 0.9));
        let side = leader.0 + Vector3::new(0., -1., 3.);
        let cut = Plane::new(leader.0, leader.1, side);
        let intersection = IntersectionCurve::new(extruded.clone(), cut, leader);
        for i in 0..=100 {
            let t = i as f64 / 100.;
            let point = intersection.try_subs(t);
            assert!(point.is_some() || (stop && (t - 0.5).abs() < 0.2), "{t}");
            assert!(point.is_none_or(|point| point.near(&leader.subs(t))));
        }
        let found = intersection.search_triple_with_hints(0.3, Some((0.5, 0.3)), None, 100);
        assert_eq!(found.is_none(), stop);

        // A line through the surface at (0.2, 0.26) or at (0.5, 0.5).
        let meet = |u, v, hint: (f64, f64)| {
            let normal = extruded.normal(0.2, 0.);
            let point = extruded.subs(0., v) + Vector3::unit_x() * u;
            let line = Line(point - normal, point + normal);
            algo::surface::search_intersection_parameter(&extruded, hint, &line, 0.4, 100)
        };
        let ((_, v), t) = meet(0.2, 0.26, (0.1, 0.1)).unwrap();
        assert!(v.near(&0.26) && t.near(&0.5));
        assert_eq!(meet(0.5, 0.5, (0.5, 0.4)).is_none(), stop);
    }
}

#[test]
fn curves_agree_on_their_missing_points() {
    fn missing<C: ParametricCurve3D>(curve: C) -> Vec<usize> {
        let at = |i: &usize| (*i as f64 + 0.5) / 20.;
        for t in (0..20).map(|i| at(&i)) {
            assert_eq!(curve.is_resolved(t), curve.try_subs(t).is_some());
            assert!(curve.try_subs(t).is_none_or(|p| p == curve.subs(t)));
        }
        (0..20).filter(|i| !curve.is_resolved(at(i))).collect()
    }
    let place = Matrix4::from_translation(Vector3::new(1., -2., 3.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for stop in [false, true] {
        let curve = profile(stop);
        let gap = |range: std::ops::Range<usize>| range.filter(|_| stop).collect::<Vec<_>>();
        assert_eq!(missing(&curve), gap(8..14));
        assert_eq!(missing(Box::new(curve.clone())), gap(8..14));
        let trimmed = TrimmedCurve::new(curve.clone(), (0., 1.));
        assert_eq!(missing(trimmed), gap(8..14));
        let placed = Processor::with_transform(curve, place);
        assert_eq!(missing(placed.clone()), gap(8..14));
        // Backwards, the gap is from 0.3 to 0.6.
        assert_eq!(missing(placed.inverse()), gap(6..12));
    }
}
