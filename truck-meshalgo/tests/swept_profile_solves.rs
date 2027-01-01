//! An intersection curve solves for its point even to tell whether it has one. Meshing, searching
//! and cutting a surface swept from it must not ask that and then solve for the same point again.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use truck_geometry::prelude::*;
use truck_meshalgo::prelude::*;
use truck_topology::{Edge, Face, Shell, Vertex, Wire};

/// An arc that counts how often it is asked for its point, and whether it has one.
#[derive(Clone, Debug)]
struct Profile {
    curve: NurbsCurve<Vector4>,
    points: Arc<AtomicUsize>,
    checks: Arc<AtomicUsize>,
}

impl Profile {
    fn take(&self) -> (usize, usize) {
        let [points, checks] =
            [&self.points, &self.checks].map(|count| count.swap(0, Ordering::Relaxed));
        (points, checks)
    }
}

impl ParametricCurve for Profile {
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, t: f64) -> Point3 {
        self.points.fetch_add(1, Ordering::Relaxed);
        self.curve.subs(t)
    }
    fn is_resolved(&self, _: f64) -> bool {
        self.checks.fetch_add(1, Ordering::Relaxed);
        true
    }
    fn try_subs(&self, t: f64) -> Option<Point3> { Some(self.subs(t)) }
    fn der(&self, t: f64) -> Vector3 { self.curve.der(t) }
    fn der2(&self, t: f64) -> Vector3 { self.curve.der2(t) }
    fn der_n(&self, n: usize, t: f64) -> Vector3 { self.curve.der_n(n, t) }
    fn parameter_range(&self) -> ParameterRange { self.curve.parameter_range() }
}

impl BoundedCurve for Profile {}

impl ParameterDivision1D for Profile {
    type Point = Point3;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        algo::curve::parameter_division(self, range, tol)
    }
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Point3>)> {
        algo::curve::try_parameter_division(self, range, tol)
    }
}

/// Uses the surface, which has the profile in the direction `along`, in every way that looks for
/// missing points.
fn check<S>(profile: &Profile, surface: S, along: usize)
where S: ParametricSurface3D
        + ParameterDivision2D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>
        + Send
        + Sync {
    let at = |u: f64, v: f64| if along == 0 { (u, v) } else { (v, u) };
    let corners = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)].map(|(u, v)| at(u, v));
    let vertices = corners.map(|(s, t)| Vertex::new(surface.subs(s, t)));
    let edges = (0..4).map(|i| {
        let j = (i + 1) % 4;
        let line = Line(corners[i].into(), corners[j].into());
        let side = PCurve::new(line, surface.clone());
        Edge::new(&vertices[i], &vertices[j], side)
    });
    let mut boundary: Wire<_, _> = edges.collect();
    if along == 1 {
        boundary.invert();
    }
    let shell: Shell<_, _, _> = vec![Face::new(vec![boundary], surface.clone())].into();
    profile.take();

    let (s, t) = at(0.3, 0.6);
    let point = surface.try_subs(s, t).unwrap();
    assert_eq!(profile.take(), (1, 0));
    surface.try_ders(2, s, t).unwrap();
    assert_eq!(profile.take().1, 0);

    for robust in [false, true] {
        let meshed = match robust {
            true => shell.robust_triangulation(0.002),
            false => shell.triangulation(0.002),
        };
        assert!(meshed[0].surface().is_some());
        assert!(matches!(profile.take(), (1.., 0)));
    }
    for hint in [SPHint2D::None, at(0.32, 0.5).into()] {
        assert!(surface.search_parameter(point, hint, 100).is_some());
        assert!(surface.search_nearest_parameter(point, hint, 100).is_some());
        assert!(matches!(profile.take(), (1.., 0)));
    }
    let [(a, b), (c, d)] = [at(0.1, 0.2), at(0.9, 0.8)];
    let (start, end) = (surface.subs(a, b), surface.subs(c, d));
    let plane = Plane::new(start, end, start + surface.normal(a, b));
    let cut = IntersectionCurve::new(surface, plane, Line(start, end));
    assert!(cut.try_subs(0.5).is_some());
    assert!(cut.try_ders(2, 0.5).is_some());
    assert!(cut.try_parameter_division((0., 1.), 0.002).is_some());
    assert!(matches!(profile.take(), (1.., 0)));
}

#[test]
fn surfaces_swept_from_a_solved_profile_do_not_solve_a_point_twice() {
    let w = 0.5_f64.sqrt();
    let arc = vec![
        Vector4::new(1., 0., 2., 1.),
        Vector4::new(2., 0., 2., 1.) * w,
        Vector4::new(2., 0., 3., 1.),
    ];
    let profile = Profile {
        curve: NurbsCurve::new(BSplineCurve::new(KnotVec::bezier_knot(2), arc)),
        points: Default::default(),
        checks: Default::default(),
    };
    let place = Matrix4::from_translation(Vector3::new(1., -2., 3.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));

    let extruded = ExtrudedCurve::by_extrusion(profile.clone(), Vector3::new(0., 3., 1.));
    check(&profile, extruded.clone(), 0);
    check(&profile, Box::new(extruded.clone()), 0);
    let placed = Processor::with_transform(extruded, place);
    check(&profile, placed.clone(), 0);
    check(&profile, placed.inverse(), 1);

    let axis = (Point3::origin(), Vector3::unit_z());
    let revolved = RevolutedCurve::by_revolution(profile.clone(), axis.0, axis.1);
    check(&profile, revolved.clone(), 0);
    let placed = Processor::with_transform(revolved, place);
    check(&profile, placed.clone(), 0);
    check(&profile, placed.inverse(), 1);
}
