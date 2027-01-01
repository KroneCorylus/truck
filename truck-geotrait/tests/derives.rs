#![cfg(feature = "derive")]
#![allow(dead_code)]

use polynomial::{PolynomialCurve, PolynomialSurface};
use truck_base::{cgmath64::*, hash::HashGen};
use truck_geotrait::*;

#[test]
fn derive_build_test_is_running() {}

#[derive(Clone, Debug, ParametricCurve, BoundedCurve, ParameterDivision1D)]
enum DerivedCurve<P>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
    P::Diff: std::fmt::Debug, {
    CurveA(PolynomialCurve<P>),
    CurveB { polycurve: PolynomialCurve<P> },
}

#[derive(Clone, Debug, ParametricSurface, BoundedSurface, ParameterDivision2D)]
enum DeriveSurface<P>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
    P::Diff: std::fmt::Debug, {
    SurfaceA(PolynomialSurface<P>),
    SurfaceB { polysurface: PolynomialSurface<P> },
}

#[derive(Clone, Debug, ParametricCurve, BoundedCurve, ParameterDivision1D)]
struct TupledCurve<P>(PolynomialCurve<P>)
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
    P::Diff: std::fmt::Debug;

#[derive(Clone, Debug, ParametricSurface, BoundedSurface, ParameterDivision2D)]
struct TupledSurface<P>(PolynomialSurface<P>)
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
    P::Diff: std::fmt::Debug;

/// A curve that has only its ends.
#[derive(Clone, Debug)]
struct Unresolved;

impl ParametricCurve for Unresolved {
    type Point = f64;
    type Vector = f64;
    fn subs(&self, t: f64) -> f64 { self.try_subs(t).unwrap() }
    fn is_resolved(&self, t: f64) -> bool { [0., 1.].contains(&t) }
    fn try_subs(&self, t: f64) -> Option<f64> { self.is_resolved(t).then_some(t) }
    fn der(&self, _: f64) -> f64 { 1. }
    fn der2(&self, _: f64) -> f64 { 0. }
    fn der_n(&self, _: usize, _: f64) -> f64 { 0. }
}

impl ParameterDivision1D for Unresolved {
    type Point = f64;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<f64>) {
        self.try_parameter_division(range, tol).unwrap()
    }
    fn try_parameter_division(&self, _: (f64, f64), _: f64) -> Option<(Vec<f64>, Vec<f64>)> { None }
}

/// A surface that has only its edges of constant `u`.
#[derive(Clone, Debug)]
struct UnresolvedSurface;

impl ParametricSurface for UnresolvedSurface {
    type Point = f64;
    type Vector = f64;
    fn subs(&self, u: f64, v: f64) -> f64 { Unresolved.subs(u) + v }
    fn is_resolved(&self, u: f64, _: f64) -> bool { Unresolved.is_resolved(u) }
    fn uder(&self, _: f64, _: f64) -> f64 { 1. }
    fn vder(&self, _: f64, _: f64) -> f64 { 1. }
    fn uuder(&self, _: f64, _: f64) -> f64 { 0. }
    fn uvder(&self, _: f64, _: f64) -> f64 { 0. }
    fn vvder(&self, _: f64, _: f64) -> f64 { 0. }
    fn der_mn(&self, _: usize, _: usize, _: f64, _: f64) -> f64 { 0. }
}

impl ParameterDivision2D for UnresolvedSurface {
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        self.try_parameter_division(range, tol).unwrap()
    }
    fn try_parameter_division(
        &self,
        _: ((f64, f64), (f64, f64)),
        _: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        None
    }
}

#[derive(Clone, Debug, ParametricCurve, ParameterDivision1D)]
enum Either {
    First(Unresolved),
    Second(Unresolved),
}

#[derive(Clone, Debug, ParametricCurve, ParameterDivision1D)]
struct Tupled(Unresolved);

#[test]
fn derived_curves_do_not_hide_an_unresolved_sample() {
    fn check(curve: impl ParametricCurve<Point = f64> + ParameterDivision1D) {
        assert!(!curve.is_resolved(0.5) && curve.is_resolved(1.));
        assert!(curve.try_subs(0.5).is_none() && curve.try_subs(1.) == Some(1.));
        assert!(curve.try_ders(1, 0.5).is_none() && curve.try_ders(1, 1.).is_some());
        assert!(curve.try_parameter_division((0., 1.), 0.1).is_none());
    }
    check(Either::First(Unresolved));
    check(Either::Second(Unresolved));
    check(Tupled(Unresolved));
    let boxed = Box::new(Tupled(Unresolved));
    check(&boxed);
    check(boxed);
}

#[derive(Clone, Debug, ParametricSurface, ParameterDivision2D)]
enum EitherSurface {
    First(UnresolvedSurface),
    Second(UnresolvedSurface),
}

#[derive(Clone, Debug, ParametricSurface, ParameterDivision2D)]
struct TupledUnresolved(UnresolvedSurface);

#[test]
fn derived_surfaces_do_not_hide_an_unresolved_sample() {
    fn check(surface: impl ParametricSurface<Point = f64> + ParameterDivision2D) {
        assert!(!surface.is_resolved(0.5, 1.) && surface.is_resolved(1., 0.5));
        assert!(surface.try_subs(0.5, 1.).is_none() && surface.try_subs(1., 0.5) == Some(1.5));
        assert!(surface.try_ders(1, 0.5, 1.).is_none() && surface.try_ders(1, 1., 0.5).is_some());
        let division = surface.try_parameter_division(((0., 1.), (0., 1.)), 0.1);
        assert!(division.is_none());
    }
    check(EitherSurface::First(UnresolvedSurface));
    check(EitherSurface::Second(UnresolvedSurface));
    check(TupledUnresolved(UnresolvedSurface));
    let boxed = Box::new(TupledUnresolved(UnresolvedSurface));
    check(&boxed);
    check(boxed);
}

/// A surface over the unit square that has no points between its edges of constant `u`, unless
/// `whole`. Its normal points down, unlike the default, and it must not be asked whether it has the
/// point that is then evaluated.
#[derive(Clone, Debug)]
struct Dome {
    whole: bool,
    checks: std::rc::Rc<std::cell::Cell<usize>>,
}

impl ParametricSurface for Dome {
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, u: f64, v: f64) -> Point3 {
        assert!(self.whole || Unresolved.is_resolved(u));
        Point3::new(u, v, u * u * v)
    }
    fn is_resolved(&self, u: f64, _: f64) -> bool {
        self.checks.set(self.checks.get() + 1);
        self.whole || Unresolved.is_resolved(u)
    }
    fn try_subs(&self, u: f64, v: f64) -> Option<Point3> {
        (self.whole || Unresolved.is_resolved(u)).then(|| self.subs(u, v))
    }
    fn try_ders(&self, max_order: usize, u: f64, v: f64) -> Option<SurfaceDers<Vector3>> {
        self.try_subs(u, v)?;
        Some(self.ders(max_order, u, v))
    }
    fn uder(&self, u: f64, v: f64) -> Vector3 { Vector3::new(1., 0., 2. * u * v) }
    fn vder(&self, u: f64, _: f64) -> Vector3 { Vector3::new(0., 1., u * u) }
    fn uuder(&self, _: f64, v: f64) -> Vector3 { Vector3::new(0., 0., 2. * v) }
    fn uvder(&self, u: f64, _: f64) -> Vector3 { Vector3::new(0., 0., 2. * u) }
    fn vvder(&self, _: f64, _: f64) -> Vector3 { Vector3::zero() }
    fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Vector3 {
        match (m, n) {
            (0, 0) => self.subs(u, v).to_vec(),
            (1, 0) => self.uder(u, v),
            (0, 1) => self.vder(u, v),
            (2, 0) => self.uuder(u, v),
            (1, 1) => self.uvder(u, v),
            (2, 1) => Vector3::new(0., 0., 2.),
            _ => Vector3::zero(),
        }
    }
    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        use std::ops::Bound::*;
        ((Included(0.), Included(1.)), (Included(0.), Excluded(3.)))
    }
    fn u_period(&self) -> Option<f64> { Some(2.) }
    fn v_period(&self) -> Option<f64> { Some(3.) }
}

impl ParametricSurface3D for Dome {
    fn normal(&self, u: f64, v: f64) -> Vector3 {
        self.vder(u, v).cross(self.uder(u, v)).normalize()
    }
}

#[derive(Clone, Debug, ParametricSurface3D)]
enum EitherDome {
    First(Dome),
    Second { dome: Dome },
}

#[derive(Clone, Debug, ParametricSurface3D)]
struct TupledDome<S>(S);

#[derive(Clone, Debug, ParametricSurface)]
enum EitherPlainDome {
    First(Dome),
    Second { dome: Dome },
}

#[derive(Clone, Debug, ParametricSurface)]
struct TupledPlainDome(Dome);

#[test]
fn derived_3d_surfaces_forward_every_evaluation() {
    fn check(surface: impl ParametricSurface3D, dome: &Dome) {
        for (u, v) in [(0., 0.7), (1., 0.2)] {
            assert_eq!(surface.normal(u, v), dome.normal(u, v));
        }
        check_all_but_normal(surface, dome);
    }
    fn check_all_but_normal<S>(surface: S, dome: &Dome)
    where S: ParametricSurface<Point = Point3, Vector = Vector3> {
        let whole = dome.whole;
        for (u, v) in [(0., 0.7), (1., 0.2), (0.3, 0.6)] {
            let resolved = whole || u != 0.3;
            assert_eq!(surface.is_resolved(u, v), resolved);
            dome.checks.set(0);
            assert_eq!(surface.try_subs(u, v).is_some(), resolved);
            assert_eq!(surface.try_ders(3, u, v).is_some(), resolved);
            assert_eq!(dome.checks.get(), 0);
            if !resolved {
                continue;
            }
            assert_eq!(surface.try_subs(u, v), Some(dome.subs(u, v)));
            assert_eq!(surface.subs(u, v), dome.subs(u, v));
            let single = [
                surface.uder(u, v),
                surface.vder(u, v),
                surface.uuder(u, v),
                surface.uvder(u, v),
                surface.vvder(u, v),
            ];
            let orders = [(1, 0), (0, 1), (2, 0), (1, 1), (0, 2)];
            assert_eq!(single, orders.map(|(m, n)| dome.der_mn(m, n, u, v)));
            let ders = surface.ders(3, u, v);
            assert!(surface.try_ders(3, u, v) == Some(ders));
            for (m, n) in (0..=3).flat_map(|m| (0..=3 - m).map(move |n| (m, n))) {
                let expected = dome.der_mn(m, n, u, v);
                assert_eq!(surface.der_mn(m, n, u, v), expected);
                assert_eq!(ders[m][n], expected);
            }
        }
        assert_eq!(surface.parameter_range(), dome.parameter_range());
        let periods = (surface.u_period(), surface.v_period());
        assert_eq!(periods, (Some(2.), Some(3.)));
    }
    for whole in [true, false] {
        let checks = Default::default();
        let dome = &Dome { whole, checks };
        check_all_but_normal(EitherPlainDome::First(dome.clone()), dome);
        check_all_but_normal(EitherPlainDome::Second { dome: dome.clone() }, dome);
        check_all_but_normal(TupledPlainDome(dome.clone()), dome);
        check(EitherDome::First(dome.clone()), dome);
        check(EitherDome::Second { dome: dome.clone() }, dome);
        check(TupledDome(dome.clone()), dome);
        let boxed = Box::new(TupledDome(EitherDome::First(dome.clone())));
        check(&boxed, dome);
        check(boxed, dome);
    }
}
