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
    fn try_subs(&self, t: f64) -> Option<f64> { [0., 1.].contains(&t).then_some(t) }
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

#[derive(Clone, Debug, ParametricCurve, ParameterDivision1D)]
enum Either {
    First(Unresolved),
    Second(Unresolved),
}

#[derive(Clone, Debug, ParametricCurve, ParameterDivision1D)]
struct Tupled(Unresolved);

#[test]
fn derived_curves_do_not_hide_an_unresolved_sample() {
    fn check(curve: impl ParametricCurve + ParameterDivision1D) {
        assert!(curve.try_subs(0.5).is_none());
        assert!(curve.try_parameter_division((0., 1.), 0.1).is_none());
    }
    check(Either::First(Unresolved));
    check(Either::Second(Unresolved));
    check(Tupled(Unresolved));
}
