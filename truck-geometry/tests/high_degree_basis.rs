//! Basis windows move from an inline buffer to the heap above degree 30. The degrees around the
//! switch must follow the same contract.
use truck_geometry::{errors::Error, prelude::*};

const DEGREES: [usize; 4] = [30, 31, 32, 40];

/// All basis functions at `t` by the textbook recursion on the whole knot vector.
fn cox_de_boor(knots: &[f64], degree: usize, t: f64) -> Vec<f64> {
    let ratio = |a: f64, b: f64| if b == 0.0 { 0.0 } else { a / b };
    let indicator = |k: &[f64]| f64::from(u8::from(k[0] <= t && t < k[1]));
    let mut basis: Vec<f64> = knots.windows(2).map(indicator).collect();
    for k in 1..=degree {
        basis = (0..basis.len() - 1)
            .map(|i| {
                ratio(t - knots[i], knots[i + k] - knots[i]) * basis[i]
                    + ratio(knots[i + k + 1] - t, knots[i + k + 1] - knots[i + 1]) * basis[i + 1]
            })
            .collect();
    }
    basis
}

fn uniform_samples(count: usize) -> Vec<f64> {
    (0..count).map(|i| i as f64 / (count - 1) as f64).collect()
}

/// Samples dense towards both ends, which suit polynomials of a high degree.
fn cosine_samples(count: usize) -> Vec<f64> {
    let cosine = |t: f64| (1.0 - (std::f64::consts::PI * t).cos()) / 2.0;
    uniform_samples(count).into_iter().map(cosine).collect()
}

/// Clamped knots averaged from the samples, so that the interpolation is well posed.
fn averaged_knots(samples: &[f64], degree: usize) -> KnotVec {
    let last = samples.len() - 1;
    let mut knots = vec![samples[0]; degree + 1];
    let interior = samples[1..last].windows(degree);
    knots.extend(interior.map(|w| w.iter().sum::<f64>() / degree as f64));
    knots.extend(vec![samples[last]; degree + 1]);
    KnotVec::from(knots)
}

#[test]
fn windows_hold_exactly_the_existing_basis_functions() {
    for degree in DEGREES {
        // At both ends of the unclamped knots, fewer than `degree + 1` functions exist.
        let unclamped = KnotVec::from((0..2 * degree + 4).map(|i| i as f64).collect::<Vec<_>>());
        for knots in [
            KnotVec::bezier_knot(degree),
            KnotVec::uniform_knot(degree, 3),
            unclamped,
        ] {
            let total = knots.len() - degree - 1;
            for i in 0..50 {
                let t = knots.range_length() * (i as f64 + 0.5) / 50.0;
                let window = knots.try_bspline_basis_functions(degree, 0, t).unwrap();
                let (base, values) = (window.base(), window.as_slice());
                assert_eq!(values.len(), usize::min(degree + 1, total - base));

                let full = window.to_full_array();
                assert_eq!(&full[base..base + values.len()], values);
                let expected = cox_de_boor(&knots, degree, t);
                assert_eq!(full.len(), expected.len());
                full.iter()
                    .zip(&expected)
                    .for_each(|(got, expected)| assert!((got - expected).abs() < 1.0e-14));

                // The derivative follows from the basis one degree lower.
                let lower = cox_de_boor(&knots, degree - 1, t);
                let slope = |i: usize| match knots[i + degree] - knots[i] {
                    0.0 => 0.0,
                    span => degree as f64 * lower[i] / span,
                };
                knots
                    .try_bspline_basis_functions(degree, 1, t)
                    .unwrap()
                    .to_full_array()
                    .iter()
                    .enumerate()
                    .for_each(|(i, d)| assert!((d - slope(i) + slope(i + 1)).abs() < 1.0e-12));
            }
        }
    }
}

#[test]
fn interpolation_recovers_the_exact_control_points_of_a_parabola() {
    for degree in DEGREES {
        // The dense elimination solves up to `2 * degree + 1` samples and the banded one the rest.
        for samples in [
            cosine_samples(degree + 1),
            cosine_samples(degree + 2),
            cosine_samples(2 * degree + 1),
            cosine_samples(2 * degree + 2),
            uniform_samples(120),
        ] {
            let knots = averaged_knots(&samples, degree);
            let parabola = |t: f64| Point3::new(t, t * t, 1.0);
            let points: Vec<_> = samples.iter().map(|t| (*t, parabola(*t))).collect();
            let curve = BSplineCurve::try_interpole(knots.clone(), points).unwrap();

            for t in &samples {
                assert!(curve.subs(*t).distance(parabola(*t)) < 1.0e-14);
            }
            // The blossom of the parabola at the knots inside each support.
            let p = degree as f64;
            let error = |(i, point): (usize, &Point3)| {
                let inner = &knots[i + 1..=i + degree];
                let sum = inner.iter().sum::<f64>();
                let squares = inner.iter().map(|u| u * u).sum::<f64>();
                let products = (sum * sum - squares) / (p * (p - 1.0));
                point.distance(Point3::new(sum / p, products, 1.0))
            };
            let error = curve
                .control_points()
                .iter()
                .enumerate()
                .map(error)
                .fold(0.0, f64::max);
            // The condition number of the basis is at most `p * 2^p`.
            assert!(error < 4.0 * p * p.exp2() * f64::EPSILON);
        }
    }
}

#[test]
fn least_squares_fits_a_circle() {
    let circle = |t: f64| Point2::new((6.0 * t).cos(), (6.0 * t).sin());
    for degree in DEGREES {
        let knots = KnotVec::bezier_knot(degree);
        let samples = uniform_samples(200);
        let points: Vec<_> = samples.iter().map(|t| (*t, circle(*t))).collect();
        let curve = BSplineCurve::least_square(knots.clone(), degree, &points).unwrap();
        let points: Vec<_> = samples
            .iter()
            .flat_map(|u| [0.0, 1.0].map(|v| ((*u, v), circle(*u) * (1.0 + v))))
            .collect();
        let knots = (knots, KnotVec::bezier_knot(1));
        let surface = BSplineSurface::least_square(knots, (degree, 1), &points).unwrap();
        for t in samples {
            assert!(curve.subs(t).distance(circle(t)) < 1.0e-4);
            assert!(surface.subs(t, 1.0).distance(circle(t) * 2.0) < 1.0e-4);
        }
    }
}

#[test]
fn singular_interpolation_is_an_error() {
    for degree in DEGREES {
        for count in [degree + 2, 120] {
            let samples = uniform_samples(count);
            let knots = averaged_knots(&samples, degree);
            let fails = |samples: Vec<f64>| {
                let points: Vec<_> = samples.iter().map(|t| (*t, Point1::new(*t))).collect();
                let result = BSplineCurve::try_interpole(knots.clone(), points);
                assert!(matches!(result, Err(Error::GaussianEliminationFailure)));
            };
            let mut repeated = samples.clone();
            repeated[count / 2] = repeated[count / 2 - 1];
            fails(repeated);
            // The last basis function vanishes at every sample.
            fails(samples.iter().map(|t| 0.5 * t).collect());
        }
    }
}

#[test]
fn knots_without_a_basis_function_are_an_error() {
    for degree in [1, 3, 30, 31, 32] {
        let knots = |count: usize| KnotVec::from(uniform_samples(count));
        let basis = |count: usize| knots(count).try_bspline_basis_functions(degree, 0, 0.5);
        assert_eq!(
            basis(degree + 1),
            Err(Error::TooLargeDegree(degree + 1, degree))
        );
        assert_eq!(basis(degree + 2).unwrap().to_full_array().len(), 1);

        let empty = BSplineCurve::<Point2>::try_interpole(knots(degree + 1), []);
        assert!(matches!(empty, Err(Error::EmptyControlPoints)));
    }
}
