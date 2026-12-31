//! Fits that cannot exist are errors, beside the smallest and most extreme ones that do.
use truck_geometry::{
    errors::{Error, Result},
    prelude::*,
};

const DEGREES: [usize; 7] = [0, 1, 2, 3, 30, 31, 32];

fn knots(count: usize) -> KnotVec { KnotVec::from_iter((0..count).map(|i| i as f64)) }

#[test]
fn least_squares_without_a_basis_function_is_an_error() {
    let linear = KnotVec::bezier_knot(1);
    let point = Point2::new(1.0, 2.0);
    for degree in DEGREES.into_iter().chain([usize::MAX]) {
        for count in [0, 1, degree, degree.saturating_add(1)] {
            if count > degree.saturating_add(1) || count == usize::MAX {
                continue;
            }
            let expected = || Err(Error::TooLargeDegree(count, degree));
            for samples in [&[][..], &[(0.5, point)]] {
                let curve = BSplineCurve::least_square(knots(count), degree, samples);
                assert_eq!(curve.map(|_| ()), expected());
            }
            for samples in [&[][..], &[((0.5, 0.5), point)]] {
                for (knots, degrees) in [
                    ((knots(count), linear.clone()), (degree, 1)),
                    ((linear.clone(), knots(count)), (1, degree)),
                    ((knots(count), knots(count)), (degree, degree)),
                ] {
                    let surface = BSplineSurface::least_square(knots, degrees, samples);
                    assert_eq!(surface.map(|_| ()), expected());
                }
            }
        }
    }
}

#[test]
fn least_squares_fits_a_single_basis_function() {
    let expected = Point2::new(1.0, 2.0);
    for degree in DEGREES {
        let knots = knots(degree + 2);
        let middle = (degree + 1) as f64 / 2.0;
        let height = |t: f64| knots.bspline_basis_functions(degree, 0, t).as_slice()[0];

        let curve_samples = [middle, 0.9 * middle].map(|t| (t, expected * height(t)));
        let curve = BSplineCurve::least_square(knots.clone(), degree, &curve_samples).unwrap();
        assert_eq!(curve.control_points().len(), 1);
        assert_near!(curve.control_points()[0], expected);

        let samples = curve_samples.map(|(t, p)| [0.0, 1.0].map(|s| (t, s, p)));
        let along_u = samples.as_flattened().iter().map(|&(t, s, p)| ((t, s), p));
        let along_v = samples.as_flattened().iter().map(|&(t, s, p)| ((s, t), p));
        let linear = KnotVec::bezier_knot(1);
        for (knots, degrees, samples) in [
            (
                (knots.clone(), linear.clone()),
                (degree, 1),
                along_u.collect::<Vec<_>>(),
            ),
            ((linear, knots.clone()), (1, degree), along_v.collect()),
        ] {
            let surface = BSplineSurface::least_square(knots, degrees, &samples).unwrap();
            let points = surface.control_points().concat();
            assert_eq!(points.len(), 2);
            points.iter().for_each(|p| assert_near!(p, &expected));
        }

        let unsampled = BSplineCurve::<Point2>::least_square(knots.clone(), degree, &[]);
        assert!(matches!(unsampled, Err(Error::GaussianEliminationFailure)));
    }
}

#[test]
fn least_squares_on_a_single_knot_value_is_an_error() {
    let linear = KnotVec::bezier_knot(1);
    let point = Point2::new(1.0, 2.0);
    for degree in DEGREES {
        for (value, count) in [(0.0, degree + 2), (0.0, degree + 3), (-7.5, 2 * degree + 2)] {
            let single = KnotVec::from(vec![value; count]);
            for t in [value - 1.0, value, value + 1.0] {
                for samples in [&[(t, point)][..], &[]] {
                    let curve = BSplineCurve::least_square(single.clone(), degree, samples);
                    assert_eq!(curve.map(|_| ()), Err(Error::ZeroRange));
                }
                for samples in [&[((t, t), point)][..], &[]] {
                    for (knots, degrees) in [
                        ((single.clone(), linear.clone()), (degree, 1)),
                        ((linear.clone(), single.clone()), (1, degree)),
                        ((single.clone(), single.clone()), (degree, degree)),
                    ] {
                        let surface = BSplineSurface::least_square(knots, degrees, samples);
                        assert_eq!(surface.map(|_| ()), Err(Error::ZeroRange));
                    }
                }
            }
        }
    }
}

/// Fits `samples` by a curve and by surfaces that repeat it along either parameter. Returns the
/// control points of the curve after checking that the surfaces agree with it.
fn fit(knots: &KnotVec, degree: usize, samples: &[(f64, Point2)]) -> Result<Vec<Point2>> {
    let curve = BSplineCurve::least_square(knots.clone(), degree, samples);
    let curve = curve.map(|curve| curve.control_points().clone());
    let linear = KnotVec::bezier_knot(1);
    let repeated = samples
        .iter()
        .flat_map(|&(t, p)| [(t, 0.0, p), (t, 1.0, p)]);
    let along_u: Vec<_> = repeated.clone().map(|(t, s, p)| ((t, s), p)).collect();
    let along_v: Vec<_> = repeated.map(|(t, s, p)| ((s, t), p)).collect();
    let mut along_u =
        BSplineSurface::least_square((knots.clone(), linear.clone()), (degree, 1), &along_u);
    if let Ok(surface) = &mut along_u {
        surface.swap_axes();
    }
    let along_v = BSplineSurface::least_square((linear, knots.clone()), (1, degree), &along_v);
    for surface in [along_u, along_v] {
        let sides = surface.map(|surface| surface.control_points().clone());
        for side in 0..2 {
            let side = sides.as_ref().map(|sides| &sides[side]);
            assert_eq!(side, curve.as_ref());
        }
    }
    curve
}

#[test]
fn least_squares_with_overflowing_points_is_an_error() {
    // Every basis function takes about four times the point in the normal equations.
    for (value, fits) in [
        (1.0, true),
        (3.0e307, true),
        (-3.0e307, true),
        (1.0e308, false),
        (-1.0e308, false),
        (f64::MAX, false),
        (f64::INFINITY, false),
        (f64::NAN, false),
    ] {
        for degree in [1, 2, 3] {
            for point in [Point2::new(value, 3.0), Point2::new(3.0, value)] {
                let count = 4 * (degree + 1);
                let samples: Vec<_> = (0..=count)
                    .map(|i| (i as f64 / count as f64, point))
                    .collect();
                let fit = fit(&KnotVec::bezier_knot(degree), degree, &samples);
                if !fits {
                    assert_eq!(fit, Err(Error::GaussianEliminationFailure));
                    continue;
                }
                for p in fit.unwrap() {
                    (0..2).for_each(|i| assert!((p[i] / point[i] - 1.0).abs() < 1.0e-12));
                }
            }
        }
    }
}

#[test]
fn least_squares_with_overflowing_parameters_is_an_error() {
    let line = |t: f64| Point2::new(t, 1.0);
    for degree in [0, 1, 3, 31] {
        let knots = KnotVec::bezier_knot(degree);
        let uniform = (0..=2 * degree).map(|i| (i as f64 + 0.5) / (2 * degree + 1) as f64);
        let samples: Vec<_> = uniform.map(|t| (t, Point2::new(0.0, 1.0))).collect();
        assert_eq!(fit(&knots, degree, &samples).unwrap().len(), degree + 1);
        for t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for at in [0, degree, 2 * degree] {
                let mut samples = samples.clone();
                samples[at].0 = t;
                assert_eq!(
                    fit(&knots, degree, &samples),
                    Err(Error::NonFiniteKnotArithmetic)
                );
            }
        }
    }

    // Samples outside the knots extend the polynomial until its basis or its squares overflow.
    let knots = KnotVec::bezier_knot(3);
    for (t, expected) in [
        (-2.0, None),
        (3.0, None),
        (1.0e60, Some(Error::GaussianEliminationFailure)),
        (1.0e120, Some(Error::NonFiniteKnotArithmetic)),
        (-1.0e308, Some(Error::NonFiniteKnotArithmetic)),
    ] {
        let samples = [0.0, 0.3, 0.7, 1.0, t].map(|t| (t, line(t)));
        match (fit(&knots, 3, &samples), expected) {
            (Ok(points), None) => {
                let expected = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0].map(line);
                points
                    .iter()
                    .zip(expected)
                    .for_each(|(p, q)| assert_near!(p, &q));
            }
            (result, expected) => assert_eq!(result.err(), expected),
        }
    }
}

#[test]
fn least_squares_keeps_a_fit_whose_knot_range_overflows() {
    let knots = KnotVec::from(vec![-1.0e308, -1.0e308, 0.0, 1.0e308, 1.0e308]);
    let point = |t: f64| Point2::new(t / 1.0e308, 2.0);
    let samples = [-5.0e307, 0.0, 5.0e307].map(|t| (t, point(t)));
    let points = fit(&knots, 1, &samples).unwrap();
    points
        .iter()
        .zip(&knots[1..4])
        .for_each(|(p, t)| assert_near!(p, &point(*t)));
}
