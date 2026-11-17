use proptest::{prelude::*, property_test};
use truck_geometry::prelude::*;
type PResult = std::result::Result<(), TestCaseError>;

#[test]
fn singular_curve_division_ignores_translation() {
    let circle = TrimmedCurve::new(UnitCircle::<Point2>::new(), (0.0, std::f64::consts::TAU));
    let transform = Matrix3::from_cols(
        Vector3::new(3.0, 0.0, 0.0),
        Vector3::new(4.0, 0.0, 0.0),
        Vector3::unit_z(),
    );
    let arc = Processor::with_transform(circle, transform);
    let shift = Vector2::new(1e6, -1e6);
    let translated = arc.transformed(Matrix3::from_translation(shift));
    let tol = 0.01;
    let (params, points) = arc.parameter_division(arc.range_tuple(), tol);
    let (shifted_params, shifted_points) =
        translated.parameter_division(translated.range_tuple(), tol);
    assert_eq!(params, shifted_params);
    for (p, q) in points.iter().zip(shifted_points) {
        assert_near!(*p + shift, q);
    }
    for (ts, ps) in params.windows(2).zip(points.windows(2)) {
        for i in 1..10 {
            let fraction = i as f64 / 10.0;
            let exact = arc.subs(ts[0] + (ts[1] - ts[0]) * fraction);
            let chord = ps[0] + (ps[1] - ps[0]) * fraction;
            assert!(exact.distance(chord) < tol);
        }
    }
}

fn exec_compatible_with_bspcurve(ycoords: [f64; 7], mat: [f64; 9]) -> PResult {
    let knot_vec = KnotVec::uniform_knot(3, 4);
    let control_points: Vec<Point3> = ycoords
        .into_iter()
        .enumerate()
        .map(|(i, y)| Point3::new(i as f64, y, 0.0))
        .collect();
    let mut curve = BSplineCurve::new(knot_vec, control_points);
    let mut processor = Processor::new(curve.clone());
    let mat = *<&Matrix3>::from(&mat);
    prop_assume!(!mat.determinant().so_small(), "omitted: {:?}", mat);

    curve.transform_by(mat);
    processor.transform_by(mat);
    prop_assert_eq!(curve.parameter_range(), processor.parameter_range());

    const N: usize = 100;
    for i in 0..=N {
        let t = i as f64 / N as f64;
        prop_assert_near!(ParametricCurve::subs(&curve, t), processor.subs(t));
        prop_assert_near!(ParametricCurve::der(&curve, t), processor.der(t));
        prop_assert_near!(ParametricCurve::der2(&curve, t), processor.der2(t));
    }

    curve.invert();
    processor.invert();
    prop_assert_eq!(curve.parameter_range(), processor.parameter_range());
    for i in 0..=N {
        let t = i as f64 / N as f64;
        prop_assert_near!(ParametricCurve::subs(&curve, t), processor.subs(t));
        prop_assert_near!(ParametricCurve::der(&curve, t), processor.der(t));
        prop_assert_near!(ParametricCurve::der2(&curve, t), processor.der2(t));
    }
    Ok(())
}

#[property_test]
fn compatible_with_bspcurve(
    #[strategy = prop::array::uniform7(-10f64..10f64)] ycoords: [f64; 7],
    #[strategy = prop::array::uniform9(-2f64..2f64)] mat: [f64; 9],
) {
    exec_compatible_with_bspcurve(ycoords, mat)?;
}

fn exec_compatible_with_bspsurface(
    ycoords: [[f64; 7]; 7],
    mat: [f64; 9],
    (u, v): (f64, f64),
) -> PResult {
    let knot_vec = KnotVec::uniform_knot(3, 4);
    let knot_vecs = (knot_vec.clone(), knot_vec);
    let control_points: Vec<Vec<Point3>> = ycoords
        .into_iter()
        .enumerate()
        .map(|(i, arr)| {
            arr.into_iter()
                .enumerate()
                .map(|(j, y)| Point3::new(i as f64, j as f64, y))
                .collect()
        })
        .collect();

    let mut surface = BSplineSurface::new(knot_vecs, control_points);
    let mut processor = Processor::new(surface.clone());
    let mat = *<&Matrix3>::from(&mat);
    prop_assume!(!mat.determinant().so_small(), "omitted: {:?}", mat);

    surface.transform_by(mat);
    processor.transform_by(mat);
    assert_eq!(surface.range_tuple(), processor.range_tuple());

    let pt0 = ParametricSurface::subs(&surface, u, v);
    let pt1 = processor.subs(u, v);
    prop_assert_near!(pt0, pt1);
    let uder0 = surface.uder(u, v);
    let uder1 = processor.uder(u, v);
    prop_assert_near!(uder0, uder1);
    let vder0 = surface.vder(u, v);
    let vder1 = processor.vder(u, v);
    prop_assert_near!(vder0, vder1);
    let uuder0 = surface.uuder(u, v);
    let uuder1 = processor.uuder(u, v);
    prop_assert_near!(uuder0, uuder1);
    let uvder0 = surface.uvder(u, v);
    let uvder1 = processor.uvder(u, v);
    prop_assert_near!(uvder0, uvder1);
    let vvder0 = surface.vvder(u, v);
    let vvder1 = processor.vvder(u, v);
    prop_assert_near!(vvder0, vvder1);
    let n0 = surface.normal(u, v);
    let n1 = processor.normal(u, v);
    prop_assert_near!(n0, n1);

    surface.swap_axes();
    processor.invert();
    prop_assert_eq!(surface.range_tuple(), processor.range_tuple());
    let pt0 = ParametricSurface::subs(&surface, u, v);
    let pt1 = processor.subs(u, v);
    prop_assert_near!(pt0, pt1);
    let uder0 = surface.uder(u, v);
    let uder1 = processor.uder(u, v);
    prop_assert_near!(uder0, uder1);
    let vder0 = surface.vder(u, v);
    let vder1 = processor.vder(u, v);
    prop_assert_near!(vder0, vder1);
    let uuder0 = surface.uuder(u, v);
    let uuder1 = processor.uuder(u, v);
    prop_assert_near!(uuder0, uuder1);
    let uvder0 = surface.uvder(u, v);
    let uvder1 = processor.uvder(u, v);
    prop_assert_near!(uvder0, uvder1);
    let vvder0 = surface.vvder(u, v);
    let vvder1 = processor.vvder(u, v);
    prop_assert_near!(vvder0, vvder1);
    let n0 = surface.normal(u, v);
    let n1 = processor.normal(u, v);
    prop_assert_near!(n0, n1);
    Ok(())
}

#[property_test]
fn compatible_with_bspsurface(
    #[strategy = prop::array::uniform7(prop::array::uniform7(-10f64..10f64))] ycoords: [[f64; 7];
        7],
    #[strategy = prop::array::uniform9(-2f64..2f64)] mat: [f64; 9],
    #[strategy = (0f64..=1f64, 0f64..=1f64)] (u, v): (f64, f64),
) {
    exec_compatible_with_bspsurface(ycoords, mat, (u, v))?;
}

/// An inverted processor swaps the parameters, so a hint given in its parameters has to be
/// swapped back before the entity sees it. A sphere as a revolved meridian shows the failure:
/// the full circle covers the sphere twice, and a hint read in the wrong order sends the search
/// to the mirrored sheet, outside the meridian's range.
#[test]
fn inverted_processor_swaps_search_hints() {
    use std::f64::consts::PI;
    let meridian = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), (0.0, PI)),
        Matrix4::from_cols(
            -Vector4::unit_z(),
            Vector4::unit_x(),
            -Vector4::unit_y(),
            Vector4::unit_w(),
        ),
    );
    let sphere = RevolutedCurve::by_revolution(meridian, Point3::origin(), Vector3::unit_z());
    let mut inverted = Processor::<_, Matrix4>::new(sphere);
    inverted.invert();

    let (angle, colatitude) = (4.0, 2.0);
    let point = inverted.subs(angle, colatitude);
    let hint = (angle + 0.1, colatitude + 0.1);
    for (u, v) in [
        inverted.search_parameter(point, hint, 100).unwrap(),
        inverted.search_nearest_parameter(point, hint, 100).unwrap(),
    ] {
        assert_near!(inverted.subs(u, v), point);
        assert!(
            (0.0..=PI).contains(&v),
            "colatitude {v} is off the meridian"
        );
        assert_near!(u, angle);
        assert_near!(v, colatitude);
    }
}

#[test]
fn reversed_curve_divisions_keep_parameters_and_points_together() {
    let range = (0.2, 1.3);
    let arc2 = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point2>::new(), range),
        Matrix3::from_nonuniform_scale(2.0, 0.7),
    )
    .inverse();
    let arc3 = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), range),
        Matrix4::from_nonuniform_scale(2.0, 0.7, 1.0),
    )
    .inverse();
    let (params, points) = arc2.parameter_division((0.3, 1.1), 0.01);
    assert!(params.windows(2).all(|w| w[0] < w[1]));
    for (t, p) in params.into_iter().zip(points) {
        assert_near!(arc2.subs(t), p);
    }
    let (params, points) = arc3.parameter_division((0.3, 1.1), 0.01);
    assert!(params.windows(2).all(|w| w[0] < w[1]));
    for (t, p) in params.into_iter().zip(points) {
        assert_near!(arc3.subs(t), p);
    }
}

#[test]
fn inverted_conic_repeated_cuts_keep_parent_parameters() {
    let circle = TrimmedCurve::new(UnitCircle::<Point3>::new(), (0.4, 5.7));
    let original = Processor::with_transform(
        circle,
        Matrix4::from_translation(Vector3::new(2., -3., 1.))
            * Matrix4::from_nonuniform_scale(2., 3., 1.),
    )
    .inverse();
    let mut first = original;
    let mut rest = first.cut(1.3);
    let last = rest.cut(4.2);
    for (piece, expected) in [(first, (0.4, 1.3)), (rest, (1.3, 4.2)), (last, (4.2, 5.7))] {
        assert_near!(piece.range_tuple().0, expected.0);
        assert_near!(piece.range_tuple().1, expected.1);
        assert_near!(piece.front(), original.subs(expected.0));
        assert_near!(piece.back(), original.subs(expected.1));
        let inverse = piece.inverse();
        assert_near!(inverse.front(), piece.back());
        assert_near!(inverse.back(), piece.front());
        let (params, points) = piece.parameter_division(expected, 0.01);
        assert_near!(params[0], expected.0);
        assert_near!(*params.last().unwrap(), expected.1);
        for (t, point) in params.into_iter().zip(points) {
            assert_near!(point, original.subs(t));
            for hint in [
                SPHint1D::None,
                SPHint1D::Parameter(t),
                SPHint1D::Range(expected.0, expected.1),
            ] {
                assert_near!(piece.search_parameter(point, hint, 100).unwrap(), t);
                assert_near!(piece.search_nearest_parameter(point, hint, 100).unwrap(), t);
            }
        }
        for i in 0..=10 {
            let t = expected.0 + (expected.1 - expected.0) * i as f64 / 10.;
            assert_near!(piece.subs(t), original.subs(t));
            assert_near!(piece.der(t), original.der(t));
            assert_near!(piece.der2(t), original.der2(t));
        }
    }
}
