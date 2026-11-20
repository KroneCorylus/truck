use proptest::{prelude::*, property_test};
use truck_geometry::prelude::*;
use truck_geotrait::polynomial::*;

fn assert_derivative_close(a: Vector3, b: Vector3) -> std::result::Result<(), TestCaseError> {
    for i in 0..3 {
        // Degree-50 compositions can have derivatives of order 1e9. Account for
        // rounding in the two evaluation orders without changing geometry tolerance.
        let allowed = TOLERANCE + 128.0 * f64::EPSILON * a[i].abs().max(b[i].abs());
        prop_assert!(
            (a[i] - b[i]).abs() <= allowed,
            "{a:?} versus {b:?}, allowance {allowed}"
        );
    }
    Ok(())
}

fn exec_pcurve_derivation(
    curve_coef: &[[f64; 2]],
    surface_ucoef: &[[f64; 3]],
    surface_vcoef: &[[f64; 3]],
    n: usize,
    t: f64,
) -> std::result::Result<(), TestCaseError> {
    let curve_coef = curve_coef.iter().map(|&p| Vector2::from(p)).collect();
    let curve = PolynomialCurve::<Point2>(curve_coef);

    let surface_ucoef = surface_ucoef.iter().map(|&p| Vector3::from(p)).collect();
    let surface_vcoef = surface_vcoef.iter().map(|&p| Vector3::from(p)).collect();
    let ucurve = PolynomialCurve::<Point3>(surface_ucoef);
    let vcurve = PolynomialCurve::<Point3>(surface_vcoef);
    let surface = PolynomialSurface::by_tensor(ucurve, vcurve);

    let pcurve0 = PCurve::new(curve, surface);
    let pcurve1 = pcurve0.surface().composite(pcurve0.curve());

    assert_derivative_close(pcurve0.der_n(n, t), pcurve1.der_n(n, t))?;

    let ders0 = (0..=n).map(|i| pcurve0.der_n(i, t)).collect::<Vec<_>>();

    let ders1 = pcurve0.ders(n, t);

    prop_assert_eq!(ders0.len(), ders1.len());

    for (v0, v1) in ders0.into_iter().zip(&*ders1) {
        assert_derivative_close(v0, *v1)?;
    }
    Ok(())
}

#[property_test]
fn pcurve_derivation(
    #[strategy = prop::array::uniform6(prop::array::uniform2(-1f64..=1.0))] curve_coef: [[f64; 2];
        6],
    #[strategy = 1usize..6] curve_degree: usize,
    #[strategy = prop::array::uniform6(prop::array::uniform3(-1f64..=1.0))] surface_ucoef: [[f64; 3];
        6],
    #[strategy = prop::array::uniform6(prop::array::uniform3(-1f64..=1.0))] surface_vcoef: [[f64; 3];
        6],
    #[strategy = 1usize..6] surface_udegree: usize,
    #[strategy = 1usize..6] surface_vdegree: usize,
    #[strategy = 0usize..=5] n: usize,
    #[strategy = -1f64..=1.0] t: f64,
) {
    exec_pcurve_derivation(
        &curve_coef[..=curve_degree],
        &surface_ucoef[..=surface_udegree],
        &surface_vcoef[..=surface_vdegree],
        n,
        t,
    )?;
}

#[test]
fn large_fifth_derivative_matches_analytic_polynomial() {
    let curve = PolynomialCurve::<Point2>(
        [
            [0., 0.],
            [0., 0.],
            [0., 0.6134677748517301],
            [0.508299564127126, 0.9819011403611299],
            [-0.37024697194742484, -0.933202768048588],
            [0.8612228964410131, 0.4644466547997221],
        ]
        .map(Vector2::from)
        .into(),
    );
    let mut u = vec![Vector3::zero(); 5];
    u[4].y = -0.6841706810781782;
    let mut v = vec![Vector3::zero(); 6];
    v[5].y = 0.5352710734426739;
    let surface =
        PolynomialSurface::by_tensor(PolynomialCurve::<Point3>(u), PolynomialCurve::<Point3>(v));
    let pcurve = PCurve::new(curve, surface);
    let t = -0.9907205852407387;
    // d5/dt5 of -0.6841706810781782 * 0.5352710734426739 * u(t)^4 * v(t)^5,
    // evaluated at the exact binary64 inputs using 100-digit decimal arithmetic.
    let expected = Vector3::new(0., -2_829_663_063.761_869, 0.);
    for actual in [
        pcurve.der_n(5, t),
        pcurve.ders(5, t)[5],
        pcurve.surface().composite(pcurve.curve()).der_n(5, t),
    ] {
        assert_eq!(actual.x, 0.);
        assert_eq!(actual.z, 0.);
        assert!((actual.y - expected.y).abs() <= 8.0 * f64::EPSILON * expected.y.abs());
    }
}
