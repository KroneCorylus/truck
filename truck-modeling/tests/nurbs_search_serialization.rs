use truck_modeling::*;

#[test]
fn prepared_surface_search_does_not_change_serialization() {
    let surface = NurbsSurface::new(BSplineSurface::new(
        (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
        vec![
            vec![Vector4::new(1., 0., 0., 1.), Vector4::new(1., 0., 2., 1.)],
            vec![Vector4::new(1., 1., 0., 1.), Vector4::new(1., 1., 2., 1.)],
            vec![Vector4::new(0., 1., 0., 1.), Vector4::new(0., 1., 2., 1.)],
        ],
    ));
    let before = serde_json::to_value(&surface).unwrap();
    assert_eq!(
        before,
        serde_json::to_value(surface.non_rationalized()).unwrap()
    );
    let point = surface.subs(0.3, 0.4);
    let parameter = surface.search_parameter(point, None, 100).unwrap();
    assert_eq!(before, serde_json::to_value(&surface).unwrap());
    let decoded: NurbsSurface<Vector4> = serde_json::from_value(before).unwrap();
    assert_eq!(decoded, surface);
    assert_eq!(decoded.search_parameter(point, None, 100), Some(parameter));
}

#[test]
fn prepared_bspline_search_does_not_change_serialization() {
    let lower = BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Point3::new(1., 0., 0.),
            Point3::new(1., 1., 0.),
            Point3::new(0., 1., 0.),
        ],
    );
    let surface = BSplineSurface::homotopy(
        lower.clone(),
        lower.transformed(Matrix4::from_translation(Vector3::unit_z())),
    );
    let before = serde_json::to_value(&surface).unwrap();
    assert_eq!(before.as_object().unwrap().len(), 2);
    let point = surface.subs(0.3, 0.4);
    let parameter = surface.search_parameter(point, None, 100).unwrap();
    assert_eq!(before, serde_json::to_value(&surface).unwrap());
    let decoded: BSplineSurface<Point3> = serde_json::from_value(before).unwrap();
    assert_eq!(decoded, surface);
    assert_eq!(decoded.search_parameter(point, None, 100), Some(parameter));
}
