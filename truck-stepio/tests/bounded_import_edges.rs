use ruststep::{ast::DataSection, tables::EntityTable};
use truck_stepio::r#in::{step_geometry::*, EdgeCurve, EdgeCurveHolder, Table};

fn edge(entity: &str, p: Point3, q: Point3, reversed: bool) -> EdgeCurve {
    let (p, q, sense) = if reversed {
        (q, p, ".F.")
    } else {
        (p, q, ".T.")
    };
    let source = format!(
        "DATA;{entity}
        #2=CARTESIAN_POINT('',(1.,0.,0.));
        #3=CARTESIAN_POINT('',(1.,1.,0.));
        #4=CARTESIAN_POINT('',(0.,1.,0.));
        #5=CARTESIAN_POINT('',({},{},{}));
        #6=CARTESIAN_POINT('',({},{},{}));
        #7=VERTEX_POINT('',#5); #8=VERTEX_POINT('',#6);
        #9=EDGE_CURVE('',#7,#8,#1,{sense}); ENDSEC;",
        p.x, p.y, p.z, q.x, q.y, q.z
    );
    let data: DataSection = source.parse().unwrap();
    EntityTable::<EdgeCurveHolder>::get_owned(&Table::from_data_section(&data), 9).unwrap()
}

fn spline(rational: bool) -> (&'static str, NurbsCurve<Vector4>) {
    let weight = if rational { 0.5_f64.sqrt() } else { 1. };
    let entity = if rational {
        "#1=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#2,#3,#4),.UNSPECIFIED.,.F.,.F.)
        B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.)
        CURVE() GEOMETRIC_REPRESENTATION_ITEM()
        RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.)) REPRESENTATION_ITEM(''));"
    } else {
        "#1=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#3,#4),.UNSPECIFIED.,.F.,.F.,
        (3,3),(0.,1.),.UNSPECIFIED.);"
    };
    (
        entity,
        NurbsCurve::new(BSplineCurve::new(
            KnotVec::bezier_knot(2),
            vec![
                Vector4::new(1., 0., 0., 1.),
                Vector4::new(weight, weight, 0., weight),
                Vector4::new(0., 1., 0., 1.),
            ],
        )),
    )
}

#[test]
fn spline_edges_trim_to_vertices_in_both_dimensions_and_senses() {
    for rational in [false, true] {
        let (entity, original) = spline(rational);
        for (a, b) in [(0.2, 0.8), (0., 0.6), (0.4, 1.)] {
            for reversed in [false, true] {
                let edge = edge(entity, original.subs(a), original.subs(b), reversed);
                let c2 = edge.parse_curve2d().unwrap();
                let c3 = edge.parse_curve3d().unwrap();
                assert!(
                    (c2.range_tuple().0 - a).abs() < 1e-8 && (c2.range_tuple().1 - b).abs() < 1e-8
                );
                assert!(
                    (c3.range_tuple().0 - a).abs() < 1e-8 && (c3.range_tuple().1 - b).abs() < 1e-8
                );
                for i in 0..=32 {
                    let t = a + (b - a) * i as f64 / 32.;
                    let u = if reversed { a + b - t } else { t };
                    let expected = original.subs(u);
                    assert!(c3.subs(t).distance(expected) < 1e-8);
                    assert!(c2.subs(t).distance(Point2::new(expected.x, expected.y)) < 1e-8);
                    for n in 1..=2 {
                        let d =
                            original.der_n(n, u) * if reversed && n % 2 == 1 { -1. } else { 1. };
                        assert!(c3.der_n(n, t).distance(d) < 1e-7);
                        assert!(c2.der_n(n, t).distance(Vector2::new(d.x, d.y)) < 1e-7);
                    }
                }
            }
        }
    }
}

#[test]
fn small_spline_edges_trim_far_from_the_origin() {
    let corners = [(1., 0., 0.), (1., 1., 0.), (0., 1., 0.)];
    let points = corners.map(|p| Point3::new(1000., -2000., 500.) + Vector3::from(p) * 0.02);
    let [p, q, r] = points.map(|p| format!("CARTESIAN_POINT('',({},{},{}))", p.x, p.y, p.z));
    let entity = format!(
        "#1=B_SPLINE_CURVE_WITH_KNOTS('',2,(#10,#11,#12),.UNSPECIFIED.,.F.,.F.,
        (3,3),(0.,1.),.UNSPECIFIED.); #10={p}; #11={q}; #12={r};"
    );
    let original = BSplineCurve::new(KnotVec::bezier_knot(2), points.to_vec());
    for (a, b) in [(0.2, 0.8), (0.05, 0.6), (0.37, 0.93)] {
        for reversed in [false, true] {
            let edge = edge(&entity, original.subs(a), original.subs(b), reversed);
            for curve in [
                edge.parse_curve3d().unwrap(),
                edge.parse_curve3d_with_tolerance(1e-5).unwrap(),
            ] {
                let (from, to) = curve.range_tuple();
                for i in 0..=32 {
                    let s = i as f64 / 32.;
                    let t = if reversed { 1. - s } else { s };
                    let expected = original.subs(a + (b - a) * t);
                    assert!(curve.subs(from + (to - from) * s).distance(expected) < 1e-10);
                }
            }
        }
    }
}

#[test]
fn edges_on_small_revolved_surfaces_are_located_far_from_the_origin() {
    for scale in [0., 1., 1e3] {
        let center = Point3::new(1000. * scale, -2000. * scale, 500. * scale);
        let on_torus = |angle: f64, t: f64| {
            let radius = 0.015 + 0.004 * t.cos();
            center + Vector3::new(radius * angle.cos(), radius * angle.sin(), 0.004 * t.sin())
        };
        let Point3 { x, y, z } = center;
        let entity = format!(
            "#1=PCURVE('',#10,#20);
            #10=SURFACE_OF_REVOLUTION('',#11,#12); #11=CIRCLE('',#13,0.004);
            #12=AXIS1_PLACEMENT('',#14,#15); #13=AXIS2_PLACEMENT_3D('',#16,#17,#18);
            #14=CARTESIAN_POINT('',({x},{y},{z})); #15=DIRECTION('',(0.,0.,1.));
            #16=CARTESIAN_POINT('',({},{y},{z}));
            #17=DIRECTION('',(0.,-1.,0.)); #18=DIRECTION('',(1.,0.,0.));
            #20=DEFINITIONAL_REPRESENTATION('',(#21),#22);
            #21=LINE('',#23,#24); #23=CARTESIAN_POINT('',(0.5,1.));
            #24=VECTOR('',#25,1.); #25=DIRECTION('',(1.,1.));
            #22=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT()
            REPRESENTATION_CONTEXT('',''));",
            x + 0.015
        );
        for reversed in [false, true] {
            let edge = edge(&entity, on_torus(0.5, 1.), on_torus(2.5, 3.), reversed);
            let curve = edge.parse_curve3d().unwrap();
            let (a, b) = curve.range_tuple();
            for i in 0..=32 {
                let s = i as f64 / 32.;
                let t = if reversed { 2. - 2. * s } else { 2. * s };
                let expected = on_torus(0.5 + t, 1. + t);
                assert!(curve.subs(a + (b - a) * s).distance(expected) < 1e-8);
            }
        }
    }
}

#[test]
fn bounded_edges_reject_unmatched_and_reversed_parameter_intervals() {
    let (entity, original) = spline(false);
    for (p, q) in [
        (Point3::new(5., 5., 0.), original.subs(0.8)),
        (original.subs(0.2), Point3::new(5., 5., 0.)),
        (original.subs(0.8), original.subs(0.2)),
    ] {
        let edge = edge(entity, p, q, false);
        assert!(edge.parse_curve2d().is_err());
        assert!(edge.parse_curve3d().is_err());
    }
}

#[test]
fn full_closed_spline_edges_keep_distinct_endpoint_parameters() {
    let entity="#1=B_SPLINE_CURVE_WITH_KNOTS('',3,(#2,#3,#4,#2),.UNSPECIFIED.,.T.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);";
    for reversed in [false, true] {
        let edge = edge(
            entity,
            Point3::new(1., 0., 0.),
            Point3::new(1., 0., 0.),
            reversed,
        );
        let curve = edge.parse_curve3d().unwrap();
        assert_eq!(curve.range_tuple(), (0., 1.));
        assert!(curve.front().near(&curve.back()));
        assert!(curve.subs(0.5).distance(curve.front()) > 0.5);
        let curve = edge.parse_curve2d().unwrap();
        assert_eq!(curve.range_tuple(), (0., 1.));
        assert!(curve.front().near(&curve.back()));
        assert!(curve.subs(0.5).distance(curve.front()) > 0.5);
    }
}

#[test]
fn polyline_edges_trim_inside_one_or_multiple_segments() {
    for (p, q) in [
        (Point3::new(1., 0.2, 0.), Point3::new(1., 0.8, 0.)),
        (Point3::new(1., 0.2, 0.), Point3::new(0.3, 1., 0.)),
    ] {
        for reversed in [false, true] {
            let edge = edge("#1=POLYLINE('',(#2,#3,#4));", p, q, reversed);
            let (p, q) = if reversed { (q, p) } else { (p, q) };
            let curve = edge.parse_curve3d().unwrap();
            assert!(curve.front().near(&p) && curve.back().near(&q));
            let curve = edge.parse_curve2d().unwrap();
            assert!(
                curve.front().near(&Point2::new(p.x, p.y))
                    && curve.back().near(&Point2::new(q.x, q.y))
            );
        }
    }
}

#[test]
fn explicit_endpoint_allowance_preserves_geometry_and_rejects_excess() {
    let (entity, original) = spline(false);
    let p = original.subs(0.2) + Vector3::new(0.0, 0.0, 3e-5);
    let q = original.subs(0.8);
    let e = edge(entity, p, q, false);
    assert!(e.parse_curve3d().is_err());
    let curve = e.parse_curve3d_with_tolerance(5e-5).unwrap();
    assert!((curve.front().distance(p) - 3e-5).abs() < 1e-8);
    for i in 0..=16 {
        let (a, b) = curve.range_tuple();
        let t = a + (b - a) * i as f64 / 16.0;
        assert!(curve.subs(t).distance(original.subs(t)) < 1e-10);
    }
    assert!(e.parse_curve3d_with_tolerance(2e-5).is_err());
    assert!(e.parse_curve3d_with_tolerance(f64::NAN).is_err());
}

#[test]
fn length_uncertainty_keeps_its_unit_and_rejects_nonpositive_values() {
    for value in ["2.E-5", "0.", "-2.E-5"] {
        let data: DataSection = format!(
            "DATA;#1=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({value}),#42,'','');ENDSEC;"
        )
        .parse()
        .unwrap();
        let table = Table::from_data_section(&data);
        if value == "2.E-5" {
            assert_eq!(table.length_uncertainties, vec![(2e-5, 42)]);
            assert!(table.errors.is_empty());
        } else {
            assert!(table.length_uncertainties.is_empty());
            assert_eq!(table.errors.len(), 1);
        }
    }
}
