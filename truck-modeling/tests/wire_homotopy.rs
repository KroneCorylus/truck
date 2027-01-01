//! The ruled shell between two wires, and the curves it has no NURBS surface for.

use truck_modeling::{errors::Error, *};

/// A quarter of a circle of radius 2 at height `z`.
fn arc(z: f64) -> Edge {
    let at = |t: f64| Point3::new(2.0 * t.cos(), 2.0 * t.sin(), z);
    let [a, b] = [0.0, std::f64::consts::FRAC_PI_2].map(|t| builder::vertex(at(t)));
    builder::circle_arc(&a, &b, at(std::f64::consts::FRAC_PI_4))
}

/// `arc` as the intersection of its plane with its cylinder, and as a curve on that cylinder.
fn without_nurbs_form(arc: &Edge) -> [Edge; 2] {
    let circle = arc.curve();
    let (a, b) = circle.range_tuple();
    let ends = [circle.subs(a), circle.subs((a + b) / 2.0), circle.subs(b)];
    let wall: Face = builder::tsweep(arc, Vector3::unit_z());
    let (z, x, y) = (ends[0].z, Vector3::unit_x(), Vector3::unit_y());
    let level = Point3::new(0.0, 0.0, z);
    let leader = BSplineCurve::new(KnotVec::from(vec![0.0, 0.0, 0.5, 1.0, 1.0]), ends.into());
    let plane = Plane::new(level, level + x, level + y).into();
    let intersection = IntersectionCurve::new(plane, wall.surface(), leader);
    let line = BSplineCurve::new(
        KnotVec::bezier_knot(1),
        vec![Point2::new(a, 0.0), Point2::new(b, 0.0)],
    );
    let on_wall = PCurve::new(line, wall.surface());
    [intersection.into(), on_wall.to_same_geometry()].map(|curve: Curve| {
        assert!(curve.subs(curve.range_tuple().0).near(&ends[0]));
        assert!(curve.subs(curve.range_tuple().1).near(&ends[2]));
        Edge::new(arc.front(), arc.back(), curve)
    })
}

#[test]
fn a_curve_without_a_nurbs_form_is_refused_on_either_side() {
    let (low, high) = (arc(0.0), arc(3.0));
    let line = builder::line(high.front(), high.back());
    let ruled = |from: &Edge, to: &Edge| -> Result<Shell> {
        builder::try_wire_homotopy(&wire![from.clone()], &wire![to.clone()])
    };
    // Halfway along, the ruling runs from radius 2 at height 0 to `radius` at height 3.
    for (top, radius) in [(&high, 2.0), (&line, 2f64.sqrt())] {
        for (from, to) in [(&low, top), (top, &low)] {
            let shell = ruled(from, to).unwrap();
            assert!(shell.is_geometric_consistent());
            for v in [0.0, 0.3, 0.5, 1.0] {
                let p = shell[0].surface().subs(0.5, v);
                let expected = 2.0 + (radius - 2.0) * p.z / 3.0;
                assert!((p.x.hypot(p.y) - expected).abs() < 1e-9, "{p:?}");
                assert!(
                    (p.x - p.y).abs() < 1e-9 && (0.0..=3.0).contains(&p.z),
                    "{p:?}"
                );
            }
        }
    }
    for edge in without_nurbs_form(&low) {
        for top in [&high, &line] {
            assert_eq!(ruled(&edge, top).unwrap_err(), Error::NoNurbsForm);
            assert_eq!(ruled(top, &edge).unwrap_err(), Error::NoNurbsForm);
        }
    }
}
