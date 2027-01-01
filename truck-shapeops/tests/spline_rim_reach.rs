#![cfg(feature = "step-test")]
//! Distance and angle chamfers of captured spline rims, whose ends earlier bevels cut off.
//! Too short an extension misses an end, and a cap folds when it is extended too far.
mod common;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_stepio::r#in::{repair::RepairBudget, Table};

const FIRST: Point3 = Point3::new(
    0.0016523160689549368,
    -0.04998786229170721,
    0.06100003854250511,
);
const SECOND: Point3 = Point3::new(
    0.1345418480245813,
    7.591795543448809e-9,
    0.04303319661622313,
);

fn body() -> Solid {
    let table = Table::from_step(include_str!(
        "fixtures/chamfer-sequence/dist_angle-007.step"
    ))
    .unwrap();
    let solid = table.manifold_solid_brep.values().next().unwrap();
    // The budget for captured inputs. Their vertices lie a little off their edges.
    let budget = RepairBudget {
        vertex: 1.1e-4,
        edge: 5e-6,
    };
    let (solid, _) = table.to_repaired_solid(solid, budget).unwrap();
    let solid = solid.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Solid::extract(solid.unwrap()).unwrap()
}

/// The rim through `point` and the wall that the chamfer is measured on.
fn rim(solid: &Solid, point: Point3) -> (Edge, FaceID) {
    let edge = common::blend::edge_through(&solid.boundaries()[0], point);
    let wall = solid.face_iter().find(|face| {
        matches!(face.surface(), Surface::Extruded(_))
            && face.edge_iter().any(|e| e.id() == edge.id())
    });
    (edge, wall.unwrap().id())
}

/// Where the section through `origin` normal to `tangent` cuts the nearest of `curves`.
fn cut(curves: &[Curve], origin: Point3, tangent: Vector3) -> Option<Point3> {
    let mut found: Vec<Point3> = Vec::new();
    for curve in curves {
        let (a, b) = curve.range_tuple();
        let side = |t: f64| (curve.subs(t) - origin).dot(tangent);
        for i in 0..256 {
            let [mut s, mut t] = [i, i + 1].map(|i| a + (b - a) * i as f64 / 256.);
            if side(s) * side(t) > 0. {
                continue;
            }
            for _ in 0..50 {
                let middle = (s + t) / 2.;
                if side(s) * side(middle) <= 0. {
                    t = middle;
                } else {
                    s = middle;
                }
            }
            found.push(curve.subs(s));
        }
    }
    found
        .into_iter()
        .min_by(|p, q| p.distance2(origin).total_cmp(&q.distance2(origin)))
}

/// How often the mesh encloses `point`. Unlike a ray, this misses none of its tiny triangles.
fn winding(mesh: &PolygonMesh, point: Point3) -> f64 {
    let angle = |[a, b, c]: [Vector3; 3]| {
        let [x, y, z] = [a, b, c].map(|v| v.magnitude());
        let size = x * y * z + a.dot(b) * z + b.dot(c) * x + c.dot(a) * y;
        2. * a.dot(b.cross(c)).atan2(size)
    };
    let triangles = mesh.faces().triangle_iter();
    let angles = triangles.map(|t| angle(t.map(|v| mesh.positions()[v.pos] - point)));
    angles.sum::<f64>() / (4. * std::f64::consts::PI)
}

/// Measures the setback and the angle in sections normal to the original edge.
fn check(solid: &Solid, (edge, wall): (&Edge, FaceID), distance: f64, degrees: f64) -> Solid {
    let case = format!("{distance} at {degrees} degrees");
    let before = serde_json::to_string(&solid.compress()).unwrap();
    let angle = Rad(degrees.to_radians());
    let wire = wire![edge.clone()];
    let result = try_chamfer_solid_along_wire_angle(solid, &wire, wall, distance, angle, 0.001)
        .unwrap_or_else(|error| panic!("{case}: {error:?}"));
    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    let output = result.solid;
    assert!(output.is_geometric_consistent(), "{case}");
    common::assert_topology(&output, &[0]);
    common::assert_mesh_closed(&output, 0.0001);
    let mesh = output.triangulation(0.0001).to_polygon();
    let [bevel] = result.generated_faces.as_slice() else {
        panic!("{case}: expected one bevel")
    };
    let contact = |on_wall: bool| -> Vec<Curve> {
        let supports = solid
            .face_iter()
            .zip(output.face_iter())
            .filter(|(old, _)| {
                old.edge_iter().any(|e| e.id() == edge.id()) && (old.id() == wall) == on_wall
            });
        let (_, support) = supports.into_iter().next().unwrap();
        let shared = bevel
            .edge_iter()
            .filter(|e| support.edge_iter().any(|s| s.id() == e.id()));
        shared.map(|e| e.curve()).collect()
    };
    let (on_wall, on_cap) = (contact(true), contact(false));
    let wall = solid
        .face_iter()
        .find(|f| f.id() == wall)
        .unwrap()
        .oriented_surface();
    let guide = edge.curve();
    let (a, b) = guide.range_tuple();
    let mut sections = 0;
    for i in 1..40 {
        let t = a + (b - a) * i as f64 / 40.;
        let (origin, tangent) = (guide.subs(t), guide.der(t).normalize());
        let [Some(p), Some(q)] = [&on_wall, &on_cap].map(|c| cut(c, origin, tangent)) else {
            continue;
        };
        sections += 1;
        assert!(
            (p.distance(origin) - distance).abs() < 1e-6,
            "{case} at {t}"
        );
        let (u, v) = wall.search_parameter(p, None, 100).unwrap();
        let along = wall.normal(u, v).cross(tangent).normalize();
        let back = along * (origin - p).dot(along).signum();
        let bevel = q - p;
        let measured = (bevel.normalize().dot(back)).acos();
        let error = (measured - degrees.to_radians()) * bevel.magnitude();
        assert!(
            error.abs() < 2e-6,
            "{case} at {t}: {}",
            measured.to_degrees()
        );
        let out = tangent.cross(bevel).normalize();
        let middle = p + bevel / 2.;
        let out = out * (origin - middle).dot(out).signum();
        for (side, expected) in [(-1., 1.), (1., 0.)] {
            let turns = winding(&mesh, middle + out * side * 0.0004);
            assert!((turns - expected).abs() < 1e-6, "{case} at {t}: {turns}");
        }
    }
    assert!(sections >= 30, "{case}: {sections}");
    output
}

#[test]
fn a_rim_builds_at_every_setback() {
    let solid = body();
    let (edge, wall) = rim(&solid, FIRST);
    for distance in [0.0085, 0.0088, 0.009, 0.0095, 0.01] {
        check(&solid, (&edge, wall), distance, 60.);
    }
}

#[test]
fn a_rim_builds_at_every_angle_up_to_its_limit() {
    let solid = body();
    let (edge, wall) = rim(&solid, FIRST);
    for degrees in [54., 59., 65.] {
        check(&solid, (&edge, wall), 0.01, degrees);
    }
    // No point of the cap is at 66 degrees in the sections near one end.
    let before = serde_json::to_string(&solid.compress()).unwrap();
    for wire in [wire![edge.clone()], wire![edge.inverse()]] {
        let angle = Rad(66_f64.to_radians());
        let error = try_chamfer_solid_along_wire_angle(&solid, &wire, wall, 0.01, angle, 0.001);
        assert_eq!(error.unwrap_err().stage, "find_contact");
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}

#[test]
fn the_next_rim_builds_across_the_new_bevel() {
    let solid = body();
    let (edge, wall) = rim(&solid, FIRST);
    let solid = check(&solid, (&edge, wall), 0.01, 60.);
    let (edge, wall) = rim(&solid, SECOND);
    for (distance, degrees) in [
        (0.008, 54.),
        (0.008, 60.),
        (0.006, 60.),
        (0.003378, 31.0846),
    ] {
        check(&solid, (&edge, wall), distance, degrees);
        check(&solid, (&edge.inverse(), wall), distance, degrees);
    }
}
