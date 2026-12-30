mod common;
use common::{
    assert_solid,
    modeling::{cuboid, cylinder},
};
use truck_modeling::*;

fn operands(family: &str, separation: f64) -> (Solid, Solid, f64, f64, f64) {
    match family {
        "app" => {
            let compressed: CompressedSolid =
                serde_json::from_str(include_str!("fixtures/app-contact-block.json")).unwrap();
            let a = Solid::extract(compressed).unwrap();
            let b = builder::translated(&a, Vector3::new(60. + separation, 0., 0.));
            (a, b, 24000., 24000., (-separation).max(0.) * 400.)
        }
        "tangent_cylinder" => {
            let a = cuboid(Point3::new(-6., -3., -1.), Point3::new(0., 3., 4.));
            let b = cylinder(
                Point3::new(2. + separation, 0., 0.),
                Vector3::unit_z(),
                2.,
                3.,
            );
            let d = (-separation).max(0.);
            let q = d / 2.;
            let theta = 2. * (q / 2.).sqrt().asin();
            let segment = 4. * (theta - (2. * theta).sin() / 2.);
            (a, b, 180., 12. * std::f64::consts::PI, 3. * segment)
        }
        "aligned" => {
            let a = cuboid(Point3::origin(), Point3::new(60., 40., 10.));
            let b = builder::translated(&a, Vector3::new(60. + separation, 0., 0.));
            (a, b, 24000., 24000., (-separation).max(0.) * 400.)
        }
        "rotated" => {
            // Rotating about the contact edge makes a triangular penetration wedge.
            let angle: f64 = 0.01;
            let a = cuboid(Point3::new(-60., -50., 0.), Point3::new(0., 50., 10.));
            let b = cuboid(Point3::origin(), Point3::new(60., 40., 10.));
            let b = builder::rotated(&b, Point3::origin(), Vector3::unit_z(), Rad(-angle));
            let b = builder::translated(&b, Vector3::new(separation, 0., 0.));
            let d = (-separation).max(0.);
            (
                a,
                b,
                60000.,
                24000.,
                5. * d * d / (angle.sin() * angle.cos()),
            )
        }
        "cylinder" => {
            let a = cuboid(Point3::new(-3., -3., -2.), Point3::new(3., 3., 0.));
            let b = cylinder(Point3::new(0., 0., separation), Vector3::unit_z(), 2., 3.);
            (
                a,
                b,
                72.,
                12. * std::f64::consts::PI,
                (-separation).max(0.) * 4. * std::f64::consts::PI,
            )
        }
        _ => unreachable!(),
    }
}

// Divergence theorem with F=(0,0,z): vertical walls contribute zero. Integrating
// each horizontal cap's exact boundary avoids chord error on very thin circular segments.
fn prism_volume(solid: &Solid) -> f64 {
    solid
        .face_iter()
        .filter_map(|face| {
            let Surface::Plane(plane) = face.surface() else {
                return None;
            };
            if plane.normal().z.abs() < 0.99 {
                return None;
            }
            let origin = face.boundaries()[0].front_vertex().unwrap().point();
            let area: f64 = face
                .boundaries()
                .iter()
                .flatten()
                .map(|edge| {
                    let curve = edge.oriented_curve();
                    let (a, b) = curve.range_tuple();
                    let n = 512;
                    let h = (b - a) / n as f64;
                    let value = |i| {
                        let t = a + h * i as f64;
                        let p = curve.subs(t) - origin;
                        let d = curve.der(t);
                        p.x * d.y - p.y * d.x
                    };
                    let sum = value(0)
                        + value(n)
                        + (1..n)
                            .map(|i| value(i) * if i % 2 == 0 { 2. } else { 4. })
                            .sum::<f64>();
                    h * sum / 6.
                })
                .sum();
            Some(origin.z * area)
        })
        .sum()
}

fn check(family: &str, separation: f64, operation: &str) {
    let (a, b, va, vb, overlap) = operands(family, separation);
    let result = match operation {
        "and" => truck_shapeops::try_and(&a, &b, 0.01),
        "or" => truck_shapeops::try_or(&a, &b, 0.01),
        "subtract" => truck_shapeops::try_subtract(&a, &b, 0.01),
        _ => unreachable!(),
    };
    let result = result.unwrap();
    let volume = match operation {
        "and" => overlap,
        "or" => va + vb - overlap,
        _ => va - overlap,
    };
    let exact = prism_volume(&result);
    let volume_error = if operation == "and" && overlap > 0. {
        overlap * 1e-5
    } else {
        1e-8
    };
    assert!(
        (exact - volume).abs() <= volume_error,
        "boundary flux {exact} != analytic {volume}"
    );
    // Pure edge contact leaves two components; face contact fuses them.
    let genera = match operation {
        "and" if separation >= 0. => vec![],
        "or" if separation > 0.
            || (separation == 0. && matches!(family, "rotated" | "tangent_cylinder")) =>
        {
            vec![0, 0]
        }
        _ => vec![0],
    };
    let mesh_tol = if family == "tangent_cylinder" {
        1e-6
    } else {
        0.001
    };
    assert_solid(&result, volume, &genera, mesh_tol);
    if !matches!(family, "cylinder" | "tangent_cylinder") {
        use truck_meshalgo::prelude::*;
        let measured = result.triangulation(0.001).to_polygon().volume();
        assert!(
            (measured - volume).abs() < 1e-8,
            "volume {measured} != {volume}"
        );
    }
}

macro_rules! cases {
    ($name:ident, $family:literal, $sep:expr) => {
        mod $name {
            use super::*;
            #[test]
            fn and() { check($family, $sep, "and"); }
            #[test]
            fn or() { check($family, $sep, "or"); }
            #[test]
            fn subtract() { check($family, $sep, "subtract"); }
        }
    };
}
macro_rules! family {
    ($name:ident, $family:literal) => {
        mod $name {
            use super::*;
            cases!(gap_2, $family, 1e-2);
            cases!(gap_4, $family, 1e-4);
            cases!(gap_6, $family, 1e-6);
            cases!(touch, $family, 0.);
            cases!(overlap_2, $family, -1e-2);
            cases!(overlap_4, $family, -1e-4);
            cases!(overlap_6, $family, -1e-6);
        }
    };
}
family!(aligned, "aligned");
family!(rotated, "rotated");
family!(cylinder, "cylinder");

family!(app, "app");
family!(tangent_cylinder, "tangent_cylinder");

#[test]
fn planar_roundoff_uses_the_same_identity_for_supports_and_boundaries() {
    for offset in [-1e-11, 1e-11] {
        let (a, b, _, _, _) = operands("aligned", offset);
        let result = truck_shapeops::try_or(&a, &b, 0.01).unwrap();
        assert_solid(&result, 48000., &[0], 0.001);
        assert_eq!(
            truck_shapeops::try_solid_components(&result, 0.01)
                .unwrap()
                .len(),
            1
        );
    }
}

#[test]
fn rib_joins_a_slot_wall_carrying_solver_roundoff() {
    // The rib and wall planes agree only to about 1e-11, less than the contact identity but
    // more than the roundoff of their triangle intersections.
    let operands: [CompressedSolid; 2] =
        serde_json::from_str(include_str!("fixtures/rib-on-slot-wall.json")).unwrap();
    let [stock, rib] = operands.map(|solid| Solid::extract(solid).unwrap());
    let result = truck_shapeops::try_or(&stock, &rib, 0.01).unwrap();
    let expected = 10. * (112. + 36. * std::f64::consts::PI) + 240.;
    assert_solid(&result, expected, &[1], 0.001);
}
