//! Rims of round pockets and posts, rounded by a ball that nearly or exactly fills the cylinder.
//! Exactly filled, the flat face shrinks to a point, which needs a face without that contact.

mod common;
use common::*;
use std::f64::consts::PI;
use truck_base::diagnostics::Code;
use truck_modeling::*;
use truck_shapeops::fillet::try_fillet_solid_along_wire;

const POCKET_FLOOR: f64 = 3.;

/// A turned block with a blind pocket, or a post, in units of its `radius`. Returns the closed
/// rim to round and the volume before.
fn rim(pocket: bool, radius: f64, segments: usize) -> (Solid, Wire, f64) {
    let circle = |height: f64| {
        let start = builder::vertex(Point3::new(radius, 0., height * radius));
        let center = Point3::new(0., 0., height * radius);
        let wire = builder::rsweep(&start, center, Vector3::unit_z(), Rad(7.), segments);
        builder::try_attach_plane(&[wire]).unwrap()
    };
    let up = |height: f64| Vector3::new(0., 0., height * radius);
    let post = PI * radius.powi(3);
    let (solid, height, volume) = if pocket {
        let corner = Point3::new(2. * radius, 2. * radius, 5. * radius);
        let block = modeling::cuboid(Point3::new(-corner.x, -corner.y, 0.), corner);
        let mut tool: Solid = builder::tsweep(&circle(POCKET_FLOOR), up(4.));
        tool.not();
        let cut = truck_shapeops::try_and(&block, &tool, 0.001 * radius).unwrap();
        (cut, POCKET_FLOOR, 80. * radius.powi(3) - 2. * post)
    } else {
        (builder::tsweep(&circle(0.), up(4.)), 4., 4. * post)
    };
    let placement = Matrix4::from_translation(Vector3::new(4., -3., 7.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7));
    let solid = builder::transformed(&solid, placement);
    let back = placement.invert().unwrap();
    let on_rim = |v: &Vertex| {
        let p = back.transform_point(v.point());
        (p.z - height * radius).abs() < 1e-6 * radius && p.x.hypot(p.y) < 1.1 * radius
    };
    let wire = solid
        .face_iter()
        .flat_map(|face| face.boundaries())
        .find(|wire| wire.vertex_iter().all(|v| on_rim(&v)))
        .unwrap();
    (solid, wire, volume)
}

/// Volume between the rim and the ball that rounds it.
fn corner_volume(radius: f64, ball: f64) -> f64 {
    let area = ball * ball * (1. - PI / 4.);
    let inset = ball * (10. - 3. * PI) / (12. - 3. * PI);
    2. * PI * area * (radius - inset)
}

#[test]
fn a_ball_that_fills_the_cylinder_is_refused() {
    for pocket in [true, false] {
        for radius in [2., 4., 37.5] {
            for segments in [2, 5] {
                let (solid, wire, _) = rim(pocket, radius, segments);
                let before = serde_json::to_string(&solid.compress()).unwrap();
                for ball in [radius, radius * (1. + 1e-10), radius * 1.005] {
                    let error = try_fillet_solid_along_wire(&solid, &wire, ball, 0.002 * radius)
                        .expect_err("the flat face has no room for a contact");
                    let case =
                        format!("pocket {pocket}, R = {radius}, {segments} arcs, r = {ball}");
                    assert_eq!(error.code, Code::BlendConstructionFailed, "{case}: {error}");
                }
                assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
            }
        }
    }
}

#[test]
fn a_smaller_ball_leaves_a_flat_face() {
    for (pocket, radius, gap) in [
        (true, 2., 0.1),
        (true, 2., 0.01),
        (false, 2., 0.01),
        (false, 2., 1e-4),
        (false, 3000., 1e-7),
        (false, 3000., 1e-8),
    ] {
        let (solid, wire, volume) = rim(pocket, radius, 5);
        let ball = radius * (1. - gap);
        let tol = 0.002 * radius;
        let result = try_fillet_solid_along_wire(&solid, &wire, ball, tol)
            .unwrap_or_else(|error| panic!("pocket {pocket}, R = {radius}, gap {gap}: {error}"));
        let change = corner_volume(radius, ball) * if pocket { 1. } else { -1. };
        assert_solid(&result.solid, volume + change, &[0], tol);
    }
}
