mod common;
use truck_modeling::*;
#[test]
fn countersunk_thread() {
    let body = Solid::extract(
        serde_json::from_str(include_str!("fixtures/thread-countersink/body.truck")).unwrap(),
    )
    .unwrap();
    let raw = truck_shapeops::thread::thread_groove_profile(
        truck_shapeops::thread::ThreadGroove {
            origin: Point3::new(10.0, 10.0, 3.0),
            axis: Vector3::unit_z(),
            radius: 13.4 - 10.0,
            depth: 0.6,
            pitch: 2.0,
            length: 7.4,
            internal: true,
            left_handed: false,
        },
        45.0,
        0.4,
    )
    .unwrap();
    let slab = primitive::cuboid(BoundingBox::from_iter([
        Point3::new(-12.0, -12.0, 0.0),
        Point3::new(12.0, 12.0, 8.4 - 5.0),
    ]));
    let slab = builder::transformed(
        &slab,
        Matrix4::from_cols(
            Vector3::unit_y().extend(0.0),
            (-Vector3::unit_x()).extend(0.0),
            Vector3::unit_z().extend(0.0),
            Point3::new(10.0, 10.0, 5.0).to_homogeneous(),
        ),
    );
    let cutter = truck_shapeops::try_and(&raw, &slab, 0.01).unwrap();
    let mut times = Vec::new();
    let mut result = None;
    for _ in 0..7 {
        let start = std::time::Instant::now();
        result = Some(truck_shapeops::try_subtract(&body, &cutter, 0.01));
        times.push(start.elapsed());
    }
    times.sort();
    eprintln!("boolean median (7 runs): {:?}", times[3]);
    let result = result.unwrap().unwrap();
    assert!(result.is_geometric_consistent());
    let pi = std::f64::consts::PI;
    let r: f64 = 3.4;
    let bore = pi * (r * r * 3.4 + 1.6 / 3.0 * (25.0 + 5.0 * r + r * r));
    // At every height the helix occupies 2*w(r)/pitch of the full circle,
    // where w(r) = 0.2 + (4-r) is the profile's axial half-width.
    let primitive = |r: f64| 4.2 * r * r - 2.0 / 3.0 * r.powi(3);
    let thread = 3.4 * pi * (primitive(4.0) - primitive(r));
    common::assert_solid(&result, 24000.0 - bore - thread, &[0], 0.01);
}
