//! NVIDIA usd-brep v2.0.0, tests/prog_test/src.
use super::*;
use common::blend::edge_through;
use truck_shapeops::{fillet::try_fillet_solid_edges_with_radii, local::try_delete_faces};

// smFeatureTest.cpp, sm_RunDefeatureCase. Select by position before blending
// and by the operation's face history after it, including corner patches.
fn restore(sharp: Solid, picks: &[([f64; 3], f64)], volume: f64) {
    check(&sharp, volume, &[0], TOL);
    let edges: Vec<_> = picks
        .iter()
        .map(|&(p, r)| (edge_through(&sharp.boundaries()[0], p.into()).id(), r))
        .collect();
    let blend =
        try_fillet_solid_edges_with_radii(&sharp, &edges, TOL).expect("construct the fillet");
    let sources: Vec<_> = sharp.face_iter().map(Face::id).collect();
    let positions = blend.modified_faces.iter().map(|(id, face)| {
        assert!(blend.solid.face_iter().any(|f| f.id() == face.id()));
        sources
            .iter()
            .position(|src| src == id)
            .expect("unknown modified face")
    });
    assert!(positions.is_sorted(), "modified faces out of input order");
    for id in &sources {
        assert!(
            blend.solid.face_iter().any(|f| f.id() == *id)
                || blend.modified_faces.iter().any(|(src, _)| src == id),
            "lost source face"
        );
    }
    common::assert_topology(&blend.solid, &[0]);
    common::assert_mesh_closed(&blend.solid, TOL);
    let remove: Vec<_> = blend.generated_faces.iter().map(Face::id).collect();
    assert!(!remove.is_empty());
    let result = try_delete_faces(&blend.solid, &remove).expect("restore the sharp part");
    check(&result, volume, &[0], TOL);
    for v in sharp.vertex_iter() {
        assert!(
            result.vertex_iter().any(|w| w.point().near(&v.point())),
            "missing restored corner {:?}",
            v.point()
        );
    }
}

#[test]
fn defeature_one_blend() { restore(block(20., 12., 8.), &[([20., 6., 8.], 2.)], 1920.); }
#[cfg(feature = "kernel-reference")]
mod connected_blends {
    use super::*;
    #[test]
    fn defeature_corner() {
        restore(
            block(20., 12., 8.),
            &[
                ([20., 6., 8.], 2.),
                ([10., 12., 8.], 2.),
                ([20., 12., 4.], 2.),
            ],
            1920.,
        );
    }
    #[test]
    fn defeature_mixed_radii() {
        restore(
            block(20., 12., 8.),
            &[([20., 6., 8.], 2.), ([10., 12., 8.], 1.)],
            1920.,
        );
    }
    #[test]
    fn defeature_closed_rim() {
        let part = cylinder(Point3::origin(), Vector3::unit_z(), 6., 8.);
        restore(part, &[([6., 0., 8.], 2.), ([-6., 0., 8.], 2.)], 288. * PI);
    }
    #[test]
    fn defeature_boss_loop() {
        let boss = cuboid(Point3::new(5., 3., 8.), Point3::new(15., 9., 12.));
        let part = try_or(&block(20., 12., 8.), &boss, TOL).unwrap();
        restore(
            part,
            &[
                ([10., 3., 8.], 2.),
                ([15., 6., 8.], 2.),
                ([10., 9., 8.], 2.),
                ([5., 6., 8.], 2.),
            ],
            2160.,
        );
    }
    #[test]
    fn defeature_lug() {
        let lug = cuboid(Point3::new(15., 20., 10.), Point3::new(25., 30., 20.));
        let part = try_or(&block(40., 30., 10.), &lug, TOL).unwrap();
        restore(
            part,
            &[
                ([15., 25., 10.], 2.),
                ([25., 25., 10.], 2.),
                ([20., 20., 10.], 2.),
                ([15., 20., 15.], 2.),
                ([25., 20., 15.], 2.),
            ],
            13000.,
        );
    }
}

// smSweepTest.cpp, my_test_cylindrical_box_full_turn. Truck splits periodic
// faces at seams, so distinguish a tube from a sector by genus and end walls.
fn tube(start: f64, sweep: f64) {
    let origin = Point3::new(2., 3., 4.);
    let axis = Vector3::unit_x();
    let v = builder::vertices([(2., 5., 4.), (12., 5., 4.), (12., 8., 4.), (2., 8., 4.)]);
    let wire: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let profile = builder::try_attach_plane(&[wire]).unwrap();
    let profile = builder::rotated(&profile, origin, axis, Deg(start).into());
    let part: Solid = builder::rsweep(&profile, origin, axis, Deg(sweep), 2);
    let closed = (sweep - 360.).abs() < 1e-4;
    let angle = if closed { 360. } else { sweep };
    check(&part, 210. * PI * angle / 360., &[usize::from(closed)], TOL);
    let ends = part
        .face_iter()
        .filter(|face| matches!(face.surface(), Surface::Plane(_)))
        .count();
    assert_eq!(ends, if closed { 0 } else { 2 });
}
#[test]
fn full_turn() { tube(0., 360.); }
#[test]
fn full_turn_negative_start() { tube(-90., 360.); }
#[test]
fn full_turn_shifted() { tube(45., 360.); }
#[test]
fn full_turn_wrapped() { tube(360., 360.); }
#[test]
fn slit_stays_open() { tube(0., 359.99); }
#[test]
fn quarter_turn_shifted() { tube(45., 90.); }

// SMLib uses 1e-4 degrees for a full turn. The lower boundary differs from
// Truck's explicit rsweep rule, which closes only at or above a full turn.
#[cfg(feature = "kernel-reference")]
#[test]
fn full_turn_just_below() { tube(0., 359.99995); }
#[test]
fn full_turn_just_above() { tube(45., 360.00005); }

// smTopoTest.cpp, my_test_mirror_keeps_circles_and_cylinders.
fn reflected(part: &Solid, volume: f64, kind: fn(Elementary) -> bool) {
    check(part, volume, &[0], 0.005);
    let mut mirror = builder::scaled(part, Point3::origin(), Vector3::new(-1., 1., 1.));
    mirror.not();
    let signature = |solid: &Solid| {
        let arcs = solid
            .edge_iter()
            .filter(|e| matches!(e.curve(), Curve::Conic(_)))
            .count();
        let sides = solid
            .face_iter()
            .filter(|f| {
                f.surface()
                    .elementary()
                    .is_some_and(|(shape, _)| kind(shape))
            })
            .count();
        assert!(arcs > 0 && sides > 0, "missing analytic geometry");
        (arcs, sides)
    };
    assert_eq!(signature(&mirror), signature(part));
    check(&mirror, volume, &[0], 0.005);
}

#[test]
fn mirrored_cylinder() {
    let part = cylinder(Point3::origin(), Vector3::unit_z(), 4., 10.);
    reflected(
        &part,
        160. * PI,
        |e| matches!(e,Elementary::Cylinder{radius,..} if radius.near(&4.)),
    );
}

#[test]
fn mirrored_sphere() {
    reflected(
        &sphere(Point3::origin(), 5.),
        common::sphere_volume(5.),
        |e| matches!(e,Elementary::Sphere{radius,..} if radius.near(&5.)),
    );
}

#[test]
fn mirrored_frustum() {
    let v = builder::vertices([(0., 0., 0.), (4., 0., 0.), (2., 0., 10.), (0., 0., 10.)]);
    let wire: Wire = (0..3).map(|i| builder::line(&v[i], &v[i + 1])).collect();
    let shell = builder::cone(&wire, -Vector3::unit_z(), Rad(TAU), 3);
    let part = Solid::new(vec![shell]);
    reflected(
        &part,
        280. * PI / 3.,
        |e| matches!(e,Elementary::Cone{half_angle,..} if half_angle.0.tan().near(&0.2)),
    );
}

#[test]
fn mirrored_distant_circle_preserves_axes() {
    let center = Point3::new(1e16, 1e16, 0.);
    let matrix = Matrix4::from_translation(center.to_vec()) * Matrix4::from_scale(1024.);
    let circle = Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), (0., TAU)),
        matrix,
    ));
    let reflection = Matrix4::from_nonuniform_scale(-1., 1., 1.);
    let mirrored = circle.transformed(reflection);
    assert!(matches!(mirrored, Curve::Conic(_)));
    for t in [0., PI / 2., PI, 1.5 * PI] {
        assert!(mirrored
            .subs(t)
            .near(&reflection.transform_point(circle.subs(t))));
        assert!(mirrored
            .der(t)
            .near(&reflection.transform_vector(circle.der(t))));
    }
}
