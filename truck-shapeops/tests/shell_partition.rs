mod common;
use common::{assert_solid, modeling::cuboid};
use std::time::Instant;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::{
    try_split_shell, try_split_shell_by_plane, try_trim_shell, FaceOrigin, ShellPartition,
};

fn rectangle(x0: f64, x1: f64, y0: f64, y1: f64, z: f64) -> Face {
    let v = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        .map(|(x, y)| builder::vertex(Point3::new(x, y, z)));
    let wire: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    builder::try_attach_plane(vec![wire]).unwrap()
}
fn area(shells: &[Shell], tol: f64) -> f64 {
    shells
        .iter()
        .map(|s| {
            let mesh = s.triangulation(tol).to_polygon();
            mesh.faces()
                .triangle_iter()
                .map(|t| {
                    let p = t.map(|v| mesh.positions()[v.pos]);
                    (p[1] - p[0]).cross(p[2] - p[0]).magnitude() / 2.0
                })
                .sum::<f64>()
        })
        .sum()
}
fn ancestry(result: &ShellPartition<Curve, Surface>, target: &Shell, cutter: &Shell) {
    let faces: Vec<_> = result
        .negative
        .iter()
        .chain(&result.positive)
        .flatten()
        .collect();
    let ids: std::collections::HashSet<_> = faces.iter().map(|f| f.id()).collect();
    assert_eq!(result.ancestry.len(), ids.len());
    for face in faces {
        let original = match result.ancestry[&face.id()] {
            FaceOrigin::Shell(id) => Some(target.iter().find(|f| f.id() == id).unwrap()),
            FaceOrigin::Cutter(id) => Some(cutter.iter().find(|f| f.id() == id).unwrap()),
            FaceOrigin::Plane => {
                assert!(cutter.is_empty());
                None
            }
        };
        if let Some(original) = original {
            for (u, v) in [(0., 0.), (0.3, 0.7), (1., 1.)] {
                assert_near!(face.surface().subs(u, v), original.surface().subs(u, v));
            }
        }
    }
}
#[test]
fn planar_patch_split_by_plane() {
    let target: Shell = vec![rectangle(0., 10., 0., 10., 0.)].into();
    let plane = Plane::new(
        Point3::new(3., 0., 0.),
        Point3::new(3., 1., 0.),
        Point3::new(3., 0., 1.),
    );
    let t = Instant::now();
    let r = try_split_shell_by_plane(&target, plane, 0.01).unwrap();
    eprintln!("planar plane split: {:?}", t.elapsed());
    assert_eq!((r.negative.len(), r.positive.len()), (1, 1));
    assert!((area(&r.negative, 0.01) - 30.).abs() < 1e-6);
    assert!((area(&r.positive, 0.01) - 70.).abs() < 1e-6);
    ancestry(&r, &target, &Shell::default());
}
#[test]
fn cylindrical_patch_split_by_plane() {
    let v = builder::vertex(Point3::new(2., 0., 0.));
    let arc: Wire = builder::rsweep(
        &v,
        Point3::origin(),
        Vector3::unit_z(),
        Rad(std::f64::consts::FRAC_PI_2),
        2,
    );
    let target: Shell = builder::tsweep(&arc, Vector3::new(0., 0., 4.));
    let plane = Plane::new(
        Point3::new(0., 0., 1.5),
        Point3::new(1., 0., 1.5),
        Point3::new(0., 1., 1.5),
    );
    let t = Instant::now();
    let r = try_split_shell_by_plane(&target, plane, 0.005).unwrap();
    eprintln!("cylindrical plane split: {:?}", t.elapsed());
    assert!((area(&r.negative, 0.0005) - 1.5 * std::f64::consts::PI).abs() < 0.005);
    assert!((area(&r.positive, 0.0005) - 2.5 * std::f64::consts::PI).abs() < 0.005);
    ancestry(&r, &target, &Shell::default());
}
#[test]
fn box_split_by_curved_patch() {
    let target = cuboid(Point3::origin(), Point3::new(2., 2., 2.)).boundaries()[0].clone();
    // Quadratic Bezier z = 1/2 + x^2/4, swept across y.
    let a = builder::vertex(Point3::new(-1., -1., 0.75));
    let b = builder::vertex(Point3::new(3., -1., 2.75));
    let edge: Edge = builder::bezier(&a, &b, vec![Point3::new(1., -1., -0.25)]);
    let face: Face = builder::tsweep(&edge, Vector3::new(0., 4., 0.));
    let cutter: Shell = vec![face].into();
    let t = Instant::now();
    let r = try_split_shell(&target, &cutter, 0.005).unwrap();
    eprintln!("curved solid split: {:?}", t.elapsed());
    assert_eq!((r.negative.len(), r.positive.len()), (1, 1));
    assert_solid(&Solid::new(r.negative.clone()), 10. / 3., &[0], 0.001);
    assert_solid(&Solid::new(r.positive.clone()), 14. / 3., &[0], 0.001);
    ancestry(&r, &target, &cutter);
    for side in [&r.negative, &r.positive] {
        assert!(side
            .iter()
            .flatten()
            .any(|f| matches!(r.ancestry[&f.id()], FaceOrigin::Cutter(_))));
    }
}
#[test]
fn planar_patch_trimmed_by_box() {
    let target: Shell = vec![rectangle(0., 10., 0., 10., 0.)].into();
    let cutter = cuboid(Point3::new(5., -5., -5.), Point3::new(15., 15., 5.));
    let t = Instant::now();
    let r = try_trim_shell(&target, &cutter, 0.01).unwrap();
    eprintln!("planar trim (inside + outside): {:?}", t.elapsed());
    assert!((area(&r.negative, 0.01) - 50.).abs() < 1e-6);
    assert!((area(&r.positive, 0.01) - 50.).abs() < 1e-6);
    ancestry(&r, &target, &cutter.face_iter().cloned().collect());
    assert!(r
        .ancestry
        .values()
        .all(|s| matches!(s, FaceOrigin::Shell(_))));
}
#[test]
fn incomplete_cutter_rejected() {
    let target = cuboid(Point3::origin(), Point3::new(2., 2., 2.)).boundaries()[0].clone();
    let cutter: Shell = vec![rectangle(-1., 1., -1., 3., 1.)].into();
    let t = Instant::now();
    let e = try_split_shell(&target, &cutter, 0.01).unwrap_err();
    eprintln!("incomplete cutter: {:?}", t.elapsed());
    assert_eq!(e.code, Code::CutterDoesNotSeparate);
}

#[test]
fn closed_box_plane_caps_and_cutter_orientation() {
    let target = cuboid(Point3::origin(), Point3::new(2., 3., 4.)).boundaries()[0].clone();
    let plane = Plane::new(
        Point3::new(0., 0., 1.),
        Point3::new(1., 0., 1.),
        Point3::new(0., 1., 1.),
    );
    let r = try_split_shell_by_plane(&target, plane, 0.01).unwrap();
    assert_solid(&Solid::new(r.negative.clone()), 6., &[0], 0.001);
    assert_solid(&Solid::new(r.positive.clone()), 18., &[0], 0.001);
    ancestry(&r, &target, &Shell::default());
    let r = try_split_shell_by_plane(&target, plane.inverse(), 0.01).unwrap();
    assert_solid(&Solid::new(r.negative), 18., &[0], 0.001);
    assert_solid(&Solid::new(r.positive), 6., &[0], 0.001);
}

#[test]
fn trim_hole_disconnected_regions_empty_and_complement() {
    let target: Shell = vec![
        rectangle(0., 10., 0., 10., 0.),
        rectangle(20., 22., 20., 22., 0.),
    ]
    .into();
    let cutter = cuboid(Point3::new(2., 2., -1.), Point3::new(8., 8., 1.));
    let r = try_trim_shell(&target, &cutter, 0.01).unwrap();
    assert!((area(&r.negative, 0.01) - 36.).abs() < 1e-6);
    assert!((area(&r.positive, 0.01) - 68.).abs() < 1e-6);
    assert_eq!((r.negative.len(), r.positive.len()), (1, 2));
    ancestry(&r, &target, &cutter.face_iter().cloned().collect());
    let mut complement = cutter.clone();
    complement.not();
    let r = try_trim_shell(&target, &complement, 0.01).unwrap();
    assert!((area(&r.negative, 0.01) - 68.).abs() < 1e-6);
    assert!((area(&r.positive, 0.01) - 36.).abs() < 1e-6);
    let r = try_trim_shell(&target, &Solid::new(vec![]), 0.01).unwrap();
    assert!(r.negative.is_empty());
    assert!((area(&r.positive, 0.01) - 104.).abs() < 1e-6);
}

#[test]
fn finite_short_cutter_cannot_extend_its_support() {
    let target: Shell = vec![rectangle(0., 10., 0., 10., 0.)].into();
    let cutter: Shell = vec![builder::rotated(
        &rectangle(-1., 1., -1., 1., 0.),
        Point3::origin(),
        Vector3::unit_x(),
        Rad(std::f64::consts::FRAC_PI_2),
    )]
    .into();
    assert_eq!(
        try_split_shell(&target, &cutter, 0.01).unwrap_err().code,
        Code::CutterDoesNotSeparate
    );
    let plane = Plane::new(
        Point3::new(20., 0., 0.),
        Point3::new(20., 1., 0.),
        Point3::new(20., 0., 1.),
    );
    assert_eq!(
        try_split_shell_by_plane(&target, plane, 0.01)
            .unwrap_err()
            .code,
        Code::CutterDoesNotSeparate
    );
}

#[test]
fn invalid_inputs_have_diagnostics() {
    let target: Shell = vec![rectangle(0., 10., 0., 10., 0.)].into();
    let plane = Plane::yz();
    for tol in [0., -1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            try_split_shell_by_plane(&target, plane, tol)
                .unwrap_err()
                .code,
            Code::InvalidTolerance
        );
    }
    for plane in [
        Plane::new(Point3::origin(), Point3::origin(), Point3::origin()),
        Plane::new(
            Point3::new(f64::NAN, 0., 0.),
            Point3::new(0., 1., 0.),
            Point3::new(0., 0., 1.),
        ),
    ] {
        assert_eq!(
            try_split_shell_by_plane(&target, plane, 0.01)
                .unwrap_err()
                .code,
            Code::InvalidParameter
        );
    }
    assert_eq!(
        try_split_shell_by_plane(&Shell::default(), plane, 0.01)
            .unwrap_err()
            .code,
        Code::InvalidInputTopology
    );
}

#[test]
fn coincident_split_rejected_and_trim_boundary_kept_once() {
    let face = rectangle(0., 10., 0., 10., 0.);
    let cutter = cuboid(Point3::new(0., 0., -1.), Point3::new(10., 10., 0.));
    for face in [face.clone(), face.inverse()] {
        let target: Shell = vec![face].into();
        let coincident: Shell = vec![rectangle(-1., 11., -1., 11., 0.)].into();
        assert_eq!(
            try_split_shell(&target, &coincident, 0.01)
                .unwrap_err()
                .code,
            Code::UnsupportedGeometry
        );
        let r = try_trim_shell(&target, &cutter, 0.01).unwrap();
        assert!((area(&r.negative, 0.01) - 100.).abs() < 1e-6);
        assert!(r.positive.is_empty());
        ancestry(&r, &target, &cutter.face_iter().cloned().collect());
    }
}
