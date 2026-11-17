mod common;
use std::{f64::consts::PI, time::Instant};
use truck_base::diagnostics::Code;
use truck_modeling::*;
use truck_shapeops::local::try_thicken_between;

fn cone_patch() -> Shell {
    let generator = builder::line(
        &builder::vertex(Point3::new(2., 0., 0.)),
        &builder::vertex(Point3::new(4., 0., 4.)),
    );
    outward(builder::rsweep(
        &Wire::from(vec![generator]),
        Point3::origin(),
        Vector3::unit_z(),
        Rad(PI / 2.),
        2,
    ))
}

fn torus_patch() -> Shell {
    let meridian: Wire = builder::rsweep(
        &builder::vertex(Point3::new(5., 0., 0.)),
        Point3::new(4., 0., 0.),
        -Vector3::unit_y(),
        Rad(PI / 2.),
        2,
    );
    outward(builder::rsweep(
        &meridian,
        Point3::origin(),
        Vector3::unit_z(),
        Rad(PI / 2.),
        2,
    ))
}

fn outward(shell: Shell) -> Shell {
    shell
        .iter()
        .map(|f| {
            if f.oriented_surface().elementary().unwrap().1 {
                f.clone()
            } else {
                f.inverse()
            }
        })
        .collect()
}

fn latency(label: &str, mut run: impl FnMut()) {
    run();
    let mut times: Vec<_> = (0..31)
        .map(|_| {
            let start = Instant::now();
            run();
            start.elapsed()
        })
        .collect();
    times.sort_unstable();
    eprintln!("{label}: median {:?} (31 warmed operations)", times[15]);
}

fn check_patch(label: &str, source: Shell) {
    let placement = Matrix4::from_translation(Vector3::new(13., -7., 23.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for transform in [Matrix4::identity(), placement] {
        for reversed in [false, true] {
            let shell: Shell = source
                .iter()
                .map(|f| if reversed { f.inverse() } else { f.clone() })
                .collect();
            let shell = builder::transformed(&shell, transform);
            for (lower, upper) in [(0., 0.2), (-0.2, 0.), (-0.1, 0.1), (0.1, 0.3)] {
                let (a, b) = if reversed {
                    (-upper, -lower)
                } else {
                    (lower, upper)
                };
                // Cone: integrate r * ds * dtheta * dd, r(d)=r+d*cos(atan(1/2)).
                // Torus: integrate (R+rho*cos(phi))*rho over the two quarter turns.
                let expected = if label == "cone patch" {
                    PI / 2. * 20_f64.sqrt() * (3. * (b - a) + (b * b - a * a) / 5_f64.sqrt())
                } else {
                    let (a, b) = (1. + a, 1. + b);
                    PI / 2. * (PI * (b * b - a * a) + (b.powi(3) - a.powi(3)) / 3.)
                };
                let before = serde_json::to_string(&shell.compress()).unwrap();
                let solid = try_thicken_between(&shell, lower, upper).unwrap();
                assert!(solid.is_geometric_consistent());
                common::assert_solid(&solid, expected, &[0], 0.001);
                assert_eq!(before, serde_json::to_string(&shell.compress()).unwrap());
                let faces: Vec<_> = solid.face_iter().collect();
                for (i, face) in shell.iter().enumerate() {
                    let s = face.surface();
                    let sign = if face.orientation() { 1. } else { -1. };
                    let (u, v) = s.try_range_tuple();
                    let mid = |r: Option<(f64, f64)>| {
                        let (a, b) = r.unwrap();
                        (a + b) / 2.
                    };
                    let (u, v) = (mid(u), mid(v));
                    for (j, d) in [(i, lower), (faces.len() - shell.len() + i, upper)] {
                        assert!(
                            faces[j]
                                .surface()
                                .subs(u, v)
                                .distance(s.subs(u, v) + s.normal(u, v) * (sign * d))
                                < 1e-9
                        );
                    }
                }
            }
        }
    }
    latency(label, || {
        std::hint::black_box(try_thicken_between(&source, 0., 0.2).unwrap());
    });
}

#[test]
fn cone_normal_prism_has_analytic_volume() { check_patch("cone patch", cone_patch()); }

#[test]
fn torus_normal_prism_has_analytic_volume() { check_patch("torus patch", torus_patch()); }

#[test]
fn cone_apex_and_torus_axis_folds_are_diagnostic() {
    for (shell, lo, hi) in [
        (cone_patch(), -3., 0.),
        (torus_patch(), -1., 0.),
        (torus_patch(), 0., 3.),
    ] {
        let err = try_thicken_between(&shell, lo, hi).unwrap_err();
        assert_eq!(err.code, Code::NoOffset);
        assert_eq!(err.stage, "offset_surface");
        assert!(err.context.face_index.is_some());
        assert_eq!(
            err.cause.unwrap().code,
            "TRUCK_MODELING_OFFSET_RADIUS_NOT_POSITIVE"
        );
    }
}
