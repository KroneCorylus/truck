//! Open CASCADE V7_9_3, tests/boolean/{bcommon,bcut,bfuse}_simple.
//! Use analytic volumes and component counts, independent of DRAW's rounded area strings.
use super::*;

pub(super) fn nurbs_cube() -> Solid { nurbs_box(&block(1., 1., 1.)) }

#[test]
fn converted_cube() { check(&nurbs_cube(), 1., &[0], TOL); }

// Each operation is a separate test so a bad union cannot hide a bad cut.
// The last pair counts components of the union and the cube minus the tool.
macro_rules! box_case {
    ($id:ident, $origin:expr, $size:expr, $union:expr, $cut:expr) => {
        mod $id {
            use super::*;
            fn operands() -> (Solid, Solid, f64, f64) {
                let p = Point3::from($origin);
                let size = Vector3::from($size);
                let q = p + size;
                let common: f64 = (0..3)
                    .map(|i| (q[i].min(1.) - p[i].max(0.)).max(0.))
                    .product();
                (nurbs_cube(), cuboid(p, q), size.x * size.y * size.z, common)
            }
            #[test]
            fn intersection() {
                let (a, b, _, overlap) = operands();
                let c = try_and(&a, &b, TOL).unwrap();
                check(&c, overlap, if overlap > 0. { &[0] } else { &[] }, TOL);
            }
            #[test]
            fn union() {
                let (a, b, volume, overlap) = operands();
                check(
                    &try_or(&b, &a, TOL).unwrap(),
                    1. + volume - overlap,
                    &[0; $union],
                    TOL,
                );
            }
            #[test]
            fn cut() {
                let (a, b, _, overlap) = operands();
                check(
                    &try_subtract(&a, &b, TOL).unwrap(),
                    1. - overlap,
                    &[0; $cut],
                    TOL,
                );
            }
            #[test]
            fn reverse_cut() {
                let (a, b, volume, overlap) = operands();
                let c = try_subtract(&b, &a, TOL).unwrap();
                check(
                    &c,
                    volume - overlap,
                    if volume > overlap { &[0] } else { &[] },
                    TOL,
                );
            }
        }
    };
}

box_case!(a6, [0., 0., 0.], [1., 1., 1.], 1, 0);
box_case!(a7, [0., 0., 0.], [1., 1.5, 1.], 1, 0);
box_case!(a8, [0., 1., 0.], [1., 0.5, 1.], 1, 1);
box_case!(a9, [1., 1., 0.], [1., 1., 1.], 2, 1);
box_case!(b1, [0., 0., 0.], [0.5, 1., 0.5], 1, 1);
box_case!(b2, [0., -0.5, 0.], [0.5, 0.5, 1.], 1, 1);
box_case!(b3, [0., -0.5, 0.], [0.5, 1.5, 1.], 1, 1);
box_case!(b4, [0., 0.5, 0.], [1., 1., 1.], 1, 1);
box_case!(b5, [0., 0.25, 0.], [1., 0.5, 1.], 1, 2);
box_case!(b6, [0., 0., 0.], [0.5, 0.5, 0.5], 1, 1);
box_case!(b7, [0., -0.5, 0.], [0.5, 0.5, 0.5], 1, 1);
box_case!(b8, [0., -0.5, -0.5], [0.5, 0.5, 0.5], 2, 1);
box_case!(b9, [-0.5, -0.5, -0.5], [0.5, 0.5, 0.5], 2, 1);
box_case!(c1, [0., 0., 0.], [1.5, 0.5, 0.5], 1, 1);
box_case!(c2, [0., -0.5, 0.], [1.5, 0.5, 0.5], 1, 1);
box_case!(c3, [0.25, 0., 0.], [0.5, 0.5, 1.], 1, 1);
box_case!(c4, [0.25, -0.5, 0.], [0.5, 0.5, 1.], 1, 1);
box_case!(c5, [0.25, 0., 0.], [0.5, 1.5, 1.], 1, 2);
box_case!(c6, [0.5, 0., 0.], [1., 1., 0.5], 1, 1);
box_case!(c7, [0.5, 0., -0.5], [1., 1., 0.5], 1, 1);

#[cfg(feature = "kernel-reference")]
mod octants {
    use super::*;

    fn sphere_box(rotate_ball: bool, rotate_box: bool) -> (Solid, Solid) {
        let mut ball = sphere(Point3::origin(), 1.);
        if rotate_ball {
            for (axis, angle) in [(Vector3::unit_z(), -90.), (Vector3::unit_y(), -45.)] {
                ball = builder::rotated(&ball, Point3::origin(), axis, Deg(angle).into());
            }
        }
        let mut cube = block(1., 1., 1.);
        if rotate_box {
            cube = builder::rotated(
                &cube,
                Point3::new(0., 0., 1.),
                Vector3::unit_y(),
                Rad(PI / 2.),
            );
        }
        check(&ball, common::sphere_volume(1.), &[0], TOL);
        check(&cube, 1., &[0], TOL);
        (ball, cube)
    }

    // D3..D8 repeat five A cases and add the other operand order for A1.
    macro_rules! octant {
        ($case:ident,$ball:expr,$cube:expr,$reverse:expr) => {
            #[test]
            fn $case() {
                let (s, b) = sphere_box($ball, $cube);
                let (a, b) = if $reverse { (b, s) } else { (s, b) };
                check(&try_and(&a, &b, TOL).unwrap(), PI / 6., &[0], TOL);
            }
        };
    }
    octant!(a1_d3, false, false, false);
    octant!(d4, false, false, true);
    octant!(a2_d5, true, false, false);
    octant!(a3_d6, true, false, true);
    octant!(a4_d7, false, true, false);
    octant!(a5_d8, false, true, true);

    #[test]
    fn a2_cut_rotated_sphere() {
        let (s, b) = sphere_box(true, false);
        check(&try_subtract(&s, &b, TOL).unwrap(), 7. * PI / 6., &[0], TOL);
    }

    #[test]
    fn a3_cut_box_with_rotated_sphere() {
        let (s, b) = sphere_box(true, false);
        check(&try_subtract(&b, &s, TOL).unwrap(), 1. - PI / 6., &[0], TOL);
    }

    #[test]
    fn a4_fuse_with_rotated_box() {
        let (s, b) = sphere_box(false, true);
        check(&try_or(&s, &b, TOL).unwrap(), 1. + 7. * PI / 6., &[0], TOL);
    }
}

#[test]
fn i2_coaxial_disks_touch_without_volume() {
    let a = cylinder(Point3::origin(), Vector3::unit_z(), 1., 2.);
    let b = cylinder(Point3::new(0., 0., 2.), Vector3::unit_z(), 0.5, 1.);
    check(&try_and(&a, &b, TOL).unwrap(), 0., &[], TOL);
}

#[cfg(feature = "kernel-reference")]
#[test]
fn i9_crossed_cylinders() {
    let a = cylinder(Point3::origin(), Vector3::unit_z(), 100., 400.);
    let b = cylinder(Point3::new(150., 0., 200.), -Vector3::unit_x(), 100., 300.);
    check(&a, common::cylinder_volume(100., 400.), &[0], 0.05);
    check(&b, common::cylinder_volume(100., 300.), &[0], 0.05);
    check(&try_and(&a, &b, 0.1).unwrap(), 16e6 / 3., &[0], 0.05);
}

#[test]
fn j1_overlapping_coaxial_cylinders() {
    let a = cylinder(Point3::origin(), Vector3::unit_z(), 20., 100.);
    let b = builder::translated(&a, 50. * Vector3::unit_z());
    check(&try_and(&a, &b, 0.01).unwrap(), PI * 400. * 50., &[0], 0.01);
}

#[test]
fn j2_pocket_intersected_with_its_stock() {
    let a = block(10., 10., 10.);
    let b = cylinder(Point3::new(5., 5., -2.), Vector3::unit_z(), 2., 4.);
    let pocket = try_subtract(&a, &b, TOL).unwrap();
    check(
        &try_and(&pocket, &a, TOL).unwrap(),
        1000. - 8. * PI,
        &[0],
        TOL,
    );
}
