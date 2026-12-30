//! OCCT V7_9_3 tests/boolean/bcommon_simple, C8..D2 and D9..I8.
//! Preserve construction direction, wire winding and rotation about nonzero pivots.
use super::*;
const X: Vector3 = Vector3::new(1., 0., 0.);
const Y: Vector3 = Vector3::new(0., 1., 0.);
const Z: Vector3 = Vector3::new(0., 0., 1.);
const O: Point3 = Point3::new(0., 0., 0.);

fn prism(p: Point3, u: Vector3, v: Vector3, w: Vector3) -> Solid {
    let corners = [p, p + u, p + u + v, p + v].map(builder::vertex);
    let wire: Wire = (0..4)
        .map(|i| builder::line(&corners[i], &corners[(i + 1) % 4]))
        .collect();
    let mut face: Face = builder::try_attach_plane(&[wire]).unwrap();
    let volume = u.cross(v).dot(w);
    if volume < 0. {
        face.invert();
    }
    let result = builder::tsweep(&face, w);
    check(&result, volume.abs(), &[0], TOL);
    result
}

fn common_volume(stock: Solid, tool: Solid, volume: f64) {
    let part = try_and(&stock, &tool, TOL).unwrap();
    check(&part, volume, if volume > 0. { &[0] } else { &[] }, TOL);
}

fn unit() -> Solid { prism(O, X, Y, Z) }
fn large() -> Solid { prism(O, 2. * X, 2. * Y, 2. * Z) }
fn shifted() -> Solid { prism(O + 2. * X + 2. * Y, 2. * X, 2. * Y, 4. * Z) }
fn raised() -> Solid { cuboid(Point3::new(3., 3., 0.), Point3::new(8., 10., 4.)) }

macro_rules! intersection {
    ($case:ident,$a:expr,$b:expr,$volume:expr) => {
        #[test]
        fn $case() { common_volume($a, $b, $volume); }
    };
}
intersection!(d9, unit(), prism(O + Z, X, Y, -Z), 1.);
intersection!(e1, unit(), prism(O, X, 0.5 * Y, Z), 0.5);
intersection!(e2, unit(), prism(O + Z, X, 0.5 * Y, -Z), 0.5);
intersection!(e3, large(), prism(O, X, Y, Z), 1.);
intersection!(e4, large(), prism(O + Z, X, Y, -Z), 1.);
intersection!(e5, large(), prism(O, Y, X, Z), 1.);
intersection!(e6, shifted(), prism(O + 2. * X, X, 3. * Y, 4. * Z), 4.);
intersection!(
    e7,
    shifted(),
    prism(O + 2. * X + 4. * Z, X, 3. * Y, -4. * Z),
    4.
);
intersection!(e8, shifted(), prism(O + 2. * X, 3. * Y, X, 4. * Z), 4.);
intersection!(e9, shifted(), prism(O + 2. * X, 3. * Y, 4. * Z, X), 4.);
intersection!(f1, shifted(), prism(O + 2. * X + Y, X, 4. * Z, 2. * Y), 4.);
intersection!(
    f2,
    shifted(),
    prism(O + 2. * X + 3. * Y, X, 4. * Z, -2. * Y),
    4.
);
intersection!(f3, shifted(), prism(O + 3. * X + Y, 2. * Y, 4. * Z, -X), 4.);
intersection!(
    f4,
    shifted(),
    prism(O + 2. * X + 2. * Y, X, 2. * Y, 2. * Z),
    4.
);
intersection!(
    f5,
    shifted(),
    prism(O + 2. * X + 2. * Y, X, 2. * Z, 2. * Y),
    4.
);
intersection!(
    f6,
    shifted(),
    prism(O + 2. * X + 3. * Y, X, 2. * Z, -4. * Y),
    2.
);
intersection!(
    i5,
    block(3., 3., 3.),
    cuboid(O + 3. * Y, O + X + 4. * Y + Z),
    0.
);
intersection!(i6, raised(), prism(O + 7. * X + 2. * Z, X, Z, 6. * Y), 3.);
intersection!(i7, raised(), prism(O + 7. * X + 2. * Z, X, 6. * Y, Z), 3.);
intersection!(i8, raised(), prism(O + 8. * X + 2. * Z, 6. * Y, Z, -X), 3.);

#[cfg(feature = "kernel-reference")]
mod rotated_and_tangent {
    use super::*;
    use std::f64::consts::SQRT_2;
    intersection!(g2, unit(), prism(O, X + Y, Z, (Y - X) / 2.), 0.5);
    intersection!(g3, unit(), prism(O, X + Y, Z, Y - X), 0.5);
    // bopcommon_simple/L4. The cut passes through two box vertices and
    // leaves a right triangular prism of half the stock height.
    #[test]
    fn l4_clipping_through_corners() {
        let tool = block(SQRT_2, SQRT_2 / 2., 0.5);
        common_volume(block(1., 1., 1.), turn(tool, O, 45.), 0.25);
    }

    fn turn(part: Solid, pivot: Point3, degrees: f64) -> Solid {
        builder::rotated(&part, pivot, Z, Deg(degrees).into())
    }

    // Independent half-space intersection of the rotated footprint with the unit square.
    fn angled(stock: Solid, tool: Solid, pivot: Point3, dx: f64, dy: f64, degrees: f64) {
        let (s, c) = degrees.to_radians().sin_cos();
        let u = c * X + s * Y;
        let v = (-s * X + c * Y) * dy.signum();
        let a = u.dot(pivot.to_vec());
        let b = v.dot(pivot.to_vec());
        let volume = common::polytope::volume(&[
            (X, 1.),
            (-X, 0.),
            (Y, 1.),
            (-Y, 0.),
            (Z, 1.),
            (-Z, 0.),
            (u, a + dx),
            (-u, -a),
            (v, b + dy.abs()),
            (-v, -b),
        ]);
        assert!(volume > 0. && volume < 1.);
        common_volume(stock, turn(tool, pivot, degrees), volume);
    }

    fn rotated_box(x: f64, y: f64, angle: f64) {
        angled(occt::nurbs_cube(), block(x, y, 1.), O, x, y, angle);
    }
    const R: f64 = SQRT_2 / 2.;
    #[test]
    fn c8() { rotated_box(SQRT_2, R, 45.); }
    #[test]
    fn c9() { rotated_box(R, R, 45.); }
    #[test]
    fn d1() { rotated_box(SQRT_2, 0.25, 45.); }
    #[test]
    fn d2() { rotated_box(31f64.sqrt() / 4., 0.25, 34.73); }

    intersection!(
        f7,
        unit(),
        turn(prism(O + SQRT_2 * X, Y, -SQRT_2 * X, Z), O, 45.),
        0.5
    );
    intersection!(
        f8,
        unit(),
        turn(prism(O + SQRT_2 * X, R * Y, -SQRT_2 * X, Z), O, 45.),
        0.5
    );
    intersection!(
        f9,
        unit(),
        turn(prism(O + SQRT_2 * X, Z, -SQRT_2 * X, R * Y), O, 45.),
        0.5
    );
    intersection!(
        g1,
        unit(),
        turn(prism(O + R * Y, Z, -R * Y, SQRT_2 * X), O, 45.),
        0.5
    );
    intersection!(g4, unit(), turn(prism(O, 1.5 * X, R * Y, Z), O, 45.), 0.5);
    intersection!(g5, unit(), turn(prism(O, R * Y, 1.5 * X, Z), O, 45.), 0.5);
    intersection!(
        g6,
        unit(),
        turn(prism(O + Z, 1.5 * X, R * Y, -Z), O, 45.),
        0.5
    );

    fn rotated_prism(p: Point3, x: f64, y: f64, h: f64, angle: f64) {
        let base = if h < 0. { p - h * Z } else { p };
        angled(unit(), prism(base, x * X, y * Y, h * Z), p, x, y, angle);
    }
    #[test]
    fn g7() { rotated_prism(O, 5f64.sqrt() / 2., 1. / 5f64.sqrt(), 1., 45.); }
    #[test]
    fn g8() { rotated_prism(O, 5f64.sqrt() / 2., 1. / 5f64.sqrt(), -1., 45.); }
    #[test]
    fn g9() { rotated_prism(O + 0.5 * Y, R, R - 0.5, 1., -45.); }
    #[test]
    fn h1() { rotated_prism(O + 0.5 * Y, R, R - 0.5, 1.5, -45.); }
    #[test]
    fn h2() { rotated_prism(O + 0.5 * Y, 1.5 * R, 1.5 * R - 0.5, 1., -45.); }
    #[test]
    fn h3() {
        rotated_prism(
            O + 0.5 * Y,
            1.25,
            1. / 5f64.sqrt() - 0.5,
            1.,
            0.5f64.atan().to_degrees(),
        );
    }
    #[test]
    fn h4() { rotated_prism(O - 0.25 * (X + Y), 2.25, R + 0.25, 1., 45.); }
    #[test]
    fn h5() { rotated_prism(O - 0.25 * (X + Y), 2.25, R + 0.25, 1.5, 45.); }

    fn post() -> Solid { cylinder(O, Z, 1., 2.) }
    intersection!(
        h6,
        prism(O - X - Y, 2. * X, 2. * Y, 2. * Z),
        post(),
        2. * PI
    );
    intersection!(h7, prism(O - X - Y, 2. * X, 2. * Y, Z), post(), PI);
    intersection!(h8, prism(O - X - Y, 3. * X, Y, Z), post(), PI / 2.);
    intersection!(
        h9,
        turn(
            prism(O - X - Y, (2. + 3f64.sqrt() / 2.) * X, 3. * Y, Z),
            O,
            60.
        ),
        post(),
        PI
    );
    intersection!(i1, prism(O - X - Y, 2.5 * X, 3. * Y, Z), post(), PI);
    intersection!(i3, post(), cylinder(O + Z, Z, 0.5, 1.), PI / 4.);
    intersection!(i4, post(), cylinder(O + 0.5 * Z, Z, 0.5, 1.), PI / 4.);
}
