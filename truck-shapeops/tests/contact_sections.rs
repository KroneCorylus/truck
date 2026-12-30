mod common;

use common::{assert_solid, modeling::*};
use std::f64::consts::{PI, TAU};
use truck_modeling::*;
use truck_shapeops::{try_and, try_or, try_subtract};

#[test]
fn toroidal_groove_and_outer_half_ring() {
    let origin = Point3::origin();
    let z = Vector3::unit_z();
    let wire: Wire = primitive::circle(
        Point3::new(5., 0., 0.),
        Point3::new(4., 0., 0.),
        Vector3::unit_y(),
        4,
    );
    let ring = Solid::new(vec![builder::rsweep(&wire, origin, z, Rad(TAU), 4)]);
    let post = cylinder(origin - 4. * z, z, 4., 8.);
    let groove = try_subtract(&post, &ring, 0.001).unwrap();
    let outside = try_subtract(&ring, &post, 0.001).unwrap();
    let half = 4. * PI * PI;
    let shift = 4. * PI / 3.;
    assert_solid(&groove, 128. * PI - half + shift, &[0], 0.001);
    assert_solid(&outside, half + shift, &[1], 0.001);
}

#[test]
fn inscribed_blind_square_leaves_four_attached_cheeks() {
    let r = 0.5f64.sqrt();
    let tool = cuboid(Point3::new(-r, -r, 0.), Point3::new(r, r, 1.));
    let post = cylinder(Point3::origin(), Vector3::unit_z(), 1., 2.);
    let cut = try_subtract(&post, &tool, 0.0005).unwrap();
    assert_solid(&cut, TAU - 2., &[0], 0.0005);
}

#[test]
fn stacked_prisms_with_a_single_shared_corner_on_the_rim() {
    let block = cuboid(Point3::origin(), Point3::new(1., 1., 1.));
    let pivot = Point3::new(0.25, 0.25, 0.);
    let tool = cuboid(pivot, Point3::new(0.75, 0.75, -1.));
    let tool = builder::rotated(&tool, pivot, Vector3::unit_z(), Deg(30.).into());
    assert_solid(&try_or(&block, &tool, 0.001).unwrap(), 1.25, &[0], 0.001);
}

#[test]
fn adjacent_blind_pockets_share_part_of_a_wall() {
    let block = cuboid(Point3::origin(), Point3::new(150., 200., 40.));
    let first = cuboid(Point3::new(25., 25., 20.), Point3::new(100., 125., 50.));
    let second = cuboid(Point3::new(50., 125., 20.), Point3::new(125., 175., 50.));
    let cut = try_subtract(&block, &first, 0.01).unwrap();
    assert_solid(
        &try_subtract(&cut, &second, 0.01).unwrap(),
        975000.,
        &[0],
        0.01,
    );
}

// OCCT bopcommon_simple/ZE8 previously stopped at fit_curves.
#[test]
fn internally_tangent_crossing_cylinders() {
    fn cylinder(r: f64, h: f64) -> Solid {
        let wire: Wire = primitive::circle(
            Point3::new(0., r, 0.),
            Point3::origin(),
            Vector3::unit_z(),
            2,
        );
        let disk: Face = builder::try_attach_plane(&[wire]).unwrap();
        builder::tsweep(&disk, Vector3::unit_z() * h)
    }
    let p = Point3::new(0., 0., 2.);
    let tool = builder::rotated(&cylinder(0.5, 4.), p, Vector3::unit_x(), Deg(90.).into());
    let tool = builder::rotated(&tool, p, Vector3::unit_y(), Deg(90.).into());
    let tool = builder::translated(&tool, 0.5 * Vector3::unit_x());
    let post = cylinder(1., 4.);
    let tol = 6.72254f64.sqrt() * 0.0001;
    // Integral of 4 (1-x) sqrt(x+x²) over [0,1].
    let root = 2f64.sqrt();
    let volume = 11. * root / 6. - 0.75 * (3. + 2. * root).ln();
    assert_solid(&try_and(&post, &tool, tol).unwrap(), volume, &[0], tol);
    assert_solid(
        &try_or(&tool, &post, tol).unwrap(),
        5. * PI - volume,
        &[0],
        tol,
    );
    assert_solid(
        &try_subtract(&tool, &post, tol).unwrap(),
        PI - volume,
        &[0, 0],
        tol,
    );
}

fn frustum(p: Point3, r: f64, s: f64, h: f64) -> Solid {
    let top = builder::vertex(p + Vector3::new(s, 0., h));
    let bottom = builder::vertex(p + Vector3::new(r, 0., 0.));
    let generator = builder::line(&top, &bottom);
    let mut shell: Shell = builder::rsweep(&generator, p, Vector3::unit_z(), Rad(TAU), 4);
    for wire in shell.extract_boundaries() {
        shell.push(builder::try_attach_plane(&[wire.inverse()]).unwrap());
    }
    Solid::new(vec![shell])
}

#[test]
fn frustum_clipped_by_three_box_walls() {
    let base = Point3::new(2., 0., 0.);
    let cone = frustum(base, 3., 2., 4.);
    let cone = builder::rotated(&cone, base, Vector3::unit_z(), Deg(30.).into());
    let block = cuboid(Point3::origin(), Point3::new(4., 4., 4.));
    // Integral of the clipped semicircle area over the linearly varying radius.
    let overlap =
        4. * (9. * (2f64 / 3.).asin() + 4. * 5f64.sqrt() - 8. / 3. * 1.5f64.acosh() - 4. * PI / 3.);
    let tol = 0.001;
    assert_solid(&try_and(&block, &cone, tol).unwrap(), overlap, &[0], tol);
    assert_solid(
        &try_subtract(&block, &cone, tol).unwrap(),
        64. - overlap,
        &[0],
        tol,
    );
    assert_solid(
        &try_subtract(&cone, &block, tol).unwrap(),
        76. * PI / 3. - overlap,
        &[0],
        tol,
    );
    assert_solid(
        &try_or(&cone, &block, tol).unwrap(),
        64. + 76. * PI / 3. - overlap,
        &[0],
        tol,
    );
}

#[test]
fn drill_touches_small_end_of_conical_boss() {
    let p = Point3::origin();
    let d = Vector3::unit_z();
    let foot = cylinder(p, d, 9., 3.);
    let boss = frustum(p, 7., 6., 4.);
    let stock = try_or(&foot, &boss, 0.002).unwrap();
    let drill = cylinder(Point3::new(5., 0., -2.), d, 1., 9.);
    let result = try_subtract(&stock, &drill, 0.002).unwrap();
    let volume = PI * (243. + (6.25 * 6.25 + 6.25 * 6. + 36.) / 3. - 4.);
    assert_solid(&result, volume, &[1], 0.002);
}

#[test]
fn overlapping_blind_circular_pockets_on_a_post() {
    fn post(p: Point3, r: f64, h: f64) -> Solid {
        let z = Vector3::unit_z();
        let start = builder::vertex(p - Vector3::unit_y() * r);
        let opp = builder::vertex(p + Vector3::unit_y() * r);
        let rim: Wire = vec![
            builder::circle_arc(&start, &opp, p + r * Vector3::unit_x()),
            builder::circle_arc(&opp, &start, p - r * Vector3::unit_x()),
        ]
        .into();
        let mut cap: Face = builder::try_attach_plane(&[rim]).unwrap();
        if h < 0. {
            cap.invert();
        }
        builder::tsweep(&cap, z * h)
    }
    let stock = post(Point3::new(0., 60., 0.), 60., 20.);
    let a = post(Point3::new(10., 20., 20.), 40., -6.);
    let b = post(Point3::new(50., 40., 23.), 30., -9.);
    let tol = 30153f64.sqrt() * 0.0001;
    let first = try_subtract(&stock, &a, tol).expect("first cut");
    let cut = try_subtract(&first, &b, tol).expect("second cut");
    // Integrated OCCT volume for bcut_simple/L3 through L6.
    assert_solid(&cut, 199635.18453462288, &[0], tol);
}

#[test]
fn near_full_reverse_sweep_closes_the_pole_and_the_rim() {
    let z = Vector3::unit_z();
    let v = builder::vertices([(0., 0., 2.), (1., 0., 0.)]);
    let profile = Wire::from(vec![builder::line(&v[0], &v[1])]);
    let mut shell: Shell = builder::cone(&profile, z, Deg(-359.99995), 3);
    let [rim]: [Wire; 1] = shell
        .extract_boundaries()
        .try_into()
        .unwrap_or_else(|_| panic!("one open rim expected"));
    shell.push(builder::try_attach_plane(&[rim.inverse()]).unwrap());
    let mut solid = Solid::try_new(vec![shell]).unwrap();
    solid.not();
    assert_solid(&solid, TAU / 3., &[0], 0.001);
}
