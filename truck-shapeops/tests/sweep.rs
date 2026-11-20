//! Sweeps along paths of lines and arcs built with `truck-modeling`, checked with the harness.

mod common;

use common::{blend::*, *};
use std::f64::consts::PI;
use truck_geometry::prelude::*;
use truck_modeling::{builder, errors::Error};

type MWire = truck_modeling::Wire;
type MFace = truck_modeling::Face;
type MSolid = truck_modeling::Solid;

const TOL: f64 = 0.001;

/// Disc of `radius` at `center` facing `normal`, as three arcs.
fn disc(center: Point3, normal: Vector3, radius: f64) -> MFace {
    let radial = normal.cross(Vector3::unit_z());
    let radial = match radial.so_small() {
        true => Vector3::unit_x(),
        false => radial.normalize(),
    };
    let vertex = builder::vertex(center + radial * radius);
    let circle: MWire = builder::rsweep(&vertex, center, normal, Rad(7.0), 3);
    builder::try_attach_plane(&[circle]).unwrap()
}

/// Circular arc from `v0` about `center`, turning about `axis` by `angle`.
fn arc(
    v0: &truck_modeling::Vertex,
    center: Point3,
    axis: Vector3,
    angle: f64,
) -> truck_modeling::Edge {
    let p0 = v0.point();
    let rotate = |a: f64| {
        Point3::from_vec(Matrix3::from_axis_angle(axis, Rad(a)) * (p0 - center) + center.to_vec())
    };
    let v1 = builder::vertex(rotate(angle));
    builder::circle_arc(v0, &v1, rotate(angle / 2.0))
}

fn volume(solid: &MSolid) -> f64 { volume_at(solid, TOL) }

fn volume_at(solid: &MSolid, tol: f64) -> f64 {
    use truck_meshalgo::prelude::*;
    from_modeling(solid)
        .triangulation(tol)
        .to_polygon()
        .volume()
}

/// Square of side `side` at the origin facing `+x`, counterclockwise about `+x`.
fn square(side: f64) -> MFace {
    let h = side / 2.0;
    let v: Vec<_> = [(-h, -h), (h, -h), (h, h), (-h, h)]
        .map(|(y, z)| builder::vertex(Point3::new(0.0, y, z)))
        .into();
    let wire: MWire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    builder::try_attach_plane(&[wire]).unwrap()
}

#[test]
fn disc_along_a_segment_matches_tsweep() {
    let (radius, length) = (0.5, 2.0);
    let profile = disc(Point3::origin(), Vector3::unit_x(), radius);
    let v0 = builder::vertex(Point3::origin());
    let v1 = builder::vertex(Point3::new(length, 0.0, 0.0));
    let path: MWire = vec![builder::line(&v0, &v1)].into();
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    let extruded: MSolid = builder::tsweep(&profile, Vector3::unit_x() * length);
    assert_eq!(swept.boundaries()[0].len(), extruded.boundaries()[0].len());
    assert!((volume(&swept) - volume(&extruded)).abs() < 1e-9);
    assert_solid(
        &from_modeling(&swept),
        cylinder_volume(radius, length),
        &[0],
        TOL,
    );
}

#[test]
fn disc_along_an_arc_matches_rsweep() {
    let (radius, big, angle) = (0.5, 2.0, PI / 2.0);
    let start = Point3::new(big, 0.0, 0.0);
    let profile = disc(start, Vector3::unit_y(), radius);
    let path: MWire = vec![arc(
        &builder::vertex(start),
        Point3::origin(),
        Vector3::unit_z(),
        angle,
    )]
    .into();
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    let revolved: MSolid =
        builder::rsweep(&profile, Point3::origin(), Vector3::unit_z(), Rad(angle), 1);
    assert_eq!(swept.boundaries()[0].len(), revolved.boundaries()[0].len());
    assert!((volume(&swept) - volume(&revolved)).abs() < 1e-9);
    let pappus = PI * radius * radius * big * angle;
    assert_solid(&from_modeling(&swept), pappus, &[0], TOL);
}

/// A line, a quarter turn to the left and another line: the volume is the section times the
/// length of the path, by Pappus, since the centroid of the disc rides on the path.
#[test]
fn disc_along_line_arc_line() {
    let radius = 0.4;
    let profile = disc(Point3::origin(), Vector3::unit_x(), radius);
    let v0 = builder::vertex(Point3::origin());
    let v1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
    let bend = arc(&v1, Point3::new(1.0, 1.0, 0.0), Vector3::unit_z(), PI / 2.0);
    let v3 = builder::vertex(Point3::new(2.0, 3.0, 0.0));
    let path: MWire = vec![
        builder::line(&v0, &v1),
        bend.clone(),
        builder::line(bend.back(), &v3),
    ]
    .into();
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    assert_eq!(swept.boundaries()[0].len(), 3 * 3 + 2);
    let length = 1.0 + PI / 2.0 + 2.0;
    assert_solid(
        &from_modeling(&swept),
        PI * radius * radius * length,
        &[0],
        TOL,
    );
}

/// A disc around a full circle of four arcs: a torus, no caps, genus one.
#[test]
fn closed_planar_path_gives_a_torus() {
    let (radius, big) = (0.3, 2.0);
    let start = Point3::new(big, 0.0, 0.0);
    let profile = disc(start, Vector3::unit_y(), radius);
    let vertex = builder::vertex(start);
    let path: MWire = builder::rsweep(&vertex, Point3::origin(), Vector3::unit_z(), Rad(7.0), 4);
    assert!(path.is_closed());
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    assert_eq!(swept.boundaries()[0].len(), 4 * 3);
    let pappus = 2.0 * PI * big * PI * radius * radius;
    assert_solid(&from_modeling(&swept), pappus, &[1], TOL);
}

#[test]
fn polyline_corners_are_mitered_and_tight_paths_are_rejected() {
    let profile = disc(Point3::origin(), Vector3::unit_x(), 0.6);
    let v0 = builder::vertex(Point3::origin());
    let v1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
    let v2 = builder::vertex(Point3::new(1.0, 1.0, 0.0));
    let corner: MWire = vec![builder::line(&v0, &v1), builder::line(&v1, &v2)].into();
    let swept = builder::sweep_along_wire(&profile, &corner, TOL).unwrap();
    assert!(swept.is_geometric_consistent());
    assert_solid(&from_modeling(&swept), PI * 0.6 * 0.6 * 2.0, &[0], TOL);
    let reversal: MWire = vec![builder::line(&v0, &v1), builder::line(&v1, &v0)].into();
    assert_eq!(
        builder::sweep_along_wire(&profile, &reversal, TOL).unwrap_err(),
        Error::PathNotSmooth(1)
    );
    let too_wide = disc(Point3::origin(), Vector3::unit_x(), 1.5);
    assert!(matches!(
        builder::sweep_along_wire(&too_wide, &corner, TOL),
        Err(Error::PathTooTight(_))
    ));
    let tight: MWire = vec![arc(
        &v0,
        Point3::new(0.0, 0.5, 0.0),
        Vector3::unit_z(),
        PI / 2.0,
    )]
    .into();
    assert_eq!(
        builder::sweep_along_wire(&profile, &tight, TOL).unwrap_err(),
        Error::PathTooTight(0)
    );
}

/// A straight B-spline path, with uneven speed, moves the square by translations, and the loft
/// through the translated copies is the prism `tsweep` gives.
#[test]
fn square_along_a_straight_spline_matches_tsweep() {
    let profile = square(0.4);
    let v0 = builder::vertex(Point3::origin());
    let v1 = builder::vertex(Point3::new(2.0, 0.0, 0.0));
    let inner = vec![Point3::new(0.3, 0.0, 0.0), Point3::new(1.6, 0.0, 0.0)];
    let path: MWire = vec![builder::bezier(&v0, &v1, inner)].into();
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    let extruded: MSolid = builder::tsweep(&profile, Vector3::unit_x() * 2.0);
    assert_eq!(swept.boundaries()[0].len(), extruded.boundaries()[0].len());
    assert!((volume(&swept) - volume(&extruded)).abs() < 1e-9);
    assert_solid(&from_modeling(&swept), 0.16 * 2.0, &[0], TOL);
}

/// The square along a B-spline that leaves its plane: a closed solid whose volume at the
/// default division agrees with a division a hundred times finer.
#[test]
fn square_along_a_non_planar_spline() {
    let profile = square(0.2);
    let v0 = builder::vertex(Point3::origin());
    let v1 = builder::vertex(Point3::new(2.0, 1.0, 1.0));
    let inner = vec![Point3::new(1.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.5)];
    let path: MWire = vec![builder::bezier(&v0, &v1, inner)].into();
    let swept = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    let solid = from_modeling(&swept);
    assert_topology(&solid, &[0]);
    assert_mesh_closed(&solid, TOL);
    let fine = builder::sweep_along_wire(&profile, &path, TOL / 100.0).unwrap();
    let (coarse, reference) = (volume_at(&swept, 1e-5), volume_at(&fine, 1e-5));
    assert!(
        (coarse - reference).abs() < 1e-4,
        "volume {coarse} against the fine reference {reference}"
    );
}

#[test]
fn closed_rectangle_has_exact_miter_volume_and_step() {
    let profile = square(0.8);
    let vertices = [
        Point3::origin(),
        Point3::new(6., 0., 0.),
        Point3::new(6., 4., 0.),
        Point3::new(0., 4., 0.),
    ]
    .map(builder::vertex);
    let path: MWire = (0..4)
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % 4]))
        .collect();
    let solid = builder::sweep_along_wire(&profile, &path, TOL).unwrap();
    assert!(solid.is_geometric_consistent());
    assert_solid(&solid, 0.64 * 20., &[1], TOL);
    assert_step(&solid, 0.64 * 20., TOL);
}

// Integrate analytic planar sections of the cylinder/torus elbow. Green's theorem
// gives each section's area from two lines and two circular arcs; z=r*sin(t)
// removes the endpoint square-root singularity. No kernel intersections or mesh enter.
fn line_arc_corner_volume(radius: f64, big: f64, line: f64, tail: f64) -> f64 {
    let area = |h: f64| {
        let inner = big - h;
        let outer = big + h;
        let xi = big - (big * big - 2. * big * h).sqrt();
        let xo = big - (big * big + 2. * big * h).sqrt();
        let ti = PI + (h / inner).asin();
        let to = PI - (h / outer).asin();
        let circular = |r: f64, a: f64, b: f64| r * r * (b - a) + big * r * (b.sin() - a.sin());
        let cross = |a: (f64, f64), b: (f64, f64)| a.0 * b.1 - a.1 * b.0;
        let sum = cross((-line, -h), (xi, -h))
            + circular(inner, ti, PI / 2.)
            + cross((big, inner), (big, outer))
            + circular(outer, PI / 2., to)
            + cross((xo, h), (-line, h))
            + cross((-line, h), (-line, -h));
        sum / 2. + 2. * h * tail
    };
    let count = 2048;
    let dt = PI / count as f64;
    (0..=count)
        .map(|i| {
            let t = -PI / 2. + dt * i as f64;
            let h = radius * t.cos();
            let weight = if i == 0 || i == count {
                1.
            } else if i % 2 == 0 {
                2.
            } else {
                4.
            };
            weight * area(h) * radius * t.cos()
        })
        .sum::<f64>()
        * dt
        / 3.
}

#[test]
fn disc_along_line_arc_line_with_a_nontangent_corner() {
    let (r, big, line, tail) = (0.3, 4., 4., 2.);
    let a = builder::vertex(Point3::new(-line, 0., 0.));
    let b = builder::vertex(Point3::origin());
    let center = Point3::new(big, 0., 0.);
    let bend = arc(&b, center, -Vector3::unit_z(), PI / 2.);
    let end = builder::vertex(bend.back().point() + Vector3::unit_x() * tail);
    let path: MWire = vec![
        builder::line(&a, &b),
        bend.clone(),
        builder::line(bend.back(), &end),
    ]
    .into();
    let result =
        truck_shapeops::try_sweep_along_wire(&disc(a.point(), Vector3::unit_x(), r), &path, TOL)
            .unwrap();
    assert_eq!(result.faces.len(), result.solid.face_iter().count());
    let expected = line_arc_corner_volume(r, big, line, tail);
    assert_solid(&result.solid, expected, &[0], TOL);
    let fine = volume_at(&result.solid, 0.00001);
    assert!((fine - expected).abs() < 0.00005, "{fine} vs {expected}");
    assert_step(&result.solid, expected, TOL);
}

fn four_arc_loop(radius: f64) -> (MFace, MWire) {
    let v = [
        Point3::new(0., 0., 0.),
        Point3::new(6., 0., 0.),
        Point3::new(6., 6., 0.),
        Point3::new(0., 6., 0.),
    ]
    .map(builder::vertex);
    let d = 27_f64.sqrt();
    let centers = [
        Point3::new(3., d, 0.),
        Point3::new(6. - d, 3., 0.),
        Point3::new(3., 6. - d, 0.),
        Point3::new(d, 3., 0.),
    ];
    let path: MWire = (0..4)
        .map(|i| {
            let mid = builder::rotated(&v[i], centers[i], Vector3::unit_z(), Rad(PI / 6.)).point();
            builder::circle_arc(&v[i], &v[(i + 1) % 4], mid)
        })
        .collect();
    let curve = path[0].oriented_curve();
    (
        disc(
            v[0].point(),
            curve.der(curve.range_tuple().0).normalize(),
            radius,
        ),
        path,
    )
}

fn four_arc_volume(radius: f64) -> f64 {
    let area = |r: f64| {
        let d = 27_f64.sqrt();
        let s = (3. + d - (2. * r * r - (d - 3.).powi(2)).sqrt()) / 2.;
        let a = (s - d).atan2(s - 3.);
        let b = (s - d).atan2(3. - s);
        2. * (r * r * (b - a) - (d - 3.) * r * (b.cos() - a.cos()))
    };
    let count = 2048;
    let dt = PI / count as f64;
    (0..=count)
        .map(|i| {
            let t = -PI / 2. + dt * i as f64;
            let h = radius * t.cos();
            let weight = if i == 0 || i == count {
                1.
            } else if i % 2 == 0 {
                2.
            } else {
                4.
            };
            weight * (area(6. + h) - area(6. - h)) * radius * t.cos()
        })
        .sum::<f64>()
        * dt
        / 3.
}

#[test]
fn four_arcs_with_corners_close_with_undeformed_surfaces() {
    let (profile, path) = four_arc_loop(0.2);
    let solid = truck_shapeops::try_sweep_along_wire(&profile, &path, TOL)
        .unwrap()
        .solid;
    let expected = four_arc_volume(0.2);
    assert_solid(&solid, expected, &[1], TOL);
    assert_step(&solid, expected, TOL);
}

#[test]
fn rounded_loop_with_one_sharp_closing_corner() {
    let a = builder::vertex(Point3::origin());
    let b = builder::vertex(Point3::new(5., 0., 0.));
    let first = arc(&b, Point3::new(5., 1., 0.), Vector3::unit_z(), PI / 2.);
    let c = builder::vertex(Point3::new(6., 3., 0.));
    let second = arc(&c, Point3::new(5., 3., 0.), Vector3::unit_z(), PI / 2.);
    let d = builder::vertex(Point3::new(1., 4., 0.));
    let third = arc(&d, Point3::new(1., 3., 0.), Vector3::unit_z(), PI / 2.);
    let path: MWire = vec![
        builder::line(&a, &b),
        first.clone(),
        builder::line(first.back(), &c),
        second.clone(),
        builder::line(second.back(), &d),
        third.clone(),
        builder::line(third.back(), &a),
    ]
    .into();
    let solid =
        truck_shapeops::try_sweep_along_wire(&disc(a.point(), Vector3::unit_x(), 0.1), &path, TOL)
            .unwrap()
            .solid;
    let expected = PI * 0.01 * (14. + 3. * PI / 2.);
    assert_solid(&solid, expected, &[1], TOL);
    assert_step(&solid, expected, TOL);
}

#[test]
fn collapsed_closed_miters_and_reversals_name_the_failing_corner() {
    let v = [
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(1., 1., 0.),
        Point3::new(0., 1., 0.),
    ]
    .map(builder::vertex);
    let path: MWire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let profile = square(2.);
    let before = serde_json::to_string(&profile).unwrap();
    let error = truck_shapeops::try_sweep_along_wire(&profile, &path, TOL).unwrap_err();
    assert!(error.to_string().contains("tight"), "{error}");
    assert_eq!(serde_json::to_string(&profile).unwrap(), before);
    let path: MWire = vec![builder::line(&v[0], &v[1]), builder::line(&v[1], &v[0])].into();
    let error = truck_shapeops::try_sweep_along_wire(&profile, &path, TOL).unwrap_err();
    assert_eq!(error.context.selection_index, Some(1));
}
