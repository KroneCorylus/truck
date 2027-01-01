//! Faces with several boundaries on flat, periodic and polar surfaces. The areas are closed form.

use std::f64::consts::{PI, TAU};
use truck_meshalgo::prelude::*;
use truck_modeling::*;

const TOL: f64 = 0.002;

/// Corners of a loop in the parameters of a surface, with the face on the left.
type Loop = Vec<(f64, f64)>;

/// Puts a loop given by angle and height into the parameters of a surface.
type Place = fn(Loop) -> Loop;

fn rectangle(u: (f64, f64), v: (f64, f64)) -> Loop {
    vec![(u.0, v.0), (u.1, v.0), (u.1, v.1), (u.0, v.1)]
}

fn reversed(mut points: Loop) -> Loop {
    points.reverse();
    points
}

/// A face whose edges are straight in the parameters of `surface`.
fn face(surface: &Surface, loops: &[Loop]) -> Face {
    let wire = |corners: &Loop| -> Wire {
        let point = |i: usize| surface.subs(corners[i].0, corners[i].1);
        // The end of a rim is its first vertex one period on.
        let is_rim = point(0).near(&point(corners.len() - 1));
        let count = corners.len() - usize::from(is_rim);
        let vertices: Vec<_> = (0..count).map(|i| builder::vertex(point(i))).collect();
        let edge = |i: usize| {
            let ends = [corners[i], corners[(i + 1) % corners.len()]];
            let line = BSplineCurve::new(
                KnotVec::bezier_knot(1),
                ends.map(|(u, v)| Point2::new(u, v)).to_vec(),
            );
            let curve = PCurve::new(line, surface.clone()).to_same_geometry();
            Edge::new(&vertices[i], &vertices[(i + 1) % count], curve)
        };
        (0..count).map(edge).collect()
    };
    Face::new(loops.iter().map(wire).collect(), surface.clone())
}

fn mesh_area(mesh: &PolygonMesh) -> f64 {
    let areas = mesh.faces().triangle_iter().map(|triangle| {
        let [a, b, c] = triangle.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    areas.sum()
}

/// The areas of every kind of mesh of `face`.
fn mesh_areas(face: &Face) -> [(&'static str, Option<f64>); 4] {
    let shell: Shell = vec![face.clone()].into();
    let compressed = shell.compress();
    [
        ("shell", shell.triangulation(TOL)[0].surface()),
        ("robust shell", shell.robust_triangulation(TOL)[0].surface()),
        (
            "compressed",
            compressed.triangulation(TOL).faces[0].surface.clone(),
        ),
        (
            "robust compressed",
            compressed.robust_triangulation(TOL).faces[0]
                .surface
                .clone(),
        ),
    ]
    .map(|(name, mesh)| (name, mesh.map(|mesh| mesh_area(&mesh))))
}

#[track_caller]
fn assert_area(surface: &Surface, loops: &[Loop], expected: f64) {
    let face = face(surface, loops);
    for face in [face.clone(), face.inverse()] {
        assert_eq!(boundaries_agree(&face, TOL), Some(true), "{loops:?}");
        for (name, area) in mesh_areas(&face) {
            let area = area.unwrap_or_else(|| panic!("{name} has no mesh of {loops:?}"));
            let error = (area - expected).abs() / expected;
            assert!(error < 2.5e-3, "{name}: {area}, not {expected}: {loops:?}");
        }
    }
}

#[track_caller]
fn assert_refused(surface: &Surface, loops: &[Loop]) {
    let face = face(surface, loops);
    for face in [face.clone(), face.inverse()] {
        assert_eq!(boundaries_agree(&face, TOL), Some(false), "{loops:?}");
        for (name, area) in mesh_areas(&face) {
            assert_eq!(area, None, "{name}: {loops:?}");
        }
    }
}

fn revolved(curve: Curve) -> Surface {
    let surface = RevolutedCurve::by_revolution(curve, Point3::origin(), Vector3::unit_z());
    Surface::RevolutedCurve(Processor::new(surface))
}

/// An arc of the unit circle around `center` in the xz plane.
fn upright_arc(center: f64, range: (f64, f64)) -> Curve {
    let upright =
        Matrix4::from_translation(center * Vector3::unit_x()) * Matrix4::from_angle_x(Rad(PI / 2.));
    let arc = TrimmedCurve::new(UnitCircle::new(), range);
    Curve::Conic(Processor::new(arc).transformed(upright))
}

/// Swaps the parameters for a surface of revolution, whose angle is the second one.
fn turned(points: Loop) -> Loop { reversed(points.into_iter().map(|(u, v)| (v, u)).collect()) }

/// A boundary all the way around at the height `v`, with the face above or below it.
fn rim(v: f64, face_above: bool) -> Loop {
    let rim = (0..=4).map(|i| (TAU * i as f64 / 4., v)).collect();
    match face_above {
        true => rim,
        false => reversed(rim),
    }
}

/// Angles of holes: away from the seam, across it, and next to it.
const ANGLES: [f64; 3] = [3., 0., 6.];

#[test]
fn flat_holes() {
    let plane = Surface::from(Plane::xy());
    let outer = rectangle((0., 4.), (0., 4.));
    let holes = [1., 2.5].map(|u| rectangle((u, u + 1.), (1., 2.)));
    let [first, second] = holes.clone();
    let [cut_first, cut_second] = holes.map(reversed);

    assert_area(&plane, &[outer.clone(), cut_first.clone()], 15.);
    assert_area(&plane, &[cut_first.clone(), outer.clone()], 15.);
    let both = [outer.clone(), cut_first.clone(), cut_second.clone()];
    assert_area(&plane, &both, 14.);
    assert_area(&plane, &[first.clone(), second.clone()], 2.);
    let island = rectangle((1.25, 1.75), (1.25, 1.75));
    assert_area(&plane, &[outer.clone(), cut_first.clone(), island], 15.25);

    assert_refused(&plane, &[outer.clone(), first.clone()]);
    assert_refused(&plane, &[first.clone(), outer.clone()]);
    assert_refused(&plane, &[outer.clone(), cut_first.clone(), second]);
    assert_refused(&plane, &[reversed(outer.clone()), first]);
    assert_refused(&plane, &[reversed(outer), cut_first]);
}

#[test]
fn holes_around_a_cylinder() {
    let circle = TrimmedCurve::new(UnitCircle::new(), (0., TAU));
    let circle = Curve::Conic(Processor::new(circle));
    let extruded = ExtrudedCurve::by_extrusion(circle, 4. * Vector3::unit_z());
    let line = Line(Point3::new(1., 0., 0.), Point3::new(1., 0., 4.));
    let surfaces: [(Surface, Place); 2] = [
        (extruded.into(), |points| points),
        (revolved(Curve::Line(line)), turned),
    ];
    for (surface, place) in surfaces {
        let rims = [rim(0.1, true), rim(0.9, false)].map(place);
        for angle in ANGLES {
            let hole = |turn: f64| {
                let middle = angle + turn;
                place(rectangle((middle - 0.2, middle + 0.2), (0.4, 0.6)))
            };
            let patch = place(rectangle((angle - 1.5, angle + 1.5), (0.1, 0.9)));
            for turn in [-1., 0., 1.] {
                let loops = [patch.clone(), reversed(hole(turn))];
                assert_area(&surface, &loops, 3. * 3.2 - 0.4 * 0.8);
                assert_refused(&surface, &[patch.clone(), hole(turn)]);
            }
            let tube = |holes: &[Loop]| [&rims[..], holes].concat();
            let expected = TAU * 3.2 - 0.4 * 0.8;
            assert_area(&surface, &tube(&[reversed(hole(0.))]), expected);
            let holes = [0., 1., 3.].map(|turn| reversed(hole(turn)));
            assert_area(&surface, &tube(&holes), TAU * 3.2 - 3. * 0.4 * 0.8);
            assert_refused(&surface, &tube(&[hole(0.)]));
            assert_refused(&surface, &tube(&[reversed(hole(0.)), hole(1.)]));
        }
        // Both rims have the face above them.
        assert_refused(&surface, &[rim(0.1, true), rim(0.9, true)].map(place));
    }
}

#[test]
fn holes_around_a_pole() {
    let line = Line(Point3::origin(), Point3::new(2., 0., 2.));
    let cone = revolved(Curve::Line(line));
    let sphere = revolved(upright_arc(0., (-PI / 2., PI / 2.)));
    let (south, north) = sphere.try_range_tuple().0.expect("a bounded meridian");
    let latitude = |v: f64| south + (north - south) * v;
    for angle in ANGLES {
        let hole = |v: [f64; 2]| turned(rectangle((angle - 0.2, angle + 0.2), (v[0], v[1])));
        // The area of a cone within the slant height s is pi s^2 sin(45 deg).
        let slant = |v: f64| v * f64::sqrt(8.);
        let sector = |angle: f64, v: f64| angle / 2. * slant(v).powi(2) * f64::sqrt(0.5);
        let expected = sector(TAU, 0.9) - sector(0.4, 0.6) + sector(0.4, 0.4);
        let rim = turned(rim(0.9, false));
        let loops = [rim.clone(), reversed(hole([0.4, 0.6]))];
        assert_area(&cone, &loops, expected);
        assert_refused(&cone, &[rim, hole([0.4, 0.6])]);

        let hole = hole([0.4, 0.6].map(latitude));
        let cut = 0.4 * 2. * f64::sin(0.1 * PI);
        assert_area(&sphere, &[reversed(hole.clone())], 2. * TAU - cut);
        assert_area(&sphere, &[hole], cut);
    }
}

#[test]
fn holes_around_a_torus() {
    let torus = revolved(upright_arc(3., (0., TAU)));
    // Area between two angles around the tube for each unit of the angle around the axis.
    let strip = |from: f64, to: f64| 3. * (to - from) + to.sin() - from.sin();
    for angle in ANGLES {
        let hole = |middle: f64| {
            let tube = (middle - 0.2, middle + 0.2);
            let cut = 0.4 * strip(tube.0, tube.1);
            (turned(rectangle((angle - 0.2, angle + 0.2), tube)), cut)
        };
        for middle in [0., 2., 6.] {
            let (hole, cut) = hole(middle);
            assert_area(&torus, &[reversed(hole)], 3. * TAU * TAU - cut);
        }
        // The last two bands reach and cross the seam around the tube.
        for (from, to) in [(0.3, 0.9), (0.6, 1.), (0.9, 1.2)] {
            let (from, to) = (TAU * from, TAU * to);
            let rims = [rim(from, true), rim(to, false)].map(turned);
            let band = TAU * strip(from, to);
            assert_area(&torus, &rims, band);
            for part in [0.3, 0.5] {
                let (hole, cut) = hole(from + (to - from) * part);
                let trimmed = |hole: Loop| [&rims[..], &[hole]].concat();
                assert_area(&torus, &trimmed(reversed(hole.clone())), band - cut);
                assert_refused(&torus, &trimmed(hole));
            }
        }
    }
}

/// The origin of the parameters does not change which side a hole lies on.
#[test]
fn parameters_far_from_their_origin() {
    for far in [1e6, 1e9, -1e9] {
        // Either the face or the origin of the plane is far out.
        let moved = Plane::new(
            Point3::new(-far, -far, 0.),
            Point3::new(1. - far, -far, 0.),
            Point3::new(-far, 1. - far, 0.),
        );
        for plane in [Plane::xy(), moved].map(Surface::from) {
            for thin in [0.5, 1. / 64.] {
                let square = |from: f64, to: f64| {
                    let side = (far + from, far + to);
                    rectangle(side, side)
                };
                let (outer, hole) = (square(0., 2.), square(thin, 2. - thin));
                let hollow = [outer.clone(), reversed(hole.clone())];
                assert_area(&plane, &hollow, 4. - (2. - 2. * thin).powi(2));
                assert_refused(&plane, &[outer.clone(), hole.clone()]);
                assert_refused(&plane, &[reversed(outer), hole]);
            }
        }
    }
}

/// Blends accept tolerances below the smallest one of a mesh, and need them for small parts.
#[test]
fn small_faces_and_tolerances() {
    for (size, tol) in [(1., 1e-7), (1e-2, 1e-7), (1e-3, 1e-9), (1e-4, 1e-10)] {
        let plane: Surface = Plane::xy().into();
        let line = Line(Point3::new(size, 0., 0.), Point3::new(size, 0., 4. * size));
        let cylinder = revolved(Curve::Line(line));
        let flat = |points: Loop| -> Loop {
            let scaled = points.into_iter().map(|(u, v)| (u * size, v * size));
            scaled.collect()
        };
        for angle in ANGLES {
            let outer = rectangle((angle - 1.5, angle + 1.5), (0.1, 0.9));
            let hole = rectangle((angle + 0.5, angle + 1.), (0.4, 0.6));
            for (surface, place) in [
                (&plane, &flat as &dyn Fn(Loop) -> Loop),
                (&cylinder, &turned),
            ] {
                let [outer, hole] = [&outer, &hole].map(|points| place(points.clone()));
                let agree = |hole| boundaries_agree(&face(surface, &[outer.clone(), hole]), tol);
                assert_eq!(agree(reversed(hole.clone())), Some(true), "{size} {tol}");
                assert_eq!(agree(hole), Some(false), "{size} {tol}");
            }
        }
    }
}
