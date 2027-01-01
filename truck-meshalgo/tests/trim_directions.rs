//! Faces with several boundaries on flat, periodic and polar surfaces. The areas are closed form.

#[path = "common/trimmed_faces.rs"]
mod trimmed_faces;

use std::f64::consts::{PI, TAU};
use trimmed_faces::*;
use truck_meshalgo::prelude::*;
use truck_modeling::*;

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

/// Rims with the face beyond them bound one only where the surface closes.
#[test]
fn faces_beyond_their_rims() {
    let circle = TrimmedCurve::new(UnitCircle::new(), (0., TAU));
    let circle = Curve::Conic(Processor::new(circle));
    let extruded = ExtrudedCurve::by_extrusion(circle, 4. * Vector3::unit_z());
    let line = |x: f64, z: f64| Line(Point3::new(1., 0., 0.), Point3::new(x, 0., z));
    let surfaces: [(Surface, Place); 4] = [
        (extruded.into(), |points| points),
        (revolved(Curve::Line(line(1., 4.))), turned),
        (revolved(Curve::Line(line(3., 4.))), turned),
        (revolved(Curve::Line(line(3., 0.))), turned),
    ];
    for (surface, place) in surfaces {
        let inverted = [rim(0.1, false), rim(0.9, true)].map(place);
        assert_refused(&surface, &inverted);
        let [low, high] = inverted.clone();
        assert_refused(&surface, &[high, low]);
        // Some of the rest is cut out, or part of the band between the rims is added to it.
        let hole = |v: (f64, f64)| place(reversed(rectangle((1., 2.), v)));
        assert_refused(&surface, &[&inverted[..], &[hole((0.95, 0.99))]].concat());
        let island = place(rectangle((1., 2.), (0.4, 0.6)));
        assert_refused(&surface, &[&inverted[..], &[island]].concat());
        // Nothing but holes, or a rim without an end.
        assert_refused(&surface, &[hole((0.2, 0.4)), hole((0.5, 0.7))]);
        let single = [
            hole((0.2, 0.4)),
            place(rim(0.1, true)),
            place(rim(0.9, false)),
        ];
        for boundary in single {
            for (name, area) in mesh_areas(&face(&surface, std::slice::from_ref(&boundary))) {
                assert_eq!(area, None, "{name}: {boundary:?}");
            }
        }
        // Two bands are no face, because nothing connects them.
        let bands = [(0.1, true), (0.3, false), (0.5, true), (0.9, false)];
        let bands = bands.map(|(v, above)| place(rim(v, above)));
        for (name, area) in mesh_areas(&face(&surface, &bands)) {
            assert_eq!(area, None, "{name}: two bands");
        }
    }

    let latitudes = [(0.2, false), (0.7, true)].map(|(v, above)| turned(rim(v, above)));
    let sphere = revolved(upright_arc(0., (-PI / 2., PI / 2.)));
    // Two caps are no face, because nothing connects them.
    assert_refused(&sphere, &latitudes);

    let strip = |from: f64, to: f64| TAU * (3. * (to - from) + to.sin() - from.sin());
    let (from, to) = (TAU * 0.2, TAU * 0.7);
    let rest = strip(to, from + TAU);
    let torus = revolved(upright_arc(3., (0., TAU)));
    let rims = [rim(from, false), rim(to, true)].map(turned);
    assert_area(&torus, &rims, rest);
    // The profile closes, but its curve has no period.
    let square = [(4., 0.), (4., 1.), (2., 1.), (2., 0.), (4., 0.)];
    let square = square.map(|(x, z)| Point3::new(x, 0., z)).to_vec();
    let square = Curve::BSplineCurve(BSplineCurve::new(KnotVec::uniform_knot(1, 4), square));
    let rims = [rim(0.125, false), rim(0.625, true)].map(turned);
    // Half of the two upright sides, and the lower of the two flat ones.
    assert_area(
        &revolved(square),
        &rims,
        TAU * (4. * 0.5 + 2. * 0.5 + 3. * 2.),
    );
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
