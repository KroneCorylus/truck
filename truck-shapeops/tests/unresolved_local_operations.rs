//! Local operations on bodies with an edge that is an intersection curve without a point at some
//! parameter. Each has a control whose curve has every point. Also edits that need such a curve
//! past its end, where it never has one.

use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::local::*;

type Result<T> = std::result::Result<T, Diagnostic>;

const RADIUS: f64 = 12.;
const HEIGHT: f64 = 10.;

/// The distance of the chord of [`segment`] from the axis of its arc.
fn chord() -> f64 { RADIUS * f64::cos(0.5) }

/// The area between an arc and a chord at `distance` from its center.
fn segment_area(radius: f64, distance: f64) -> f64 {
    radius * radius * f64::acos(distance / radius)
        - distance * f64::sqrt(radius * radius - distance * distance)
}

/// A prism over an arc of one radian around the `x` axis and its chord.
fn segment() -> Solid {
    let at = |t: f64| Point3::new(RADIUS * t.cos(), RADIUS * t.sin(), 0.);
    let (a, b) = (builder::vertex(at(-0.5)), builder::vertex(at(0.5)));
    let wire: Wire = vec![builder::circle_arc(&a, &b, at(0.)), builder::line(&b, &a)].into();
    let base: Face = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&base, Vector3::unit_z() * HEIGHT)
}

/// A plate of side 10 and thickness 1 with holes of radius 1 at (3, 3) and (7, 7).
fn plate() -> Solid {
    let corners = [(0., 0.), (10., 0.), (10., 10.), (0., 10.)];
    let v = corners.map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let outer: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let hole = |x: f64| {
        let center = Point3::new(x, x, 0.);
        let start = builder::vertex(center + Vector3::unit_x());
        builder::rsweep(&start, center, -Vector3::unit_z(), Rad(7.), 3)
    };
    let base: Face = builder::try_attach_plane(&[outer, hole(3.), hole(7.)]).unwrap();
    builder::tsweep(&base, Vector3::unit_z())
}

/// A box of 2 by 3 by 1 with its edge at (2, 0) rounded.
fn rounded() -> Solid {
    let s = 0.5 * f64::sqrt(0.5);
    let corners = [(0., 0.), (1.5, 0.), (2., 0.5), (2., 3.), (0., 3.)];
    let v = corners.map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let wire: Wire = vec![
        builder::line(&v[0], &v[1]),
        builder::circle_arc(&v[1], &v[2], Point3::new(1.5 + s, 0.5 - s, 0.)),
        builder::line(&v[2], &v[3]),
        builder::line(&v[3], &v[4]),
        builder::line(&v[4], &v[0]),
    ]
    .into();
    let base: Face = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&base, Vector3::unit_z())
}

/// `solid` with the edge through `point` replaced by the intersection curve of its faces. With a
/// gap, its leader stands still there, which leaves no normal plane to find a point in.
fn implicit(solid: Solid, point: Point3, gap: Option<f64>) -> Solid {
    let edge = solid
        .edge_iter()
        .find(|edge| {
            let curve = edge.curve();
            let t = curve.search_nearest_parameter(point, None, 100);
            t.is_some_and(|t| {
                let (a, b) = curve.range_tuple();
                a <= t && t <= b && curve.subs(t).near(&point)
            })
        })
        .unwrap()
        .clone();
    let beside: Vec<Surface> = solid
        .face_iter()
        .filter(|face| face.edge_iter().any(|e| e.id() == edge.id()))
        .map(Face::surface)
        .collect();
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    let at = |t: f64| curve.subs(a + (b - a) * t);
    let (knots, points) = match gap {
        None => (vec![0., 0., 0.5, 1., 1.], vec![at(0.), at(0.5), at(1.)]),
        Some(t) => (
            vec![0., 0., t - 0.001, t + 0.001, 1., 1.],
            vec![at(0.), at(t), at(t), at(1.)],
        ),
    };
    let leader = BSplineCurve::new(KnotVec::from(knots), points);
    let curve = IntersectionCurve::new(beside[0].clone(), beside[1].clone(), leader);
    assert_eq!(curve.try_subs(gap.unwrap_or(0.5)).is_some(), gap.is_none());
    edge.set_curve(curve.into());
    solid
}

/// The one face with `point` inside its surface and a normal along `normal` there.
fn face(solid: &Solid, point: Point3, normal: Vector3) -> FaceID {
    let mut faces = solid.face_iter().filter(|face| {
        let surface = face.oriented_surface();
        let found = surface.search_parameter(point, None, 100);
        found.is_some_and(|(u, v)| surface.normal(u, v).dot(normal) > 0.9)
    });
    let found = faces.next().unwrap().id();
    assert!(faces.next().is_none());
    found
}

fn top(solid: &Solid) -> FaceID { face(solid, Point3::new(11., 0., HEIGHT), Vector3::unit_z()) }

fn wall(solid: &Solid) -> FaceID { face(solid, Point3::new(RADIUS, 0., 5.), Vector3::unit_x()) }

fn flat(solid: &Solid) -> FaceID { face(solid, Point3::new(chord(), 0., 5.), -Vector3::unit_x()) }

fn hole(solid: &Solid) -> Vec<FaceID> {
    let inside = |face: &&Face| {
        !matches!(face.surface(), Surface::Plane(_)) && face.vertex_iter().all(|v| v.point().x < 5.)
    };
    solid.face_iter().filter(inside).map(Face::id).collect()
}

fn volume(solid: &Solid) -> f64 {
    let mesh = solid.triangulation(0.00001);
    assert!(mesh.face_iter().all(|face| face.surface().is_some()));
    mesh.to_polygon().volume()
}

#[track_caller]
fn assert_body(solid: &Solid, (faces, expected): (usize, f64)) {
    assert_eq!(solid.face_iter().count(), faces);
    let found = volume(solid);
    assert!((found / expected - 1.).abs() < 1e-4, "{found} {expected}");
}

/// Runs `operation` with and without a gap in the curve of the edge through `point`.
#[track_caller]
fn check(
    solid: fn() -> Solid,
    point: Point3,
    gap: f64,
    operation: impl Fn(&Solid) -> Result<Solid>,
    expected: (usize, f64),
    refused: (Code, &str),
) {
    let healthy = operation(&implicit(solid(), point, None));
    assert_body(&healthy.unwrap(), expected);
    let error = operation(&implicit(solid(), point, Some(gap))).unwrap_err();
    assert_eq!((error.code, error.stage), refused, "{error}");
}

const SAMPLE: (Code, &str) = (Code::ProjectionFailed, "sample_boundary");
const PARAMETERIZE: (Code, &str) = (Code::ProjectionFailed, "parameterize_boundary");

fn top_arc() -> Point3 { Point3::new(RADIUS, 0., HEIGHT) }

fn hole_arc(center: f64) -> Point3 {
    let (sin, cos) = (-std::f64::consts::FRAC_PI_3).sin_cos();
    Point3::new(center + cos, center + sin, 1.)
}

fn move_top(solid: &Solid) -> Result<Solid> {
    try_move_faces(solid, &[top(solid)], Vector3::unit_z())
}

fn raised() -> (usize, f64) { (4, segment_area(RADIUS, chord()) * (HEIGHT + 1.)) }

#[test]
fn move_face() { check(segment, top_arc(), 0.5, move_top, raised(), PARAMETERIZE); }

#[test]
fn offset_face() {
    let offset = |solid: &Solid| try_offset_faces(solid, &[top(solid)], 1.);
    check(segment, top_arc(), 0.5, offset, raised(), PARAMETERIZE);
}

fn replace_flat(solid: &Solid) -> Result<Solid> {
    let at = |y, z| Point3::new(chord() + 0.5, y, z);
    let plane = Plane::new(at(0., 0.), at(0., 1.), at(1., 0.));
    try_replace_surfaces(solid, &[(flat(solid), plane.into())])
}

fn narrowed() -> (usize, f64) { (4, segment_area(RADIUS, chord() + 0.5) * HEIGHT) }

#[test]
fn replace_face() {
    check(
        segment,
        top_arc(),
        0.5,
        replace_flat,
        narrowed(),
        PARAMETERIZE,
    );
}

/// The gap is where the arc has to be cut, which the samples of its loops miss. The faces beside
/// it are whole there, so the arc is found again.
#[test]
fn replace_face_to_a_gap() {
    let cut = 0.5 - f64::acos((chord() + 0.5) / RADIUS);
    for gap in [None, Some(cut)] {
        let narrow = replace_flat(&implicit(segment(), top_arc(), gap)).unwrap();
        assert_body(&narrow, narrowed());
    }
}

/// Turning the flat face about its edge at the start of the arc moves the end of the arc.
#[test]
fn replace_face_past_the_end_of_an_arc() {
    let pivot = Vector3::new(chord(), -RADIUS * f64::sin(0.5), 0.);
    for angle in [-0.03, -0.0001, 0.0001, 0.03] {
        let solid = implicit(segment(), top_arc(), None);
        let id = flat(&solid);
        let surface = solid.face_iter().find(|f| f.id() == id).unwrap().surface();
        let turn = Matrix4::from_translation(pivot)
            * Matrix4::from_axis_angle(Vector3::unit_z(), Rad(angle))
            * Matrix4::from_translation(-pivot);
        let turned = try_replace_surfaces(&solid, &[(id, surface.transformed(turn))]);
        let half = 0.5 + angle;
        let area = segment_area(RADIUS, RADIUS * half.cos());
        assert_body(&turned.unwrap(), (4, area * HEIGHT));
    }
}

/// A block of 10 by 10 by 4 less a cylinder of radius 2 centered at `center` along its side.
fn grooved(center: f64) -> Solid {
    let corners = [(0., 0.), (10., 0.), (10., 10.), (0., 10.)];
    let v = corners.map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let wire: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let base: Face = builder::try_attach_plane(&[wire]).unwrap();
    let block: Solid = builder::tsweep(&base, Vector3::unit_z() * 4.);
    let axis = Point3::new(center, 5., -1.);
    let start = builder::vertex(axis + 2. * Vector3::unit_x());
    let circle = builder::rsweep(&start, axis, Vector3::unit_z(), Rad(7.), 4);
    let base: Face = builder::try_attach_plane(&[circle]).unwrap();
    let post: Solid = builder::tsweep(&base, Vector3::unit_z() * 6.);
    truck_shapeops::try_subtract(&block, &post, 0.01).unwrap()
}

/// Moving the side of a grooved block extends or cuts the arcs a boolean left at the groove.
#[test]
fn offset_the_side_of_a_groove() {
    let offset = |center: f64, distance: f64| {
        let solid = grooved(center);
        let side = |face: &&Face| matches!(face.oriented_surface(), Surface::Plane(p) if p.normal().x > 0.9);
        let sides: Vec<_> = solid.face_iter().filter(side).map(Face::id).collect();
        let faces = solid.face_iter().count();
        try_offset_faces(&solid, &sides, distance).map(|solid| (solid, faces))
    };
    for (center, distance) in [(9.5, 1.), (10.5, 1.), (10.5, -0.5)] {
        let (moved, faces) = offset(center, distance).unwrap();
        let side = 10. + distance;
        let groove = segment_area(2., center - side);
        assert_body(&moved, (faces, 4. * (10. * side - groove)));
    }
    // The faces of the groove beside the side end at its axis, and would vanish.
    let error = offset(9.5, -0.5).unwrap_err();
    assert_eq!(
        (error.code, error.stage),
        (Code::ProjectionFailed, "trim_edges")
    );
}

fn draft_wall(solid: &Solid) -> Result<Solid> {
    let plane = Plane::xy();
    try_draft(solid, &[wall(solid)], &plane, Vector3::unit_z(), Rad(0.01))
}

/// Simpson's rule over the height, exact for the nearly linear change of the area.
fn drafted() -> (usize, f64) {
    let area = |z: f64| segment_area(RADIUS + z * f64::tan(0.01), chord());
    (
        4,
        (area(0.) + 4. * area(HEIGHT / 2.) + area(HEIGHT)) * HEIGHT / 6.,
    )
}

#[test]
fn draft_face() { check(segment, top_arc(), 0.5, draft_wall, drafted(), SAMPLE); }

/// The edge to a wall that would have to follow if it were tangent, which cannot be told.
#[test]
fn draft_beside_an_unknown_tangent() {
    let side = Point3::new(chord(), RADIUS * f64::sin(0.5), 5.);
    check(segment, side, 0.2, draft_wall, drafted(), SAMPLE);
}

#[test]
fn shell_with_an_opening() {
    let open = |solid: &Solid| try_shell(solid, &[top(solid)], 0.5);
    let cavity = segment_area(RADIUS - 0.5, chord() + 0.5) * (HEIGHT - 0.5);
    let expected = (7, segment_area(RADIUS, chord()) * HEIGHT - cavity);
    check(segment, top_arc(), 0.5, open, expected, SAMPLE);
}

#[test]
fn delete_round() {
    let round = |solid: &Solid| {
        let round = solid
            .face_iter()
            .find(|f| !matches!(f.surface(), Surface::Plane(_)));
        try_delete_face(solid, round.unwrap().id())
    };
    let s = 0.5 * f64::sqrt(0.5);
    let arc = Point3::new(1.5 + s, 0.5 - s, 1.);
    check(rounded, arc, 0.5, round, (6, 6.), PARAMETERIZE);
}

fn hole_area() -> f64 { std::f64::consts::PI }

#[test]
fn delete_hole() {
    let fill = |solid: &Solid| try_delete_faces(solid, &hole(solid));
    check(
        plate,
        hole_arc(3.),
        0.5,
        fill,
        (9, 100. - hole_area()),
        SAMPLE,
    );
}

fn move_hole(solid: &Solid) -> Result<Solid> {
    let moved = try_move_faces(solid, &hole(solid), Vector3::new(4., 0., 0.))?;
    assert!(moved
        .vertex_iter()
        .any(|v| v.point().near(&Point3::new(8., 3., 1.))));
    Ok(moved)
}

#[test]
fn move_hole_or_past_a_hole() {
    for center in [3., 7.] {
        let expected = (12, 100. - 2. * hole_area());
        check(
            plate,
            hole_arc(center),
            0.5,
            move_hole,
            expected,
            PARAMETERIZE,
        );
    }
}

#[test]
fn attach_plane() {
    let attach = |gap| {
        let solid = implicit(segment(), top_arc(), gap);
        let id = top(&solid);
        let end = solid.face_iter().find(|face| face.id() == id).unwrap();
        builder::try_attach_plane::<Curve, Surface>(end.boundaries())
    };
    let normal = attach(None).unwrap().oriented_surface().normal(0., 0.);
    assert!(normal.near(&Vector3::unit_z()));
    let error = attach(Some(0.5)).unwrap_err();
    assert_eq!(error, truck_modeling::errors::Error::UnresolvedCurve);
    assert_eq!(error.code(), "TRUCK_MODELING_UNRESOLVED_CURVE");
}
