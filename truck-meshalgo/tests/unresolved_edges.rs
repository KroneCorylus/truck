//! Meshes of shapes with an edge that is an intersection curve without a point at some parameter.

use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_meshalgo::tessellation::{
    robust_triangulation_with_diagnostics, triangulation_with_diagnostics, MeshingDiagnostics,
};
use truck_modeling::*;

type Faces = Vec<(usize, usize)>;

fn with_workers<T: Send>(workers: usize, run: impl FnOnce() -> T + Send) -> T {
    let pool = rayon::ThreadPoolBuilder::new().num_threads(workers);
    pool.build().unwrap().install(run)
}

/// The missing faces, after checking that the report names them all with the same code and stage.
fn missing<T: MeshingDiagnostics>(
    report: truck_base::diagnostics::Report<T>,
    (code, stage): (Code, &str),
) -> Faces {
    let missing = report.value.missing_faces();
    let reported = report.diagnostics.iter().map(|error| {
        assert_eq!((error.code, error.stage), (code, stage), "{error}");
        let context = &error.context;
        (context.shell_index.unwrap(), context.face_index.unwrap())
    });
    assert_eq!(reported.collect::<Faces>(), missing);
    missing
}

const UNSAMPLED: (Code, &str) = (Code::ProjectionFailed, "sample_boundary");

/// The missing faces by every route through the mesher. They have to agree.
fn missing_by_every_route(shell: &Shell, tol: f64, expected: (Code, &str)) -> Faces {
    let compressed = shell.compress();
    let plain = |workers| {
        with_workers(workers, || {
            missing(
                triangulation_with_diagnostics(shell, tol).unwrap(),
                expected,
            )
        })
    };
    let faces = plain(1);
    assert_eq!(faces, plain(4));
    let robust = robust_triangulation_with_diagnostics(shell, tol).unwrap();
    assert_eq!(faces, missing(robust, expected));
    let robust = robust_triangulation_with_diagnostics(&compressed, tol).unwrap();
    assert_eq!(faces, missing(robust, expected));
    let plain = triangulation_with_diagnostics(&compressed, tol).unwrap();
    assert_eq!(faces, missing(plain, expected));
    faces
}

fn cube() -> Solid {
    let v = builder::vertex(Point3::origin());
    let e = builder::tsweep(&v, Vector3::unit_x());
    let f = builder::tsweep(&e, Vector3::unit_y());
    builder::tsweep(&f, Vector3::unit_z())
}

/// Leads from `front` over `middle` to `back`. At a `pause` of 1 it stands still between the
/// parameters of `gap`.
fn leader([front, middle, back]: [Point3; 3], gap: (f64, f64), pause: f64) -> BSplineCurve<Point3> {
    let knots = KnotVec::from(vec![0., 0., 0., gap.0, gap.1, 1., 1., 1.]);
    let [before, after] = [front, back].map(|p| p + (middle - p) * pause);
    BSplineCurve::new(knots, vec![front, before, middle, after, back])
}

/// An edge from the origin to (1, 0, 0) that bulges in the plane z = 0.
fn bent(bend: f64, gap: (f64, f64), pause: f64) -> Edge {
    let ends = [0., 1.].map(|x| Point3::new(x, 0., 0.));
    let knots = KnotVec::from(vec![0., 0., 0., gap.0, gap.1, 1., 1., 1.]);
    let middle = Point3::new((gap.0 + gap.1) / 2., bend, 0.);
    let [before, after] = ends.map(|p| p + (middle - p) * pause);
    let leader = BSplineCurve::new(knots, vec![ends[0], before, middle, after, ends[1]]);
    let wall = ExtrudedCurve::by_extrusion(Curve::from(leader.clone()), Vector3::unit_z());
    let plane = Plane::xy();
    let curve = IntersectionCurve::new(plane.into(), wall.into(), leader);
    let [front, back] = ends.map(builder::vertex);
    Edge::new(&front, &back, curve.into())
}

/// Replaces the curve of the edge by one without a point in its middle third.
fn break_edge(shell: &Shell, edge: &Edge) -> Faces {
    let has_edge = |i: &usize| shell[*i].edge_iter().any(|e| e.id() == edge.id());
    let faces: Vec<_> = (0..shell.len()).filter(has_edge).collect();
    let (p, q) = (edge.absolute_front().point(), edge.absolute_back().point());
    let [first, second] = [0, 1].map(|i| shell[faces[i]].surface());
    let leader = leader([p, p.midpoint(q), q], (1. / 3., 2. / 3.), 1.);
    let curve = Curve::from(IntersectionCurve::new(first, second, leader));
    assert!(curve.try_subs(0.).is_some() && curve.try_subs(0.5).is_none());
    edge.set_curve(curve);
    faces.into_iter().map(|i| (0, i)).collect()
}

#[test]
fn faces_beside_an_unresolved_edge_are_missing_and_the_others_are_unchanged() {
    let intact = cube().boundaries()[0].clone();
    assert!(missing_by_every_route(&intact, 0.01, UNSAMPLED).is_empty());
    let intact = intact.triangulation(0.01);
    for i in 0..24 {
        let shell = cube().boundaries()[0].clone();
        let edge = shell.edge_iter().nth(i).unwrap();
        let faces = break_edge(&shell, &edge);
        assert_eq!(faces.len(), 2);
        assert_eq!(missing_by_every_route(&shell, 0.01, UNSAMPLED), faces);

        let mesh = shell.triangulation(0.01);
        for ((i, face), expected) in mesh.iter().enumerate().zip(&intact) {
            if !faces.contains(&(0, i)) {
                assert_eq!(face.surface(), expected.surface());
            }
            // No chord stands in for the missing samples.
            for (meshed, source) in face.edge_iter().zip(shell[i].edge_iter()) {
                assert_eq!(meshed.curve().is_empty(), source.id() == edge.id());
            }
        }
        assert!(mesh.to_polygon().shell_condition() != ShellCondition::Closed);
    }
}

#[test]
fn solids_name_the_shell_of_an_unresolved_edge() {
    let far = builder::translated(&cube(), Vector3::new(5., 0., 0.));
    let faces = break_edge(&far.boundaries()[0], &far.edge_iter().nth(5).unwrap());
    let shells = [cube(), far].map(|solid| solid.boundaries()[0].clone());
    let solid = Solid::new(shells.to_vec());
    let faces: Faces = faces.into_iter().map(|(_, face)| (1, face)).collect();
    let report = triangulation_with_diagnostics(&solid, 0.01).unwrap();
    assert_eq!(missing(report, UNSAMPLED), faces);
    let report = triangulation_with_diagnostics(&solid.compress(), 0.01).unwrap();
    assert_eq!(missing(report, UNSAMPLED), faces);
}

#[test]
fn a_face_that_cannot_be_trimmed_is_not_blamed_on_an_unresolved_edge() {
    let a = builder::vertex(Point3::new(5., 0., 0.));
    let b = builder::vertex(Point3::new(6., 0., 0.));
    let boundary = vec![builder::line(&a, &b), builder::line(&b, &a)].into();
    let plane = Plane::new(
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(0., 1., 0.),
    );
    let mut shell = cube().boundaries()[0].clone();
    shell.push(Face::new(vec![boundary], plane.into()));
    let failed = (Code::TessellationFailed, "tessellate");
    assert_eq!(missing_by_every_route(&shell, 0.01, failed), [(0, 6)]);

    let faces = break_edge(&shell, &shell.edge_iter().next().unwrap());
    let report = triangulation_with_diagnostics(&shell, 0.01).unwrap();
    assert_eq!(
        report.value.missing_faces(),
        [&faces[..], &[(0, 6)]].concat()
    );
    for error in report.diagnostics {
        let face = error.context.face_index.unwrap();
        let expected = if face == 6 { failed } else { UNSAMPLED };
        assert_eq!((error.code, error.stage), expected);
    }
}

/// The segment of a disk of radius 12 between an arc, whose chord is closer than 0.05, and its
/// chord. At a `pause` of 1 the arc has no point near its middle.
fn segment(pause: f64) -> Shell {
    let angle = std::f64::consts::TAU / 64.;
    let at = |t: f64| Point3::new(12. * t.cos(), 12. * t.sin(), 0.);
    let (a, b) = (builder::vertex(at(0.)), builder::vertex(at(angle)));
    let plane = Plane::new(
        Point3::origin(),
        Point3::new(1., 0., 0.),
        Point3::new(0., 1., 0.),
    );
    let ruling = Line(at(0.) - Vector3::unit_z(), at(0.) + Vector3::unit_z());
    let wall =
        RevolutedCurve::by_revolution(Curve::Line(ruling), Point3::origin(), Vector3::unit_z());
    let leader = leader([0., angle / 2., angle].map(at), (0.499, 0.501), pause);
    let wall = Surface::from(Processor::new(wall));
    let arc = Curve::from(IntersectionCurve::new(plane.into(), wall, leader));
    let boundary = vec![Edge::new(&a, &b, arc), builder::line(&b, &a)].into();
    vec![Face::new(vec![boundary], plane.into())].into()
}

/// At this tolerance the arc is one chord, on top of the other edge, until the mesher halves it.
#[test]
fn a_missing_point_that_only_a_repair_needs_is_reported() {
    let healthy = segment(0.5);
    assert!(missing_by_every_route(&healthy, 0.05, UNSAMPLED).is_empty());
    let broken = segment(1.);
    let arc = broken[0].edge_iter().next().unwrap().curve();
    assert!(arc.try_parameter_division((0., 1.), 0.05).is_some());
    assert!(arc.try_subs(0.5).is_none());
    assert_eq!(missing_by_every_route(&broken, 0.05, UNSAMPLED), [(0, 0)]);
}

fn area(mesh: &PolygonMesh) -> f64 {
    let triangles = mesh.faces().triangle_iter();
    let corners = triangles.map(|triangle| triangle.map(|v| mesh.positions()[v.pos]));
    corners.fold(0., |sum, [a, b, c]| {
        sum + (b - a).cross(c - a).magnitude() / 2.
    })
}

#[test]
fn faces_swept_from_an_unresolved_edge_are_whole_or_missing() {
    let extrude = |edge: &Edge| vec![builder::tsweep(edge, Vector3::new(0., -2., 1.))].into();
    let center = Point3::new(0., 3., 0.);
    let revolve = |edge: &Edge| builder::rsweep(edge, center, Vector3::unit_x(), Rad(1.), 1);
    let narrow = (0.503, 0.512);
    for gap in [(0.1, 0.2), (0.2, 0.3), (0.4, 0.6), narrow, (0.7, 0.8)] {
        for pause in [0.5, 1.] {
            let edge = bent(0., gap, pause);
            let shells: [(Shell, f64); 2] = [(extrude(&edge), f64::sqrt(5.)), (revolve(&edge), 3.)];
            for (shell, expected) in shells {
                for tol in [0.05, 0.005] {
                    // At 0.05 the division of the straight edge does not notice the first gap.
                    let needed = pause == 1. && gap != narrow && (gap.0, tol) != (0.1, 0.05);
                    let missing = missing_by_every_route(&shell, tol, UNSAMPLED);
                    assert_eq!(missing, [(0, 0)][usize::from(!needed)..]);
                    if !needed {
                        let area = area(&shell.triangulation(tol).to_polygon());
                        assert!((area - expected).abs() < 0.5 * tol, "{gap:?} {tol} {area}");
                    }
                }
            }
        }
    }

    // The divisions of the edges miss this gap, but the one of the face does not.
    let failed = (Code::TessellationFailed, "tessellate");
    for (pause, faces) in [(0.5, &[][..]), (1., &[(0, 0)])] {
        let shell = revolve(&bent(0.5, narrow, pause));
        assert_eq!(missing_by_every_route(&shell, 0.005, failed), faces);
    }
}

/// A curve without some of the points that a division finer than `.1` needs.
#[derive(Clone, Debug)]
struct Coarse(Curve, f64);

impl ParametricCurve for Coarse {
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, t: f64) -> Point3 { self.0.subs(t) }
    fn der(&self, t: f64) -> Vector3 { self.0.der(t) }
    fn der2(&self, t: f64) -> Vector3 { self.0.der2(t) }
    fn der_n(&self, n: usize, t: f64) -> Vector3 { self.0.der_n(n, t) }
    fn parameter_range(&self) -> ParameterRange { self.0.parameter_range() }
}
impl BoundedCurve for Coarse {}
impl ParameterDivision1D for Coarse {
    type Point = Point3;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        self.try_parameter_division(range, tol).unwrap()
    }
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Point3>)> {
        (tol >= self.1).then(|| self.0.parameter_division(range, tol))
    }
}

/// Some triangles of this body fold at the requested tolerance, so it is meshed again finer.
#[test]
fn a_missing_point_that_only_a_finer_mesh_needs_is_reported() {
    let circles = [(2., 0.), (2., 10.), (4., 20.)].map(|(x, z)| {
        let center = Point3::new(x, 0., z);
        let start = builder::vertex(center + Vector3::new(0.2, 0., 0.));
        builder::rsweep(&start, center, Vector3::unit_z(), Rad(7.), 4)
    });
    let solid: Solid = builder::try_loft(&builder::align_sections(&circles)).unwrap();
    let mesh = |workers, finest| {
        let coarse = solid.mapped(|p| *p, |c| Coarse(c.clone(), finest), Clone::clone);
        let faces = with_workers(workers, || {
            let report = robust_triangulation_with_diagnostics(&coarse, 0.05).unwrap();
            missing(report, UNSAMPLED)
        });
        let report = robust_triangulation_with_diagnostics(&coarse.compress(), 0.05).unwrap();
        assert_eq!(missing(report, UNSAMPLED), faces);
        faces.len()
    };
    for workers in [1, 4] {
        assert_eq!(mesh(workers, 0.), 0);
        assert_eq!(mesh(workers, 0.05), solid.face_iter().count());
    }
}

#[test]
fn a_face_that_names_no_edge_is_reported_beside_a_repaired_one() {
    let mut shell = segment(0.5).compress();
    let mut face = shell.faces[0].clone();
    face.boundaries[0][0].index = 99;
    shell.faces.push(face);
    let report = triangulation_with_diagnostics(&shell, 0.05).unwrap();
    let failed = (Code::TessellationFailed, "tessellate");
    assert_eq!(missing(report, failed), [(0, 1)]);
}
