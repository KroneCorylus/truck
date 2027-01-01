//! Booleans, splits and trims of bodies, and sweeps of faces, with an edge that is an
//! intersection curve without a point at some parameter.

mod common;

use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::f64::consts::PI;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::{errors::Error, *};
use truck_shapeops::*;

type Result<T> = std::result::Result<T, Diagnostic>;

const TOL: f64 = 0.01;
/// Every division of an edge needs a point in the first of these gaps. A straight edge can be
/// divided without noticing the others.
const MIDDLE: (f64, f64) = (0.35, 0.65);
const NEAR_ENDS: [(f64, f64); 2] = [(0.09, 0.21), (0.79, 0.91)];

fn prism(points: &[(f64, f64)], z: f64, height: f64) -> Solid {
    let vertex = |&(x, y): &(f64, f64)| builder::vertex(Point3::new(x, y, z));
    let v: Vec<_> = points.iter().map(vertex).collect();
    let next = v.iter().cycle().skip(1);
    let wire: Wire = v
        .iter()
        .zip(next)
        .map(|(a, b)| builder::line(a, b))
        .collect();
    let base = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&base, Vector3::new(0., 0., height))
}

fn cuboid(a: [f64; 3], b: [f64; 3]) -> Solid {
    let corners = [(a[0], a[1]), (b[0], a[1]), (b[0], b[1]), (a[0], b[1])];
    prism(&corners, a[2], b[2] - a[2])
}

/// A cylinder of radius 1 around the middle of the block.
fn post(z: f64, height: f64) -> Solid {
    let start = builder::vertex(Point3::new(3., 2.5, z));
    let center = Point3::new(2., 2.5, z);
    let circle = builder::rsweep(&start, center, Vector3::unit_z(), Rad(7.), 2);
    let disk = builder::try_attach_plane(&[circle]).unwrap();
    builder::tsweep(&disk, Vector3::new(0., 0., height))
}

fn block() -> Solid { cuboid([0., 0., 0.], [4., 5., 6.]) }

/// Two operands, which cut edges of the block at 0.15 and 0.85 of their length, with the volume and the genus of every shell of their intersection, of their
/// union, and of the first without the second.
struct Case {
    operands: fn() -> [Solid; 2],
    results: [(f64, &'static [usize]); 3],
}

const CASES: [Case; 6] = [
    // The first cuts a corner off the block.
    Case {
        operands: || [block(), cuboid([3.4, 4.25, 5.1], [7., 8., 9.])],
        results: [(0.405, &[0]), (172.245, &[0]), (119.595, &[0])],
    },
    Case {
        operands: || [block(), post(5., 3.)],
        results: [(PI, &[0]), (120. + 2. * PI, &[0]), (120. - PI, &[0])],
    },
    Case {
        operands: || [block(), cuboid([10., 0., 0.], [11., 1., 1.])],
        results: [(0., &[]), (121., &[0, 0]), (120., &[0])],
    },
    Case {
        operands: || [block(), cuboid([1., 1., 1.], [2., 2., 2.])],
        results: [(1., &[0]), (120., &[0]), (119., &[0, 0])],
    },
    // The two share a part of the plane y = 0 and of the plane z = 6.
    Case {
        operands: || [block(), cuboid([0.6, 0., 5.], [3.4, 1., 6.])],
        results: [(2.8, &[0]), (120., &[0]), (117.2, &[0])],
    },
    // Their floors share a part of the plane z = 0, where their outlines cross.
    Case {
        operands: || [block(), cuboid([0.6, -1., 0.], [3.4, 1., 1.])],
        results: [(2.8, &[0]), (122.8, &[0]), (117.2, &[0])],
    },
];

type Boolean = fn(&Solid, &Solid, f64) -> Result<Solid>;
/// The name, the index of the result in a case, and the operation.
const BOOLEANS: [(&str, usize, Boolean); 6] = [
    ("and", 0, |a, b, tol| try_and(a, b, tol)),
    ("or", 1, |a, b, tol| try_or(a, b, tol)),
    ("subtract", 2, |a, b, tol| try_subtract(a, b, tol)),
    ("and", 0, |a, b, tol| {
        with_history(a, b, |sources| try_and_with_history(a, b, tol, sources))
    }),
    ("or", 1, |a, b, tol| {
        with_history(a, b, |sources| try_or_with_history(a, b, tol, sources))
    }),
    ("subtract_with_effect", 2, |a, b, tol| {
        let mut sources = HashMap::default();
        let result = try_subtract_with_effect(a, b, tol)?;
        sources.extend(result.face_sources);
        check_history(a, b, &result.solid, &sources);
        Ok(result.solid)
    }),
];

type Sources = HashMap<FaceID, FaceID>;

/// Every face of the result comes from a face of an operand.
fn check_history(a: &Solid, b: &Solid, result: &Solid, sources: &Sources) {
    let ids = |solid: &Solid| {
        solid
            .face_iter()
            .map(|face| face.id())
            .collect::<HashSet<_>>()
    };
    let operands: HashSet<_> = ids(a).union(&ids(b)).copied().collect();
    assert_eq!(ids(result), sources.keys().copied().collect());
    assert!(sources.values().all(|id| operands.contains(id)));
}

fn with_history(
    a: &Solid,
    b: &Solid,
    run: impl FnOnce(&mut Sources) -> Result<Solid>,
) -> Result<Solid> {
    let stale = a.face_iter().next().unwrap().id();
    let mut sources = HashMap::from_iter([(stale, stale)]);
    let result = run(&mut sources);
    match &result {
        Ok(result) => check_history(a, b, result, &sources),
        Err(_) => assert!(sources.is_empty()),
    }
    result
}

fn edges(solid: &Solid) -> Vec<Edge> {
    let mut seen = HashSet::default();
    let edges = solid.edge_iter().filter(|edge| seen.insert(edge.id()));
    edges.collect()
}

/// Gives the edge an intersection curve of the two faces that share it, which follows `leader`.
fn follow(shells: &[Shell], edge: &Edge, leader: BSplineCurve<Point3>) {
    let faces = shells.iter().flatten();
    let beside = |face: &&Face| face.edge_iter().any(|e| e.id() == edge.id());
    let supports: Vec<_> = faces.filter(beside).map(|face| face.surface()).collect();
    edge.set_curve(Curve::IntersectionCurve(IntersectionCurve::new(
        Box::new(supports[0].clone()),
        Box::new(supports[1].clone()),
        Box::new(leader.into()),
    )));
}

/// The points at some fractions of the parameter range.
fn points<const N: usize>(edge: &Edge, at: [f64; N]) -> [Point3; N] {
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    at.map(|t| curve.subs(a + (b - a) * t))
}

/// Gives the edge an intersection curve with a point at every parameter.
fn keep_edge(shells: &[Shell], edge: &Edge) {
    let [front, middle, back] = points(edge, [0., 0.5, 1.]);
    let [before, after] = [front, back].map(|p| p.midpoint(middle));
    let poles = vec![front, before, middle, after, back];
    follow(
        shells,
        edge,
        BSplineCurve::new(KnotVec::uniform_knot(2, 3), poles),
    );
    assert!(is_sampled(edge));
}

fn is_sampled(edge: &Edge) -> bool {
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    (0..=200).all(|i| curve.try_subs(a + (b - a) * i as f64 / 200.).is_some())
}

/// Gives the edge a curve without a point in the gap, where its leader stands still. Returns the
/// first face beside it, or `None` where tangent faces still settle a point.
fn break_edge(shells: &[Shell], edge: &Edge, gap: (f64, f64)) -> Option<(usize, usize)> {
    let (before, after) = (gap.0 - 0.05, gap.1 + 0.05);
    let stops = [0., before, (gap.0 + gap.1) / 2., after, 1.];
    let [front, near, middle, far, back] = points(edge, stops);
    let knots = KnotVec::from(vec![0., 0., before, gap.0, gap.1, after, 1., 1.]);
    let poles = vec![front, near, middle, middle, far, back];
    follow(shells, edge, BSplineCurve::new(knots, poles));
    let beside = |face: &Face| face.edge_iter().any(|e| e.id() == edge.id());
    let mut faces = shells.iter().enumerate().flat_map(|(i, shell)| {
        let faces = shell.iter().enumerate();
        faces.filter(|(_, f)| beside(f)).map(move |(j, _)| (i, j))
    });
    (!is_sampled(edge)).then(|| faces.next().unwrap())
}

fn json(solid: &Solid) -> String { serde_json::to_string(&solid.compress()).unwrap() }

/// Runs the operation and checks that it leaves the operands alone.
fn run(operation: Boolean, [a, b]: &[Solid; 2], tol: f64) -> Result<Solid> {
    let before = [a, b].map(json);
    let result = operation(a, b, tol);
    assert_eq!([a, b].map(json), before);
    result
}

/// The diagnostic of a face whose boundary has no samples.
fn assert_unsampled(
    error: &Diagnostic,
    operation: &str,
    operand: Option<usize>,
    face: (usize, usize),
) {
    assert_eq!(error.code, Code::ProjectionFailed, "{error}");
    assert_eq!(
        (error.operation, error.stage),
        (operation, "sample_boundary")
    );
    assert_eq!(error.context.operand, operand);
    let found = (error.context.shell_index, error.context.face_index);
    assert_eq!(found, (Some(face.0), Some(face.1)));
}

fn assert_result(solid: &Solid, (volume, genera): (f64, &[usize]), scale: f64) {
    if genera.is_empty() {
        assert!(solid.boundaries().is_empty());
    } else {
        common::assert_solid(solid, volume * scale.powi(3), genera, TOL * scale);
    }
}

/// Moves, turns and scales, or does nothing at a scale of 1.
fn placement(scale: f64) -> Matrix4 {
    if scale == 1. {
        return Matrix4::from_scale(1.);
    }
    Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        * Matrix4::from_scale(scale)
}

#[test]
fn booleans_name_the_face_beside_an_unresolved_edge_of_either_operand() {
    for scale in [1., 0.2, 40.] {
        for case in &CASES {
            let place = || (case.operands)().map(|s| builder::transformed(&s, placement(scale)));
            for side in 0..2 {
                let mut broken = 0;
                for i in 0..edges(&place()[side]).len() {
                    let operands = place();
                    let body = &operands[side];
                    let Some(face) = break_edge(body.boundaries(), &edges(body)[i], MIDDLE) else {
                        continue;
                    };
                    broken += 1;
                    for (name, _, operation) in BOOLEANS {
                        let error = run(operation, &operands, TOL * scale).unwrap_err();
                        assert_unsampled(&error, name, Some(side), face);
                    }
                    let [a, b] = &operands;
                    assert!(and(a, b, TOL * scale).is_none() && or(a, b, TOL * scale).is_none());
                    assert!(subtract(a, b, TOL * scale).is_none());
                }
                // The two sides of the post are tangent where they meet.
                assert!(broken == edges(&place()[side]).len() || broken == 4);
            }
        }
    }
}

#[test]
fn booleans_keep_building_beside_healthy_intersection_curves() {
    for scale in [1., 40.] {
        for case in &CASES {
            let place = || (case.operands)().map(|s| builder::transformed(&s, placement(scale)));
            for side in 0..2 {
                for i in 0..edges(&place()[side]).len() {
                    let operands = place();
                    let body = &operands[side];
                    let edge = &edges(body)[i];
                    let curve = edge.curve();
                    if break_edge(body.boundaries(), edge, MIDDLE).is_none() {
                        continue;
                    }
                    edge.set_curve(curve);
                    keep_edge(body.boundaries(), edge);
                    for (name, k, operation) in BOOLEANS {
                        let result = run(operation, &operands, TOL * scale);
                        let result = result.unwrap_or_else(|e| panic!("{name} {side} {i}: {e}"));
                        assert_result(&result, case.results[k], scale);
                    }
                }
            }
        }
    }
}

/// These gaps may go unnoticed, but not where the operation or the mesh of its result needs a
/// point in them.
#[test]
fn gaps_away_from_the_middle_are_diagnosed_or_leave_an_exact_result() {
    // In the mesh of an operand, at a cut through an edge, in the outline of a divided face, and
    // where an edge of a coplanar face crosses the gap.
    let refusals = [
        ("sample_boundary", Code::ProjectionFailed),
        ("intersect_faces", Code::IntersectionFailed),
        ("divide_faces", Code::ProjectionFailed),
        ("divide_faces", Code::InvalidOutputTopology),
    ];
    let (mut built, mut refused) = (0, [0; 4]);
    for (case, gap) in CASES
        .iter()
        .flat_map(|case| NEAR_ENDS.map(|gap| (case, gap)))
    {
        for side in 0..2 {
            for i in 0..edges(&(case.operands)()[side]).len() {
                let operands = (case.operands)();
                let body = &operands[side];
                if break_edge(body.boundaries(), &edges(body)[i], gap).is_none() {
                    continue;
                }
                for (_, k, operation) in BOOLEANS {
                    match run(operation, &operands, TOL) {
                        Ok(result) => {
                            built += 1;
                            assert_result(&result, case.results[k], 1.);
                        }
                        Err(error) => {
                            let found = (error.stage, error.code);
                            let k = refusals.iter().position(|refusal| *refusal == found);
                            refused[k.unwrap_or_else(|| panic!("{error}"))] += 1;
                            assert!(error.context.operand.is_some());
                            assert!(error.context.face_index.is_some());
                        }
                    }
                }
            }
        }
    }
    assert!(
        built > 100 && refused.iter().all(|count| *count > 0),
        "{built}, {refused:?}"
    );
}

/// Gives a straight edge a curve without points right behind the parameter `at`, where its leader
/// turns aside and comes back.
fn turn_aside(shells: &[Shell], edge: &Edge, at: f64) {
    let [front, stop, further, back] = points(edge, [0., at, at + 0.03, 1.]);
    let beside = |face: &&Face| face.edge_iter().any(|e| e.id() == edge.id());
    let normals = shells
        .iter()
        .flatten()
        .filter(beside)
        .map(|face| face.surface().normal(0., 0.));
    let aside = stop + normals.sum::<Vector3>() * 0.1;
    let knots = [0., 0., at, at + 0.01, at + 0.02, at + 0.03, 1., 1.];
    let poles = vec![front, stop, aside, stop, further, back];
    follow(
        shells,
        edge,
        BSplineCurve::new(KnotVec::from(knots.to_vec()), poles),
    );
    let curve = edge.curve();
    assert!(curve.try_subs(at).is_none() && curve.try_parameter_division((0., 1.), TOL).is_some());
}

/// The mesh of the block does not notice these gaps, but the operand cuts edges right there.
#[test]
fn a_cut_at_a_missing_point_is_diagnosed() {
    let mut refused = 0;
    for (case, at) in [&CASES[0], &CASES[4], &CASES[5]]
        .map(|case| [(case, 0.15), (case, 0.85)])
        .concat()
    {
        for i in 0..12 {
            for (_, k, operation) in BOOLEANS {
                let operands = (case.operands)();
                let body = &operands[0];
                turn_aside(body.boundaries(), &edges(body)[i], at);
                match run(operation, &operands, TOL) {
                    Ok(result) => assert_result(&result, case.results[k], 1.),
                    Err(error) => {
                        refused += 1;
                        assert!(error.context.operand.is_some(), "{error}");
                        assert!(error.context.face_index.is_some(), "{error}");
                    }
                }
            }
        }
    }
    assert!(refused > 0);
}

#[test]
fn an_unresolved_edge_of_a_cavity_names_its_shell() {
    let cavity = || try_subtract(&block(), &cuboid([1., 1., 1.], [2., 2., 2.]), TOL).unwrap();
    let tool = cuboid([3., 4., 5.], [7., 8., 9.]);
    let len = edges(&cavity()).len();
    let mut shells = HashSet::default();
    for i in 0..len {
        let body = cavity();
        let face = break_edge(body.boundaries(), &edges(&body)[i], MIDDLE).unwrap();
        shells.insert(face.0);
        let error = try_or(&body, &tool, TOL).unwrap_err();
        assert_unsampled(&error, "or", Some(0), face);
        let error = try_subtract(&tool, &body, TOL).unwrap_err();
        assert_unsampled(&error, "subtract", Some(1), face);
        let error = try_solid_components(&body, TOL).unwrap_err();
        assert_unsampled(&error, "solid_components", None, face);
        assert!(solid_components(&body, TOL).is_none());
    }
    assert_eq!((len, shells.len()), (24, 2));
    assert_eq!(try_solid_components(&cavity(), TOL).unwrap().len(), 1);
}

#[test]
fn an_empty_operand_does_not_hide_an_unresolved_edge() {
    let empty = Solid::new(Vec::new());
    for (name, k, operation) in BOOLEANS {
        let volume = [0., 120., 120.][k];
        let result = operation(&block(), &empty, TOL);
        if name.starts_with("subtract") || k == 1 {
            common::assert_solid(&result.unwrap(), volume, &[0], TOL);
        }
        let body = block();
        let face = break_edge(body.boundaries(), &edges(&body)[3], MIDDLE).unwrap();
        let error = operation(&body, &empty, TOL).unwrap_err();
        assert_unsampled(&error, name, Some(0), face);
    }
}

/// An exact through hole leaves the faces it does not cut alone, with all their edges.
#[test]
fn an_exact_through_hole_keeps_an_unresolved_edge_only_as_it_was() {
    let mut kept = 0;
    for i in 0..12 {
        let body = block();
        let edge = &edges(&body)[i];
        let face = break_edge(body.boundaries(), edge, MIDDLE).unwrap();
        match try_subtract_with_effect(&body, &post(-1., 8.), TOL) {
            Err(error) => assert_unsampled(&error, "subtract_with_effect", Some(0), face),
            Ok(result) => {
                kept += 1;
                assert!(result.removed_material);
                common::assert_topology(&result.solid, &[1]);
                let unsampled = edges(&result.solid).into_iter().filter(|e| !is_sampled(e));
                let unsampled: Vec<_> = unsampled.map(|e| e.id()).collect();
                assert_eq!(unsampled, [edge.id()]);
                let old: HashSet<_> = body.face_iter().map(|face| face.id()).collect();
                let beside = |f: &&Face| f.edge_iter().any(|e| e.id() == edge.id());
                assert!(result
                    .solid
                    .face_iter()
                    .filter(beside)
                    .all(|f| old.contains(&f.id())));
                // The next Boolean that has to mesh the body reports the edge.
                let far = cuboid([10., 0., 0.], [11., 1., 1.]);
                let error = try_or(&result.solid, &far, TOL).unwrap_err();
                assert_eq!(
                    (error.code, error.stage),
                    (Code::ProjectionFailed, "sample_boundary")
                );
            }
        }
    }
    assert!(kept > 0);
    let hole = try_subtract(&block(), &post(-1., 8.), TOL).unwrap();
    common::assert_solid(&hole, 120. - 6. * PI, &[1], TOL);
}

fn open(solid: &Solid, missing: usize) -> Shell {
    let mut shell = solid.boundaries()[0].clone();
    shell.remove(missing);
    shell
}

fn shared_edges(shell: &Shell) -> Vec<Edge> {
    let mut seen = HashSet::default();
    let edges = shell.edge_iter().filter(|edge| !seen.insert(edge.id()));
    edges.collect()
}

type Split = fn(&Shell, &Shell) -> Result<ShellPartition<Curve, Surface>>;

#[test]
fn splits_and_trims_name_the_face_beside_an_unresolved_edge() {
    let split: Split = |shell, cutter| try_split_shell(shell, cutter, TOL);
    let trim: Split = |shell, cutter| try_trim_shell(shell, &Solid::new(vec![cutter.clone()]), TOL);
    let by_plane: Split = |shell, _| {
        let corners = [(0., 0.), (1., 0.), (0., 1.)].map(|(x, y)| Point3::new(x, y, 2.));
        let [o, p, q] = corners;
        try_split_shell_by_plane(shell, Plane::new(o, p, q), TOL)
    };
    let closed = || block().boundaries()[0].clone();
    let is_level = |face: &Face, z: f64| face.vertex_iter().all(|v| v.point().z == z);
    let level = |solid: &Solid, z: f64| solid.face_iter().position(|f| is_level(f, z)).unwrap();
    let without_floor = || open(&block(), level(&block(), 0.));
    // It surrounds the block above z = 2 and is open at the top.
    let basin = || {
        let solid = cuboid([-1., -1., 2.], [5., 6., 7.]);
        open(&solid, level(&solid, 7.))
    };
    let corner = || cuboid([3., 4., 5.], [7., 8., 9.]).boundaries()[0].clone();
    type Body<'a> = &'a dyn Fn() -> Shell;
    let cases: [(&str, Split, Body<'_>, Body<'_>); 6] = [
        ("split_shell", split, &closed, &basin),
        ("split_shell", split, &without_floor, &basin),
        ("trim_shell", trim, &closed, &corner),
        ("trim_shell", trim, &without_floor, &corner),
        ("split_shell_by_plane", by_plane, &closed, &corner),
        ("split_shell_by_plane", by_plane, &without_floor, &corner),
    ];
    for (name, operation, target, cutter) in cases {
        let intact = operation(&target(), &cutter()).unwrap();
        assert!(!intact.negative.is_empty() && !intact.positive.is_empty());
        for side in 0..2 {
            if name == "split_shell_by_plane" && side == 1 {
                continue;
            }
            let len = shared_edges(&[target(), cutter()][side]).len();
            assert!(len >= 8);
            for i in 0..len {
                let shells = [target(), cutter()];
                let shell = std::slice::from_ref(&shells[side]);
                let face = break_edge(shell, &shared_edges(&shells[side])[i], MIDDLE).unwrap();
                let error = operation(&shells[0], &shells[1]).unwrap_err();
                assert_unsampled(&error, name, Some(side), face);
            }
        }
    }
    for operation in [split, by_plane] {
        let halves = operation(&closed(), &basin()).unwrap();
        let volumes = [halves.negative, halves.positive].map(|half| {
            common::assert_topology(&Solid::new(half.clone()), &[0]);
            half[0].triangulation(TOL).to_polygon().volume()
        });
        assert_near!(volumes[0].min(volumes[1]), 40.);
        assert_near!(volumes[0].max(volumes[1]), 80.);
    }
}

#[test]
fn an_invalid_tolerance_comes_before_an_unresolved_edge() {
    let operands = [block(), post(5., 3.)];
    break_edge(operands[0].boundaries(), &edges(&operands[0])[0], MIDDLE).unwrap();
    for tol in [0., -1., f64::NAN, f64::INFINITY] {
        for (_, _, operation) in BOOLEANS {
            let error = run(operation, &operands, tol).unwrap_err();
            assert_eq!(error.code, Code::InvalidTolerance);
        }
    }
}

#[test]
fn a_sweep_around_a_corner_reports_an_unresolved_edge_of_its_profile() {
    let center = |x| builder::vertex(Point3::new(x, 0., 0.));
    let straight: Wire = vec![builder::line(&center(-4.), &center(0.))].into();
    // Two eighths of circles of radius 4, which are mirror images at their corner.
    let (sin, cos) = (PI / 8.).sin_cos();
    let c = 4. / f64::sqrt(2.);
    let corner = builder::vertex(Point3::new(c - 4., 4. - c, 0.));
    let [rise, fall] =
        [4. * sin - 4., 2. * c - 4. - 4. * sin].map(|x| Point3::new(x, 4. - 4. * cos, 0.));
    let mirrored: Wire = vec![
        builder::circle_arc(&center(-4.), &corner, rise),
        builder::circle_arc(&corner, &center(2. * c - 4.), fall),
    ]
    .into();
    let quarter = Point3::new(4. - c, c, 0.);
    let end = builder::vertex(Point3::new(4., 4., 0.));
    let start = center(0.);
    let unequal: Wire = vec![
        builder::line(&center(-4.), &start),
        builder::circle_arc(&start, &end, quarter),
    ]
    .into();

    let body = || cuboid([-5., -0.3, -0.3], [-4., 0.3, 0.3]);
    let profile = |body: &Solid| {
        let faces = |face: &&Face| {
            face.oriented_surface()
                .normal(0.5, 0.5)
                .near(&Vector3::unit_x())
        };
        body.face_iter().find(faces).unwrap().clone()
    };
    // Each fiber of the sweep at a distance r from the axis of an arc ends at the mirror plane.
    let fiber = |i: usize| {
        let r = 3.7 + 0.6 * (i as f64 + 0.5) / 1000.;
        r * f64::asin(c / r)
    };
    let volume = 2. * 0.6 * 0.6 * (0..1000).map(fiber).sum::<f64>() / 1000.;

    for i in 0..4 {
        let whole = body();
        keep_edge(
            whole.boundaries(),
            &profile(&whole).edge_iter().nth(i).unwrap(),
        );
        let sweep = try_sweep_along_wire(&profile(&whole), &mirrored, TOL).unwrap();
        common::assert_solid(&sweep.solid, volume, &[0], TOL);
        for gap in [MIDDLE, NEAR_ENDS[0], NEAR_ENDS[1]] {
            let broken = body();
            let edge = profile(&broken).edge_iter().nth(i).unwrap();
            break_edge(broken.boundaries(), &edge, gap).unwrap();
            let (profile, before) = (profile(&broken), json(&broken));
            let sweep = |path| try_sweep_along_wire(&profile, path, TOL);
            assert_eq!(sweep(&straight).unwrap().faces.len(), 6);
            for path in [&mirrored, &unequal] {
                let error = sweep(path).err().unwrap();
                assert_eq!(error.operation, "sweep");
                assert_eq!(error.context.selection_index, Some(1));
                assert_eq!(error.code, Code::IntersectionFailed);
                assert_eq!(error.stage, "refine_profile");
            }
            assert_eq!(json(&broken), before);
        }

        // A narrow gap is only noticed where the corner is cut or sewn.
        let narrow = square_profile(i, Some((0.503, 0.512)));
        match try_sweep_along_wire(&narrow, &mirrored, TOL) {
            Ok(sweep) => common::assert_solid(&sweep.solid, volume, &[0], TOL),
            Err(error) => {
                let stages = [
                    (Code::ProjectionFailed, "sample_boundary"),
                    (Code::IntersectionFailed, "sew_corner_seams"),
                ];
                assert!(stages.contains(&(error.code, error.stage)), "{error}");
                assert_eq!(error.operation, "sweep");
                assert_eq!(error.context.selection_index, Some(1));
            }
        }
    }
}

/// A square face of 0.6 by 0.6 with an intersection curve as one of its edges: with this gap, or
/// with a point at every parameter.
fn square_profile(edge: usize, gap: Option<(f64, f64)>) -> Face {
    let body = cuboid([-5., -0.3, -0.3], [-4., 0.3, 0.3]);
    let faces = |face: &&Face| face.oriented_surface().normal(0.5, 0.5).x > 0.5;
    let profile = body.face_iter().find(faces).unwrap().clone();
    let edge = profile.edge_iter().nth(edge).unwrap();
    match gap {
        Some(gap) => assert!(break_edge(body.boundaries(), &edge, gap).is_some()),
        None => keep_edge(body.boundaries(), &edge),
    }
    profile
}

#[test]
fn builder_sweeps_report_a_missing_point_of_the_profile_or_the_path() {
    let vertex = |x, y| builder::vertex(Point3::new(x, y, 0.));
    let (sin, cos) = (PI / 8.).sin_cos();
    let c = 4. / f64::sqrt(2.);
    let transit = Point3::new(4. * sin - 4., 4. - 4. * cos, 0.);
    let arc: Wire = vec![builder::circle_arc(
        &vertex(-4., 0.),
        &vertex(c - 4., 4. - c),
        transit,
    )]
    .into();
    for edge in 0..4 {
        let sweep = |gap| builder::sweep_along_wire(&square_profile(edge, gap), &arc, TOL);
        common::assert_solid(&sweep(None).unwrap(), 0.36 * PI, &[0], TOL);
        for gap in [(0.2, 0.3), MIDDLE, (0.7, 0.8)] {
            assert_eq!(sweep(Some(gap)).err(), Some(Error::UnresolvedCurve));
        }
    }

    // An edge along x from -4 to 0.
    let path = |gap: Option<(f64, f64)>| -> Wire {
        let body = cuboid([-4., 0., 0.], [0., 1., 1.]);
        let along = |edge: &Edge| {
            let [p, q] = [edge.front(), edge.back()].map(|v| v.point());
            p.near(&Point3::new(-4., 0., 0.)) && q.near(&Point3::origin())
        };
        let edge = body
            .face_iter()
            .flat_map(|face| face.edge_iter())
            .find(along);
        let edge = edge.unwrap();
        match gap {
            Some(gap) => assert!(break_edge(body.boundaries(), &edge, gap).is_some()),
            None => keep_edge(body.boundaries(), &edge),
        }
        vec![edge].into()
    };
    let profile = cuboid([-5., -0.3, -0.3], [-4., 0.3, 0.3]);
    let faces = |face: &&Face| face.oriented_surface().normal(0.5, 0.5).x > 0.5;
    let profile = profile.face_iter().find(faces).unwrap();
    let sweep = builder::sweep_along_wire(profile, &path(None), TOL).unwrap();
    common::assert_solid(&sweep, 1.44, &[0], TOL);
    let fixed = |gap| builder::sweep_along_wire_fixed(profile, &path(gap), TOL).err();
    assert_eq!(fixed(None), Some(Error::NoNurbsForm));
    let sweep = builder::sweep_along_wire(profile, &path(Some(MIDDLE)), TOL);
    assert_eq!(sweep.err(), Some(Error::UnresolvedCurve));
    for gap in [(0.2, 0.3), MIDDLE, (0.7, 0.8)] {
        assert_eq!(fixed(Some(gap)), Some(Error::UnresolvedCurve));
    }
}

/// A sweep of the square profile, with its volume, and a prism below the height `z` that contains
/// the first half of the sweep, with its volume.
struct Sweep {
    sweep: fn(&Face) -> Solid,
    volume: f64,
    half: fn(f64) -> Solid,
    half_volume: f64,
}

const SWEEPS: [Sweep; 2] = [
    Sweep {
        sweep: |profile| builder::tsweep(profile, 4. * Vector3::unit_x()),
        volume: 1.44,
        half: |z| cuboid([-4.5, -1., -1.], [-2., 1., z]),
        half_volume: 5.,
    },
    // An eighth of a circle of radius 4.
    Sweep {
        sweep: |profile| {
            let center = Point3::new(-4., 4., 0.);
            builder::rsweep(profile, center, Vector3::unit_z(), Rad(PI / 4.), 1)
        },
        volume: 0.36 * PI,
        half: |z| {
            let (sin, cos) = (PI / 8.).sin_cos();
            let [x0, x1, y] = [-4. - 8. * sin, -4. + 8. * sin, 4. - 8. * cos];
            prism(&[(-4., 4.), (x0, y), (x1, y)], -1., z + 1.)
        },
        half_volume: 16. * std::f64::consts::SQRT_2,
    },
];

/// A body with its volume and the volume it shares with a sweep, and the genus of every shell of
/// their intersection and of their union.
type Tool = (Solid, [f64; 2], [&'static [usize]; 2]);

/// Runs every Boolean of the sweep, as either operand, with a body beside it and with one that cuts
/// across it. Checks every result, and counts them and the refusals.
fn sweep_booleans(sweep: &Sweep, profile: &Face, cut: f64) -> [usize; 2] {
    // In an edge or a face of the mesh of the operand, in the mesh or the outline of a divided face,
    // and in a cut across the gap, which belongs to both operands.
    let refusals = [
        ("sample_boundary", Code::ProjectionFailed, 1),
        ("tessellate", Code::TessellationFailed, 1),
        ("divide_faces", Code::ProjectionFailed, 1),
        ("fit_curves", Code::ProjectionFailed, 0),
    ];
    let mut counts = [0; 2];
    let half_volume = sweep.half_volume * (cut + 1.);
    let common = sweep.volume / 2. * (cut + 0.3) / 0.6;
    let tools: [Tool; 2] = [
        (
            cuboid([10., 0., 0.], [11., 1., 1.]),
            [1., 0.],
            [&[], &[0, 0]],
        ),
        ((sweep.half)(cut), [half_volume, common], [&[0], &[0]]),
    ];
    for (tool, [tool_volume, common], [and, or]) in tools {
        for side in 0..2 {
            let mut operands = [(sweep.sweep)(profile), tool.clone()];
            operands.rotate_left(side);
            let first = [sweep.volume, tool_volume][side];
            let all = sweep.volume + tool_volume - common;
            let results = [(common, and), (all, or), (first - common, &[0][..])];
            for (name, k, operation) in BOOLEANS {
                match run(operation, &operands, TOL) {
                    Ok(result) => {
                        counts[0] += 1;
                        assert_result(&result, results[k], 1.);
                    }
                    Err(error) => {
                        counts[1] += 1;
                        let places = usize::from(error.context.operand == Some(side));
                        assert_eq!(places, usize::from(error.context.face_index.is_some()));
                        assert!(
                            refusals.contains(&(error.stage, error.code, places)),
                            "{error}"
                        );
                        assert_eq!(error.operation, name);
                    }
                }
            }
        }
    }
    counts
}

/// The faces swept from an edge cannot be evaluated where the edge has no point.
#[test]
fn faces_swept_from_an_unresolved_edge_are_diagnosed_or_leave_an_exact_result() {
    let gaps = [(0.2, 0.3), (0.503, 0.512), (0.7, 0.8)];
    for sweep in &SWEEPS {
        let (mut built, mut refused) = (0, 0);
        for edge in 0..4 {
            // The second cuts the sweep right at the narrow gap.
            for cut in [0.1, 0.0045] {
                let run = |gap| sweep_booleans(sweep, &square_profile(edge, gap), cut);
                assert_eq!(run(None), [24, 0]);
                assert_eq!(run(Some(MIDDLE)), [0, 24]);
                for gap in [gaps, [NEAR_ENDS[0], NEAR_ENDS[1], (0.1, 0.4)]].concat() {
                    let counts = run(Some(gap));
                    built += counts[0];
                    refused += counts[1];
                }
            }
        }
        assert!(built > 600 && refused > 100, "{built}, {refused}");
    }
}
