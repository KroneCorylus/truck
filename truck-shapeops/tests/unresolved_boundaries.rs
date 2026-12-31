//! Blends of solids with an edge that is an intersection curve without a point at some parameter.

use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{
    try_chamfer_solid_along_wire, try_chamfer_solid_edges, try_fillet_solid_along_wire,
    try_fillet_solid_edges, BlendResult,
};
use truck_shapeops::SplitClosedEdgesAndFaces;
use truck_stepio::r#in::Table;

const TOL: f64 = 0.001;
const ROOF: f64 = 5.;

/// A post of radius 1 at (2.5, 2.5) on a cube of side 5 whose top edge at `x = 5` has a round of
/// radius 1, tangent to the roof at `x = 4`. The fillet of the post runs off the roof onto it.
fn input() -> Solid {
    let table = Table::from_step(include_str!("fixtures/rounded-roof-post/input.step")).unwrap();
    let source = table.manifold_solid_brep.values().next().unwrap();
    let (mut compressed, skipped) = table.to_compressed_solid(source).unwrap();
    assert!(skipped.is_empty());
    compressed.split_closed_edges_and_faces(TOL / 100.);
    let solid = compressed.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Solid::extract(solid.unwrap()).unwrap()
}

/// Where the post meets the roof.
fn root(solid: &Solid) -> Wire {
    let on_root =
        |p: Point3| (p.z - ROOF).abs() < 1e-6 && ((p.x - 2.5).hypot(p.y - 2.5) - 1.).abs() < 1e-6;
    solid
        .face_iter()
        .flat_map(|face| face.boundaries())
        .find(|wire| wire.vertex_iter().all(|v| on_root(v.point())))
        .unwrap()
}

/// The middle of the arc that ends the round at `y`.
fn end_of_round(y: f64) -> Point3 {
    let middle = 4. + std::f64::consts::FRAC_1_SQRT_2;
    Point3::new(middle, y, middle)
}

fn edge_at(solid: &Solid, middle: Point3) -> Edge {
    let has_middle = |edge: &Edge| {
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        curve.subs((a + b) / 2.).near(&middle)
    };
    solid.edge_iter().find(has_middle).expect("no such edge")
}

fn is_sampled(edge: &Edge) -> bool {
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    (0..=32).all(|i| curve.try_subs(a + (b - a) * i as f64 / 32.).is_some())
}

/// Gives the edge a curve that has its ends but no point halfway, where its leader stands still.
/// Returns the indices of the faces that share it, or `None` if the surfaces still settle a point
/// there, as tangent ones do.
fn break_edge(solid: &Solid, edge: &Edge) -> Option<Vec<usize>> {
    let shell = &solid.boundaries()[0];
    let has_edge = |face: &Face| face.edge_iter().any(|e| e.id() == edge.id());
    let faces: Vec<_> = (0..shell.len()).filter(|&i| has_edge(&shell[i])).collect();
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    let [front, middle, back] = [a, (a + b) / 2., b].map(|t| curve.subs(t));
    let poles = vec![front, middle, middle, middle, back];
    let leader = BSplineCurve::new(KnotVec::uniform_knot(2, 3), poles);
    let [first, second] = [0, 1].map(|i| shell[faces[i]].surface());
    let broken: Curve = IntersectionCurve::new(first, second, leader).into();
    let (a, b) = broken.range_tuple();
    assert!(broken.try_subs(a).is_some() && broken.try_subs(b).is_some());
    edge.set_curve(broken);
    (!is_sampled(edge)).then_some(faces)
}

fn fillet(solid: &Solid, wire: &Wire, radius: f64) -> std::result::Result<BlendResult, Diagnostic> {
    let before = serde_json::to_string(&solid.compress()).unwrap();
    let result = try_fillet_solid_along_wire(solid, wire, radius, TOL);
    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    result
}

#[test]
fn a_contact_that_reaches_a_face_without_a_sampled_boundary_is_diagnosed() {
    for y in [0., 5.] {
        let solid = input();
        let faces = break_edge(&solid, &edge_at(&solid, end_of_round(y))).unwrap();
        let error = fillet(&solid, &root(&solid), 1.).expect_err("the round cannot be trimmed");
        assert_eq!(error.code, Code::ProjectionFailed, "{error}");
        assert_eq!(error.stage, "sample_boundary");
        assert_eq!(error.operation, "fillet_solid_along_wire");
        assert_eq!(error.context.shell_index, Some(0));
        let round = |i: usize| !matches!(solid.boundaries()[0][i].surface(), Surface::Plane(_));
        let round = faces.into_iter().find(|&i| round(i));
        assert_eq!(error.context.face_index, round);
    }
}

#[test]
fn a_contact_that_cannot_continue_keeps_its_refusal() {
    let intact = input();
    let broken = input();
    break_edge(&broken, &edge_at(&broken, Point3::new(2.5, 0., 0.))).unwrap();
    for solid in [intact, broken] {
        // This contact leaves the roof on every side.
        let error = fillet(&solid, &root(&solid), 2.).expect_err("the roof is too small");
        assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
        assert_eq!(error.stage, "validate_trims");
    }
}

/// A round that stays on the roof only has to keep clear of the face behind that edge.
#[test]
fn a_round_beside_a_face_without_a_sampled_boundary_is_kept() {
    for y in [0., 5.] {
        let broken = input();
        break_edge(&broken, &edge_at(&broken, end_of_round(y))).unwrap();
        for radius in [0.2, 0.4] {
            let [kept, expected] =
                [&broken, &input()].map(|solid| fillet(solid, &root(solid), radius).unwrap());
            assert_eq!(kept.generated_faces.len(), 2);
            assert_eq!(
                kept.solid.face_iter().count(),
                expected.solid.face_iter().count()
            );
            // Everything but the edge without samples is the same.
            let points = |result: &BlendResult| -> Vec<_> {
                result.solid.vertex_iter().map(|v| v.point()).collect()
            };
            let (kept, expected) = (points(&kept), points(&expected));
            assert_eq!(kept.len(), expected.len());
            assert!(kept.iter().zip(&expected).all(|(p, q)| p.near(q)));
        }
    }
}

/// A post of radius 1 and height 3. Its wall is two faces on one closed spline surface; the seam
/// runs down the middle of the first. Their boundaries start `start` edges after the bottom one.
fn spline_post(start: usize) -> Solid {
    let corners = [
        (1., 0.),
        (1., 1.),
        (0., 1.),
        (-1., 1.),
        (-1., 0.),
        (-1., -1.),
        (0., -1.),
        (1., -1.),
        (1., 0.),
    ];
    let poles = corners.iter().enumerate().map(|(i, &(x, y))| {
        let weight = [1., std::f64::consts::FRAC_1_SQRT_2][i % 2];
        Vector4::new(x * weight, y * weight, 0., weight)
    });
    let knots = KnotVec::from(vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.]);
    let circle = NurbsCurve::new(BSplineCurve::new(knots, poles.collect()));
    let height = Vector3::new(0., 0., 3.);
    let wall = Surface::Extruded(ExtrudedCurve::by_extrusion(circle.into(), height));
    let bottom = [-1., 1.].map(|y| builder::vertex(Point3::new(0., y, 0.)));
    let top = [-1., 1.].map(|y| builder::vertex(Point3::new(0., y, 3.)));
    let arcs = |v: &[Vertex; 2], z: f64| {
        [
            builder::circle_arc(&v[0], &v[1], Point3::new(1., 0., z)),
            builder::circle_arc(&v[1], &v[0], Point3::new(-1., 0., z)),
        ]
    };
    let (low, high) = (arcs(&bottom, 0.), arcs(&top, 3.));
    let sides = [0, 1].map(|i| builder::line(&bottom[i], &top[i]));
    let face = |i: usize| {
        let mut edges = [
            low[i].clone(),
            sides[1 - i].clone(),
            high[i].inverse(),
            sides[i].inverse(),
        ];
        edges.rotate_left(start);
        Face::new(vec![edges.into_iter().collect()], wall.clone())
    };
    let cap = |edges: Vec<Edge>| builder::try_attach_plane(&[edges.into()]).unwrap();
    let floor = cap(vec![low[1].inverse(), low[0].inverse()]);
    let roof = cap(high.to_vec());
    Solid::new(vec![vec![face(0), face(1), roof, floor].into()])
}

#[test]
fn a_seam_that_needs_an_unsampled_boundary_is_diagnosed() {
    let rim = |solid: &Solid| solid.boundaries()[0][2].boundaries()[0].clone();
    for start in 0..4 {
        let solid = spline_post(start);
        assert!(solid.is_geometric_consistent());
        let rounded = fillet(&solid, &rim(&solid), 0.3).unwrap();
        assert_eq!(rounded.generated_faces.len(), 2);

        break_edge(&solid, &edge_at(&solid, Point3::new(1., 0., 0.))).unwrap();
        let error = fillet(&solid, &rim(&solid), 0.3).expect_err("the wall has no such edge");
        // Another edge settles the side of the seam if it comes before the broken one.
        if start == 0 {
            assert_eq!(error.code, Code::ProjectionFailed, "{error}");
            assert_eq!(error.stage, "sample_boundary");
            assert_eq!(error.operation, "fillet_solid_along_wire");
            assert_eq!(error.context.shell_index, Some(0));
            assert_eq!(error.context.face_index, Some(0));
        }
    }
}

fn prism(points: &[(f64, f64)], height: f64) -> Solid {
    let vertex = |&(x, y): &(f64, f64)| builder::vertex(Point3::new(x, y, 0.));
    let vertices: Vec<_> = points.iter().map(vertex).collect();
    let next = vertices.iter().cycle().skip(1);
    let wire: Wire = vertices
        .iter()
        .zip(next)
        .map(|(a, b)| builder::line(a, b))
        .collect();
    let base = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&base, Vector3::new(0., 0., height))
}

fn block() -> Solid {
    prism(&[(0., 0.), (4., 0.), (4., 5.), (0., 5.)], 6.)
}

fn rounded_block() -> Solid {
    let block = block();
    let edge = edge_at(&block, Point3::new(4., 5., 3.));
    try_fillet_solid_edges(&block, &[edge.id()], 1., TOL)
        .unwrap()
        .solid
}

fn corner_block() -> Solid {
    prism(
        &[(0., 0.), (8., 0.), (8., 3.), (3., 3.), (3., 7.), (0., 7.)],
        5.,
    )
}

fn edges(solid: &Solid) -> Vec<Edge> {
    let mut seen = std::collections::HashSet::new();
    solid
        .edge_iter()
        .filter(|edge| seen.insert(edge.id()))
        .collect()
}

type EdgeBlend = fn(&Solid, &[EdgeID], f64, f64) -> std::result::Result<BlendResult, Diagnostic>;

/// A post or a pocket of radius 1.2 on top of the block. Its rims are intersection curves.
fn round_block(z: f64, height: f64) -> Solid {
    let start = builder::vertex(Point3::new(3.2, 2.5, z));
    let circle = builder::rsweep(
        &start,
        Point3::new(2., 2.5, z),
        Vector3::unit_z(),
        Rad(7.),
        2,
    );
    let disk = builder::try_attach_plane(&[circle]).unwrap();
    let mut tool: Solid = builder::tsweep(&disk, Vector3::new(0., 0., height));
    if z > 4. {
        return truck_shapeops::try_or(&block(), &tool, TOL).unwrap();
    }
    tool.not();
    truck_shapeops::try_and(&block(), &tool, TOL).unwrap()
}

fn post_block() -> Solid {
    round_block(5., 3.)
}

fn pocket_block() -> Solid {
    round_block(4., 4.)
}

/// Breaks every edge in turn and blends every run of up to `longest` consecutive edges. `remote`
/// tells that blends of one edge on faces away from the broken one have to build as without it.
fn blend_beside_each_unsampled_edge(
    body: fn() -> Solid,
    blend: EdgeBlend,
    size: f64,
    longest: usize,
    remote: bool,
) {
    let len = edges(&body()).len();
    let pick = |solid: &Solid, selection: &[usize]| -> Vec<Edge> {
        let edges = edges(solid);
        selection.iter().map(|&i| edges[i].clone()).collect()
    };
    let ids = |edges: &[Edge]| -> Vec<_> { edges.iter().map(|edge| edge.id()).collect() };
    let (mut built, mut broke) = (0, 0);
    for (k, count) in (0..len).flat_map(|k| (1..=longest).map(move |count| (k, count))) {
        let selection: Vec<_> = (0..count).map(|i| (k + i) % len).collect();
        let intact = body();
        let builds = blend(&intact, &ids(&pick(&intact, &selection)), size, TOL).is_ok();
        built += usize::from(builds);
        for i in 0..len {
            let solid = body();
            let broken = &edges(&solid)[i];
            if break_edge(&solid, broken).is_none() {
                continue;
            }
            broke += 1;
            let selected = pick(&solid, &selection);
            let result = blend(&solid, &ids(&selected), size, TOL);
            if let Some(i) = selection.iter().position(|&k| k == i) {
                let error = result.expect_err("the selected edge has no such point");
                assert_eq!(error.code, Code::ProjectionFailed, "{error}");
                assert_eq!(error.stage, "sample_boundary");
                assert_eq!(error.context.selection_index, Some(i));
                continue;
            }
            let touches = |face: &Face| {
                let mut ends = selected.iter().flat_map(|e| [e.front(), e.back()]);
                ends.any(|v| face.vertex_iter().any(|w| w == *v))
            };
            let has_broken = |face: &Face| face.edge_iter().any(|e| e.id() == broken.id());
            let apart = !solid
                .face_iter()
                .any(|face| has_broken(face) && touches(face));
            if remote && apart && count == 1 {
                let error = result.as_ref().err();
                assert_eq!(
                    error.is_none(),
                    builds,
                    "{selection:?} beside {i}: {error:?}"
                );
            }
            if let Ok(result) = result {
                assert!(builds);
                let old: Vec<_> = solid.face_iter().map(|face| face.id()).collect();
                for face in result.solid.face_iter() {
                    let fault = face.edge_iter().find(|edge| !is_sampled(edge));
                    let kept = |e: &Edge| e.id() == broken.id() && old.contains(&face.id());
                    assert!(fault.as_ref().is_none_or(kept));
                }
            }
        }
    }
    assert!((size > 1. || built > len / 2) && broke > len * len / 2);
}

fn as_wire(solid: &Solid, ids: &[EdgeID]) -> Wire {
    let edges = edges(solid).into_iter();
    edges.filter(|edge| ids.contains(&edge.id())).collect()
}

const FILLET_WIRE: EdgeBlend =
    |solid, ids, radius, tol| try_fillet_solid_along_wire(solid, &as_wire(solid, ids), radius, tol);
const CHAMFER_WIRE: EdgeBlend = |solid, ids, distance, tol| {
    try_chamfer_solid_along_wire(solid, &as_wire(solid, ids), distance, distance, tol)
};

#[test]
fn fillets_beside_an_unsampled_edge_build_or_are_diagnosed() {
    blend_beside_each_unsampled_edge(block, try_fillet_solid_edges, 0.3, 2, true);
    blend_beside_each_unsampled_edge(rounded_block, try_fillet_solid_edges, 0.3, 2, true);
    blend_beside_each_unsampled_edge(corner_block, try_fillet_solid_edges, 0.3, 2, false);
    // These use up whole edges.
    blend_beside_each_unsampled_edge(corner_block, try_fillet_solid_edges, 2.5, 2, false);
    blend_beside_each_unsampled_edge(rounded_block, try_fillet_solid_edges, 3.4, 2, false);
}

#[test]
fn fillets_beside_a_round_and_an_unsampled_edge_build_or_are_diagnosed() {
    blend_beside_each_unsampled_edge(post_block, try_fillet_solid_edges, 0.3, 3, false);
    blend_beside_each_unsampled_edge(pocket_block, try_fillet_solid_edges, 0.3, 3, false);
}

#[test]
fn wire_blends_beside_an_unsampled_edge_build_or_are_diagnosed() {
    blend_beside_each_unsampled_edge(block, FILLET_WIRE, 0.3, 1, true);
    blend_beside_each_unsampled_edge(rounded_block, FILLET_WIRE, 0.3, 1, true);
    blend_beside_each_unsampled_edge(corner_block, FILLET_WIRE, 0.3, 1, false);
    blend_beside_each_unsampled_edge(post_block, FILLET_WIRE, 0.3, 1, false);
    blend_beside_each_unsampled_edge(block, CHAMFER_WIRE, 0.3, 1, true);
    blend_beside_each_unsampled_edge(rounded_block, CHAMFER_WIRE, 0.3, 1, false);
    blend_beside_each_unsampled_edge(post_block, CHAMFER_WIRE, 0.3, 1, false);
    blend_beside_each_unsampled_edge(corner_block, CHAMFER_WIRE, 0.3, 1, false);
    blend_beside_each_unsampled_edge(corner_block, CHAMFER_WIRE, 2.5, 1, false);
}

#[test]
fn chamfers_beside_an_unsampled_edge_build_or_are_diagnosed() {
    blend_beside_each_unsampled_edge(block, try_chamfer_solid_edges, 0.3, 2, false);
    blend_beside_each_unsampled_edge(rounded_block, try_chamfer_solid_edges, 0.3, 2, false);
    blend_beside_each_unsampled_edge(corner_block, try_chamfer_solid_edges, 0.3, 2, false);
    blend_beside_each_unsampled_edge(pocket_block, try_chamfer_solid_edges, 0.3, 2, false);
    blend_beside_each_unsampled_edge(corner_block, try_chamfer_solid_edges, 2.5, 2, false);
    blend_beside_each_unsampled_edge(rounded_block, try_chamfer_solid_edges, 3.4, 2, false);
}

/// The arcs where the post or the pocket meets the top of the block.
fn rim(solid: &Solid) -> Wire {
    let on_rim =
        |p: Point3| (p.z - 6.).abs() < 1e-6 && ((p.x - 2.).hypot(p.y - 2.5) - 1.2).abs() < 1e-6;
    let is_rim = |wire: &Wire| wire.vertex_iter().all(|v| on_rim(v.point()));
    let mut wires = solid.face_iter().flat_map(|face| face.boundaries());
    wires.find(is_rim).unwrap()
}

/// These rims are intact, but their curves have no points beyond the ends of the arcs.
#[test]
fn chamfers_of_a_boolean_rim_build_or_are_refused() {
    use std::f64::consts::PI;
    let post = 120. + PI * 1.44 * 2.;
    let pocket = 120. - PI * 1.44 * 2.;
    for (body, volume, side) in [(post_block(), post, 1.), (pocket_block(), pocket, -1.)] {
        let rim = rim(&body);
        assert!(rim
            .iter()
            .all(|e| matches!(e.curve(), Curve::IntersectionCurve(_))));
        for size in [0.1, 0.3, 0.5] {
            let result = try_chamfer_solid_along_wire(&body, &rim, size, size, TOL).unwrap();
            let expected = volume + side * PI * size * size * (1.2 + size / 3.);
            let mesh = result.solid.triangulation(TOL).to_polygon();
            assert!(
                (mesh.volume() - expected).abs() < 0.03,
                "{size}: {}",
                mesh.volume()
            );
        }
        let arc: Wire = vec![rim[0].clone()].into();
        let refused = |error: Diagnostic| {
            assert_eq!(error.code, Code::BlendConstructionFailed);
            assert_eq!(error.stage, "find_contact");
        };
        for size in [0.8, 1.2, 2., 2.5, 3.4] {
            refused(try_chamfer_solid_along_wire(&body, &arc, size, size, TOL).unwrap_err());
            refused(try_fillet_solid_along_wire(&body, &arc, size, TOL).unwrap_err());
        }
        for size in [2., 2.5, 3.4] {
            refused(try_chamfer_solid_along_wire(&body, &rim, size, size, TOL).unwrap_err());
        }
    }
}

#[test]
fn input_errors_come_before_an_unsampled_edge() {
    let solid = block();
    let edge = &edges(&solid)[0];
    break_edge(&solid, edge).unwrap();
    let blends: [EdgeBlend; 2] = [try_fillet_solid_edges, try_chamfer_solid_edges];
    for blend in blends {
        let code = |edges: &[EdgeID], size, tol| blend(&solid, edges, size, tol).unwrap_err().code;
        let id = edge.id();
        let other = edges(&block())[0].id();
        assert_eq!(code(&[id, id], 0.3, TOL), Code::DuplicateSelection);
        assert_eq!(code(&[id, other], 0.3, TOL), Code::UnknownEdge);
        assert_eq!(code(&[id], -1., TOL), Code::InvalidParameter);
        for tol in [0., -1., f64::NAN, f64::INFINITY] {
            assert_ne!(code(&[id], 0.3, tol), Code::ProjectionFailed);
        }
    }
}
