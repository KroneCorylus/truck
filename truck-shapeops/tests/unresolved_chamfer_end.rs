//! A spline rim whose contacts stop short of a side wall. The bevel of a lone edge extends them
//! past their fit, and its intersection with that wall may then have no point at its end. Chamfers
//! selected as a set continue the contacts on their supports instead.
mod common;
use common::blend::{assert_step, edge_through, face_through};
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{
    try_chamfer_solid_edge, try_chamfer_solid_edges, try_chamfer_solid_edges_with_distances,
    BlendResult,
};

/// One selected edge: a point on it, and its distances on the side containing the second point
/// and on the other side.
type Chamfer = (Point3, Point3, [f64; 2]);

const DEPTH: f64 = 3.;

/// Height and slope of the profile, a C1 join of two parabolas at 2.
fn profile(x: f64) -> (f64, f64) {
    let r = (x - 2.).max(0.);
    (
        3. + 0.9 * x - 0.3 * x * x + 0.1 * r * r,
        0.9 - 2. * 0.3 * x + 2. * 0.1 * r,
    )
}

fn height(x: f64) -> f64 { profile(x).0 }

/// Height at `x` of the profile moved `distance` inward along its normal, past its ends if needed.
fn offset(x: f64, distance: f64) -> f64 {
    let moved = |t: f64| {
        let (y, slope) = profile(t);
        let q = f64::hypot(1., slope);
        (t + distance * slope / q, y - distance / q)
    };
    let (mut lo, mut hi) = (x - distance - 1e-9, x + distance + 1e-9);
    for _ in 0..50 {
        let t = (lo + hi) / 2.;
        if moved(t).0 < x {
            lo = t;
        } else {
            hi = t;
        }
    }
    moved(lo).1
}

fn midpoint(a: f64, b: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / n as f64;
    (0..n).map(|i| f(a + h * (i as f64 + 0.5))).sum::<f64>() * h
}

/// Material above the profile moved inward by the setback left at each depth below the end.
fn rim_removal([end, wall]: [f64; 2]) -> f64 {
    midpoint(0., wall, 400, |depth| {
        let setback = end * (1. - depth / wall);
        midpoint(0., 4., 400, |x| height(x) - offset(x, setback))
    })
}

const VOLUME: f64 = 39.2;

/// `0 <= x <= 4`, `0 <= y <= height(x)`, `0 <= z <= DEPTH`.
fn block() -> Solid {
    let point = |x: f64, y: f64| Point3::new(x, y, 0.);
    // Rounding decides whether the wall section resolves, so 2.2 must stay 2.1999999999999997.
    let pole = |x: f64, from: f64| {
        let (y, slope) = profile(from);
        point(x, y + slope * (x - from))
    };
    let poles = vec![pole(0., 0.), pole(1., 0.), pole(3., 4.), pole(4., 4.)];
    let top = BSplineCurve::new(KnotVec::from(vec![0., 0., 0., 2., 4., 4., 4.]), poles);
    let v = builder::vertices([
        point(0., 0.),
        point(4., 0.),
        point(4., height(4.)),
        point(0., height(0.)),
    ]);
    let wire = wire![
        builder::line(&v[0], &v[1]),
        builder::line(&v[1], &v[2]),
        Edge::new(&v[3], &v[2], top.into()).inverse(),
        builder::line(&v[3], &v[0]),
    ];
    let face = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&face, Vector3::unit_z() * DEPTH)
}

fn spline_rim([end, wall]: [f64; 2]) -> Chamfer {
    let inside = Point3::new(1., 1., DEPTH);
    (Point3::new(1., height(1.), DEPTH), inside, [end, wall])
}

fn upright([front, side]: [f64; 2]) -> Chamfer {
    (
        Point3::new(0., 0., 1.),
        Point3::new(1., 0., 1.),
        [front, side],
    )
}

fn resolve(solid: &Solid, (point, side, mut d): Chamfer) -> (EdgeID, [f64; 2]) {
    let shell = &solid.boundaries()[0];
    let id = edge_through(shell, point).id();
    let first = (0..shell.len())
        .find(|&f| shell[f].edge_iter().any(|e| e.id() == id))
        .unwrap();
    if first != face_through(shell, side) {
        d.reverse();
    }
    (id, d)
}

fn chamfer(
    solid: &Solid,
    chamfers: &[Chamfer],
    tol: f64,
) -> std::result::Result<BlendResult, Diagnostic> {
    let edges: Vec<_> = chamfers.iter().map(|&c| resolve(solid, c)).collect();
    let before = serde_json::to_value(solid.compress()).unwrap();
    let result = try_chamfer_solid_edges_with_distances(solid, &edges, &[], tol);
    assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    result
}

/// Distances at which the solver finds no end point for the extended bevel on the wall `x = 4`.
const UNRESOLVED: [f64; 2] = [1.0461982413837236, 1.9114210014031408];
const UPRIGHT: [f64; 2] = [1.6245604041865078, 0.9142597261332108];

/// Worst distance error of the bevel of `chamfer` at its two contacts, which lie on the block.
fn setback_error(bevel: &Face, distances: [f64; 2], rim: bool) -> f64 {
    let zero = |f: &dyn Fn(Point3) -> f64, points: &[Point3]| {
        points.iter().map(|&p| f(p).abs()).fold(0., f64::max)
    };
    // The supports, and how far a contact on each is from its requested place.
    type Measure = Box<dyn Fn(Point3) -> f64>;
    let [d0, d1] = distances;
    let sides: [(Measure, Measure); 2] = if rim {
        [
            (
                Box::new(|p| DEPTH - p.z),
                Box::new(move |p| p.y - offset(p.x, d0)),
            ),
            (
                Box::new(|p| height(p.x) - p.y),
                Box::new(move |p| DEPTH - p.z - d1),
            ),
        ]
    } else {
        [
            (Box::new(|p| p.y), Box::new(move |p| p.x - d0)),
            (Box::new(|p| p.x), Box::new(move |p| p.y - d1)),
        ]
    };
    let edges: Vec<Vec<Point3>> = bevel
        .edge_iter()
        .map(|edge| {
            let curve = edge.curve();
            let (a, b) = curve.range_tuple();
            let point = |i: usize| curve.subs(a + (b - a) * i as f64 / 64.);
            (0..=64).map(point).collect()
        })
        .collect();
    let errors = sides.map(|(support, place)| {
        let mut on = edges.iter().filter(|e| zero(&*support, e) < TOLERANCE);
        let contact = on.next().expect("a contact on the support");
        assert!(on.next().is_none(), "one contact per support");
        zero(&*place, contact)
    });
    errors[0].max(errors[1])
}

#[test]
fn separate_chamfers_continue_past_an_unresolved_end() {
    let input = block();
    for (rim, side, tol) in [
        (UNRESOLVED, UPRIGHT, 1e-3),
        (UNRESOLVED, UPRIGHT, 1e-2),
        (UNRESOLVED, [1.6, UPRIGHT[1]], 1e-3),
        ([1.0462, 1.9114], [1.6246, 0.9143], 1e-3),
        ([0.5; 2], [0.5; 2], 1e-3),
    ] {
        let volume = VOLUME - rim_removal(rim) - side[0] * side[1] * DEPTH / 2.;
        let chamfers = [spline_rim(rim), upright(side)];
        let results = [chamfers, [chamfers[1], chamfers[0]]]
            .map(|chamfers| chamfer(&input, &chamfers, tol).unwrap());
        let [first, second] = results
            .each_ref()
            .map(|r| serde_json::to_value(r.solid.compress()).unwrap());
        assert_eq!(first, second);
        let result = &results[0];
        common::assert_counts(&result.solid, 12, 18, 8);
        common::assert_solid(&result.solid, volume, &[0], 2e-5);
        assert_step(&result.solid, volume, 1e-3);
        // The bevel of the rim is the one that reaches the end of the block at x = 4.
        let (rims, uprights): (Vec<_>, Vec<_>) = result
            .generated_faces
            .iter()
            .partition(|face| face.vertex_iter().any(|v| v.point().x > 3.9));
        let ([rim_face], [upright_face]) = (&rims[..], &uprights[..]) else {
            panic!("one bevel per edge");
        };
        assert!(setback_error(rim_face, rim, true) < TOLERANCE);
        assert!(setback_error(upright_face, side, false) < TOLERANCE);
    }
}

#[test]
fn a_spline_rim_selected_as_a_set_keeps_its_distances() {
    let input = block();
    let result = chamfer(&input, &[spline_rim(UNRESOLVED)], 1e-3).unwrap();
    let volume = VOLUME - rim_removal(UNRESOLVED);
    common::assert_counts(&result.solid, 10, 15, 7);
    common::assert_solid(&result.solid, volume, &[0], 2e-5);
    assert_step(&result.solid, volume, 1e-3);
    assert!(setback_error(&result.generated_faces[0], UNRESOLVED, true) < TOLERANCE);

    let chamfers = [spline_rim([0.5; 2]), upright([0.5; 2])];
    let ids = chamfers.map(|c| resolve(&input, c).0);
    let [equal, pairs] = [
        try_chamfer_solid_edges(&input, &ids, 0.5, 1e-3),
        chamfer(&input, &chamfers, 1e-3),
    ]
    .map(|r| serde_json::to_value(r.unwrap().solid.compress()).unwrap());
    assert_eq!(equal, pairs);
}

#[test]
fn separate_chamfers_that_do_not_fit_are_rejected() {
    let input = block();
    for chamfers in [
        // Past the far end of the wall.
        vec![spline_rim([0.5, 3.5]), upright([0.5; 2])],
        // Both cuts use up the edge between the rim and the upright.
        vec![spline_rim([1., 1.]), upright([0.5, 2.5])],
        vec![upright([0.5, 2.5]), spline_rim([1., 1.])],
    ] {
        let error = chamfer(&input, &chamfers, 1e-3).unwrap_err();
        assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
    }
    // The setback exceeds the radius of curvature of the profile, so its contact folds.
    let error = chamfer(&input, &[spline_rim([1.8, 1.]), upright([0.3; 2])], 1e-3).unwrap_err();
    assert_eq!(error.code, Code::BlendConstructionFailed, "{error}");
}

#[test]
fn separate_chamfers_do_not_cut_into_a_pocket_or_a_cavity() {
    let chamfers = [spline_rim([1.; 2]), upright([0.3; 2])];
    let cuboid = |min: Point3, max: Point3| primitive::cuboid(BoundingBox::from_iter([min, max]));
    // A blind pocket from the far end passes under the bevel without touching any contact.
    let pocket = |top: f64| {
        let tool = cuboid(Point3::new(1., 2.6, -1.), Point3::new(2., 3.2, top));
        truck_shapeops::try_subtract(&block(), &tool, 0.01).unwrap()
    };
    let error = chamfer(&pocket(2.7), &chamfers, 1e-3).unwrap_err();
    assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
    assert_eq!(error.stage, "validate_clearance");
    let result = chamfer(&pocket(1.5), &chamfers, 1e-3).unwrap();
    let volume = VOLUME - rim_removal([1.; 2]) - 0.3 * 0.3 * DEPTH / 2. - 0.6 * 1.5;
    common::assert_solid(&result.solid, volume, &[0], 1e-4);

    // Separate spline chamfers need a solid with one shell.
    let mut boundaries = block().into_boundaries();
    let mut void = cuboid(Point3::new(1., 1., 1.), Point3::new(2., 2., 2.)).into_boundaries();
    void[0].invert();
    boundaries.append(&mut void);
    let error = chamfer(&Solid::new(boundaries), &chamfers, 1e-3).unwrap_err();
    assert_eq!(error.code, Code::UnsupportedGeometry, "{error}");
}

#[test]
fn invalid_selections_keep_their_diagnostics() {
    let input = block();
    let [rim, side] = [spline_rim(UNRESOLVED), upright(UPRIGHT)].map(|c| resolve(&input, c));
    let foreign = resolve(&block(), spline_rim(UNRESOLVED));
    for (edges, code) in [
        (vec![rim, side, rim], Code::DuplicateSelection),
        (vec![rim, foreign], Code::UnknownEdge),
        (vec![rim, (side.0, [0., 1.])], Code::InvalidParameter),
    ] {
        let error = try_chamfer_solid_edges_with_distances(&input, &edges, &[], 1e-3).unwrap_err();
        assert_eq!(error.code, code, "{error}");
    }

    // All three edges of a corner are outside this construction, whose attempt leaves no trace.
    let left = (
        Point3::new(0., 1., DEPTH),
        Point3::new(1., 1., DEPTH),
        [0.4, 0.3],
    );
    let corner = (Point3::new(0., 3., 1.), Point3::new(0., 1., 1.), [0.3, 0.2]);
    let error = chamfer(&input, &[spline_rim([0.5; 2]), left, corner], 1e-3).unwrap_err();
    assert_eq!(error.code, Code::UnsupportedGeometry, "{error}");
    assert_eq!(
        (error.operation, error.stage),
        ("blend", "intersect_straight_blends")
    );
}

#[test]
fn a_spline_rim_with_an_unresolved_end_reports_a_diagnostic() {
    let whole = block();
    let cut = chamfer(&whole, &[upright(UPRIGHT)], 1e-3).unwrap().solid;
    for solid in [whole, cut] {
        let (id, [d0, d1]) = resolve(&solid, spline_rim(UNRESOLVED));
        let before = serde_json::to_value(solid.compress()).unwrap();
        let error = try_chamfer_solid_edge(&solid, id, d0, d1, 1e-3).unwrap_err();
        assert_eq!(error.code, Code::BlendConstructionFailed, "{error}");
        assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    }
}

#[test]
fn separate_straight_chamfers_on_the_same_block_keep_their_volume() {
    let input = block();
    let [end, wall] = [0.6, 0.5];
    let side = (
        Point3::new(4., 1., DEPTH),
        Point3::new(1., 1., DEPTH),
        [end, wall],
    );
    let bevel = midpoint(4. - end, 4., 4000, |x| {
        wall * (x - 4. + end) / end * height(x)
    });
    let volume = VOLUME - UPRIGHT[0] * UPRIGHT[1] * DEPTH / 2. - bevel;
    for chamfers in [[upright(UPRIGHT), side], [side, upright(UPRIGHT)]] {
        let result = chamfer(&input, &chamfers, 1e-3).unwrap();
        assert_eq!(result.generated_faces.len(), 2);
        assert_eq!(result.solid.boundaries()[0].len(), 8);
        common::assert_solid(&result.solid, volume, &[0], 1e-4);
        assert_step(&result.solid, volume, 1e-3);
    }
}

#[test]
fn an_edge_without_a_point_at_its_end_is_inconsistent() {
    let plane = |z: f64| {
        let o = Point3::new(0., 0., z);
        Box::new(Plane::new(o, o + Vector3::unit_x(), o + Vector3::unit_y()).into())
    };
    let [a, b] = [Point3::origin(), Point3::new(1., 0., 0.)];
    let v = builder::vertices([a, b]);
    let edge = |z: f64| {
        let leader = Box::new(Line(a, b).into());
        Edge::new(
            &v[0],
            &v[1],
            Curve::IntersectionCurve(IntersectionCurve::new(plane(0.), plane(z), leader)),
        )
    };
    assert!(edge(0.).is_geometric_consistent());
    assert!(!edge(1.).is_geometric_consistent());
}
