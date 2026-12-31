//! Chamfers beside a blind pocket or a cavity that the new bevel may cut into. It shares no vertex
//! with the bevel, and its spline walls hide bulges between the places a mesher samples.
mod common;
use common::blend::edge_through;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{
    try_chamfer_solid_along_wire, try_chamfer_solid_along_wire_angle,
    try_chamfer_solid_along_wire_chord, try_chamfer_solid_edge, try_chamfer_solid_edges,
    try_chamfer_solid_edges_with_distances, BlendResult,
};

const WIDTH: f64 = 4.;
const HEIGHT: f64 = 3.;
const TOL: f64 = 1e-3;

/// Pole heights of a wall with one bulge, exactly straight from 0.4 to 1 of its length.
const HIDDEN: [f64; 13] = [2., 2., 3.4, 3.4, 2., 2., 2., 2., 2., 2., 2., 2., 2.];

fn at(x: f64, y: f64) -> Point3 { Point3::new(x, y, 0.) }

fn spline(degree: usize, knots: &[f64], poles: &[(f64, f64)]) -> BSplineCurve<Point3> {
    let mut all = vec![knots[0]; degree];
    all.extend(knots);
    all.extend(vec![knots[knots.len() - 1]; degree]);
    BSplineCurve::new(all.into(), poles.iter().map(|&(x, y)| at(x, y)).collect())
}

/// A spline over `from..to` in x with even knots. Its poles have these heights and lie at the
/// averages of their knots, so that x is linear in the parameter and equal heights give an
/// exactly straight stretch.
fn heights(degree: usize, from: f64, to: f64, heights: &[f64]) -> BSplineCurve<Point3> {
    let spans = heights.len() - degree;
    let knots: Vec<f64> = (0..=spans).map(|i| i as f64 / spans as f64).collect();
    let knot = |i: usize| knots[i.saturating_sub(degree - 1).min(spans)];
    let average = |i: usize| (i..i + degree).map(knot).sum::<f64>() / degree as f64;
    let poles = heights.iter().enumerate();
    let poles: Vec<_> = poles
        .map(|(i, &y)| (from + (to - from) * average(i), y))
        .collect();
    spline(degree, &knots, &poles)
}

fn flat_rim() -> BSplineCurve<Point3> {
    let poles = [(0., 3.6), (1., 3.64), (3., 3.65), (4., 3.62)];
    spline(2, &[0., 2., 4.], &poles)
}

/// Straight sides from `y = low` up to `top`, which runs in x.
fn outline(top: Curve, low: f64) -> Face {
    let (a, b) = (top.front(), top.back());
    let v = builder::vertices([at(a.x, low), at(b.x, low), b, a]);
    let wire = wire![
        builder::line(&v[0], &v[1]),
        builder::line(&v[1], &v[2]),
        Edge::new(&v[3], &v[2], top).inverse(),
        builder::line(&v[3], &v[0]),
    ];
    builder::try_attach_plane(&[wire]).unwrap()
}

fn on(face: &Face, z: f64) -> bool {
    face.vertex_iter()
        .all(|v| (v.point().z - z).abs() < TOLERANCE)
}

/// The block under `rim`, with a pocket from below that reaches `top` between `y = 1` and `wall`.
/// `ceiling` replaces the flat end of the pocket.
fn pocketed(rim: &BSplineCurve<Point3>, wall: Curve, top: f64, ceiling: Option<Surface>) -> Solid {
    let block: Solid =
        builder::tsweep(&outline(rim.clone().into(), 0.), Vector3::unit_z() * HEIGHT);
    let pocket: Solid = builder::tsweep(&outline(wall, 1.), Vector3::unit_z() * top);
    let (block, pocket) = (&block.boundaries()[0], &pocket.boundaries()[0]);
    let base = block.iter().find(|f| on(f, 0.)).unwrap();
    let mouth = pocket.iter().find(|f| on(f, 0.)).unwrap();
    let mut wires = base.boundaries();
    wires.push(mouth.boundaries()[0].inverse());
    let mut shell: Shell = block.iter().filter(|f| !on(f, 0.)).cloned().collect();
    shell.push(Face::try_new(wires, base.oriented_surface()).unwrap());
    for face in pocket.iter().filter(|f| !on(f, 0.)) {
        let face = match &ceiling {
            Some(surface) if on(face, top) => {
                Face::try_new(face.boundaries(), surface.clone()).unwrap()
            }
            _ => face.clone(),
        };
        shell.push(face.inverse());
    }
    Solid::try_new(vec![shell]).unwrap()
}

/// Chamfers the rim at the end `z = HEIGHT` and the upright edge at the origin by `d`.
fn chamfer(
    solid: &Solid,
    rim: &BSplineCurve<Point3>,
    d: f64,
    size: f64,
    motion: Matrix4,
) -> std::result::Result<BlendResult, Diagnostic> {
    let placed = motion * Matrix4::from_scale(size);
    let solid = builder::transformed(solid, placed);
    let (a, b) = rim.range_tuple();
    let on_rim = rim.subs(a + 0.7 * (b - a)) + Vector3::unit_z() * HEIGHT;
    let selected = [on_rim, Point3::new(0., 0., 1.)].map(|p| {
        let edge = edge_through(&solid.boundaries()[0], placed.transform_point(p));
        (edge.id(), [d * size; 2])
    });
    try_chamfer_solid_edges_with_distances(&solid, &selected, &[], TOL)
}

/// Least distance in the plane between the pocket wall at depth `HEIGHT - z` and the bevel there,
/// which lies `d - depth` inside the rim. Negative where the bevel cuts into the pocket.
fn clearance(rim: &BSplineCurve<Point3>, wall: &Curve, z: f64, d: f64) -> f64 {
    let samples = |curve: &Curve| -> Vec<Point3> {
        let (a, b) = curve.range_tuple();
        (0..=2000)
            .map(|i| curve.subs(a + (b - a) * i as f64 / 2000.))
            .collect()
    };
    let rim = samples(&rim.clone().into());
    let nearest = |p: Point3| {
        rim.iter()
            .map(|q| p.distance(*q))
            .fold(f64::INFINITY, f64::min)
    };
    let wall = samples(wall).into_iter().map(nearest);
    wall.fold(f64::INFINITY, f64::min) - (d - (HEIGHT - z))
}

fn assert_rejected(result: std::result::Result<BlendResult, Diagnostic>) {
    let error = result.map(drop).unwrap_err();
    assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
    assert_eq!(error.stage, "validate_clearance");
}

fn placements() -> [(f64, Matrix4); 3] {
    let turn = Matrix4::from_axis_angle(Vector3::new(1., 2., -1.).normalize(), Rad(0.7));
    let motion = Matrix4::from_translation(Vector3::new(7., -5., 3.)) * turn;
    let one = Matrix4::identity();
    [(1., one), (30., one), (1., motion)]
}

/// Checks one rejected and several accepted pocket heights against the exact gap.
fn check(rim: &BSplineCurve<Point3>, wall: &Curve, d: f64, blocked: f64, clear: &[f64]) {
    assert!(clearance(rim, wall, blocked, d) < -0.02);
    for (size, motion) in placements() {
        let solid = pocketed(rim, wall.clone(), blocked, None);
        assert_rejected(chamfer(&solid, rim, d, size, motion));
        for &top in clear {
            assert!(clearance(rim, wall, top, d) > 0.02);
            let solid = pocketed(rim, wall.clone(), top, None);
            let result = chamfer(&solid, rim, d, size, motion).unwrap();
            common::assert_topology(&result.solid, &[0]);
            assert!(result.solid.is_geometric_consistent());
            assert_eq!(result.solid.boundaries()[0].len(), 13);
        }
    }
}

/// The wall starts and ends at y = 2 and reaches y = 3.21 near x = 1.
fn wavy_wall() -> BSplineCurve<Point3> {
    let points = [2., 3.1, 2., 2., 2., 2., 2., 2., 2.]
        .into_iter()
        .enumerate();
    let points = points.map(|(i, y)| (i as f64 / 8., at(0.6 + 0.35 * i as f64, y)));
    let mut knots = vec![0.; 4];
    knots.extend((2..=6).map(|i| i as f64 / 8.));
    knots.extend([1.; 4]);
    BSplineCurve::interpole(knots.into(), points.collect::<Vec<_>>())
}

#[test]
fn a_bevel_does_not_cut_into_a_pocket_whose_wall_bulges_off_its_chord() {
    check(&flat_rim(), &wavy_wall().into(), 1., 2.7, &[1.5, 2.3]);
}

#[test]
fn accepted_bevels_beside_a_pocket_remove_the_same_material_as_without_it() {
    let (rim, wall) = (flat_rim(), wavy_wall());
    let one = Matrix4::identity();
    let area = |curve: &BSplineCurve<Point3>, low: f64| {
        let (a, b) = curve.range_tuple();
        let step = (b - a) / 20000.;
        let strip = |i: usize| {
            let [p, q] = [i, i + 1].map(|i| curve.subs(a + i as f64 * step));
            (q.x - p.x) * ((p.y + q.y) / 2. - low)
        };
        (0..20000).map(strip).sum::<f64>()
    };
    let block: Solid =
        builder::tsweep(&outline(rim.clone().into(), 0.), Vector3::unit_z() * HEIGHT);
    let plain = chamfer(&block, &rim, 1., 1., one).unwrap().solid;
    let plain = plain.triangulation(1e-4).to_polygon().volume();
    let removed = area(&rim, 0.) * HEIGHT - plain;
    // A triangle beside the upright edge, and nearly one under the whole rim.
    assert!((removed - 0.5 * (HEIGHT + WIDTH)).abs() < 0.02, "{removed}");
    for top in [1.5, 2.3] {
        let solid = pocketed(&rim, wall.clone().into(), top, None);
        let result = chamfer(&solid, &rim, 1., 1., one).unwrap();
        let volume = plain - area(&wall, 1.) * top;
        common::assert_solid(&result.solid, volume, &[0], 1e-3);
        common::blend::assert_step(&result.solid, volume, 1e-3);
    }
}

/// The wall is exactly straight from 0.4 to 1 of its length, where a mesher looks for a bend.
#[test]
fn a_bulge_beside_an_exactly_straight_stretch_blocks_the_bevel() {
    let wall = heights(3, 0.6, 3.4, &HIDDEN);
    let chord = |t: f64| at(0.6 + 2.8 * t, 2.);
    for t in [0.4, 0.45, 0.5, 0.55, 0.6] {
        assert!(wall.subs(t).distance(chord(t)) < 1e-12);
    }
    check(&flat_rim(), &wall.into(), 1., 2.7, &[1.5, 2.1]);
}

/// The bevel itself bends beside a long, almost straight stretch. The rim dips a little at its
/// ends, so that its contacts stop short of the side walls as those of the other rims do.
#[test]
fn a_dent_of_the_rim_carries_its_bevel_into_a_straight_pocket() {
    let mut y = vec![3.6; 13];
    (y[2], y[3]) = (3.4, 3.4);
    (y[0], y[12]) = (3.5995, 3.5995);
    let rim = heights(2, 0., WIDTH, &y);
    let wall = Line(at(0.6, 3.3), at(3.4, 3.3));
    check(&rim, &wall.into(), 0.3, 2.95, &[2., 2.75]);
}

/// With level ends, chamfers of single wires build both bevels one after the other.
#[test]
fn separate_wires_do_not_cut_into_a_pocket() {
    let mut y = vec![3.6; 13];
    (y[2], y[3]) = (3.4, 3.4);
    let rim = heights(2, 0., WIDTH, &y);
    let wall = Line(at(0.6, 3.3), at(3.4, 3.3));
    check(&rim, &wall.into(), 0.3, 2.95, &[2., 2.75]);
}

fn cuboid(min: [f64; 3], max: [f64; 3]) -> Solid {
    primitive::cuboid(BoundingBox::from_iter([
        Point3::from(min),
        Point3::from(max),
    ]))
}

type Outcome = std::result::Result<BlendResult, Diagnostic>;

/// Chamfers the rim `y = 3.6`, `z = HEIGHT` by 1 through every public chamfer. Where two edges
/// fit, the upright edge at the origin is chamfered too, by the distance returned.
fn every_chamfer(solid: &Solid, placed: Matrix4, size: f64) -> [(&'static str, f64, Outcome); 7] {
    let before = serde_json::to_value(solid.compress()).unwrap();
    let shell = &solid.boundaries()[0];
    let [rim, side] = [Point3::new(2., 3.6, HEIGHT), Point3::new(0., 0., 1.)]
        .map(|p| edge_through(shell, placed.transform_point(p)));
    let on_rim = |face: &&Face| face.edge_iter().any(|edge| edge.id() == rim.id());
    let reference = shell.face_iter().find(on_rim).unwrap().id();
    let (wire, rim, side) = (wire![rim.clone()], rim.id(), side.id());
    let unequal = [(rim, [size; 2]), (side, [0.5 * size; 2])];
    let angle = Rad(std::f64::consts::FRAC_PI_4);

    let one = try_chamfer_solid_edges(solid, &[rim], size, TOL);
    let two = try_chamfer_solid_edges(solid, &[rim, side], size, TOL);
    let distances = try_chamfer_solid_edges_with_distances(solid, &unequal, &[], TOL);
    let edge = try_chamfer_solid_edge(solid, rim, size, size, TOL);
    let along = try_chamfer_solid_along_wire(solid, &wire, size, size, TOL);
    let chord = try_chamfer_solid_along_wire_chord(solid, &wire, size, size, TOL);
    let angle = try_chamfer_solid_along_wire_angle(solid, &wire, reference, size, angle, TOL);
    assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    [
        ("one edge", 0., one),
        ("two edges", 1., two),
        ("distances", 0.5, distances),
        ("single edge", 0., edge),
        ("wire", 0., along),
        ("chord", 0., chord),
        ("angle", 0., angle),
    ]
}

/// Checks every public chamfer of a flat block whose hollow `cut` reaches a height, where a
/// chamfer by 1 removes everything above `z + y = 5.6`.
fn check_every_chamfer(hollow: impl Fn(f64) -> (Solid, f64), genera: &[usize]) {
    for (top, blocked) in [(2.7, true), (2.3, false)] {
        let (solid, hollow) = hollow(top);
        for (size, motion) in placements() {
            let placed = motion * Matrix4::from_scale(size);
            let solid = builder::transformed(&solid, placed);
            for (call, upright, result) in every_chamfer(&solid, placed, size) {
                if blocked {
                    let error = result.map(drop).expect_err(call);
                    assert_eq!(error.code, Code::OutsideNeighbour, "{call}: {error}");
                    assert_eq!(error.stage, "validate_clearance", "{call}");
                    continue;
                }
                let result = result.unwrap_or_else(|error| panic!("{call}: {error}"));
                let removed = 0.5 * WIDTH + 0.5 * upright * upright * HEIGHT;
                let volume = WIDTH * 3.6 * HEIGHT - hollow - removed;
                let scale = size.powi(3);
                common::assert_solid(&result.solid, volume * scale, genera, 1e-3 * scale);
            }
        }
    }
}

#[test]
fn no_chamfer_of_a_straight_edge_cuts_into_a_pocket() {
    let pocketed = |top: f64| {
        let block = cuboid([0.; 3], [WIDTH, 3.6, HEIGHT]);
        let tool = cuboid([0.6, 1., -1.], [3.4, 3.2, top]);
        let solid = truck_shapeops::try_subtract(&block, &tool, 0.01).unwrap();
        (solid, 2.8 * 2.2 * top)
    };
    check_every_chamfer(pocketed, &[0]);
}

/// Meshes cannot be as fine as the tolerance asked for here.
#[test]
fn a_pocket_blocks_a_bevel_at_a_very_fine_tolerance() {
    for (top, blocked) in [(2.7, true), (2.3, false)] {
        let solid = pocketed(&flat_rim(), wavy_wall().into(), top, None);
        let edge = edge_through(&solid.boundaries()[0], Point3::new(0., 1., HEIGHT)).id();
        // Beside the pocket, whose wall starts at x = 0.6.
        let result = try_chamfer_solid_edge(&solid, edge, 1., 1., 1e-7);
        assert_eq!(result.is_err(), blocked);
        if let Err(error) = result {
            assert_eq!(error.stage, "validate_clearance", "{error}");
        }
    }
}

#[test]
fn no_chamfer_cuts_into_a_cavity() {
    let hollowed = |top: f64| {
        let mut boundaries = cuboid([0.; 3], [WIDTH, 3.6, HEIGHT]).into_boundaries();
        let mut void = cuboid([0.6, 1., 0.5], [3.4, 3.2, top]);
        void.not();
        boundaries.extend(void.into_boundaries());
        (Solid::new(boundaries), 2.8 * 2.2 * (top - 0.5))
    };
    check_every_chamfer(hollowed, &[0, 0]);
}

/// Nothing crosses the bevel when the cavity lies wholly in the corner that it removes.
#[test]
fn no_chamfer_leaves_a_cavity_outside_the_body() {
    let hollowed = |top: f64| {
        let low = if top > 2.5 { 2.7 } else { 1.7 };
        let (min, max) = ([1., 3.3, low], [3., 3.5, low + 0.2]);
        assert_eq!(min[1] + min[2] > 5.6, top > 2.5);
        assert_eq!(max[1] + max[2] < 5.6, top < 2.5);
        let mut boundaries = cuboid([0.; 3], [WIDTH, 3.6, HEIGHT]).into_boundaries();
        let mut void = cuboid(min, max);
        void.not();
        boundaries.extend(void.into_boundaries());
        (Solid::new(boundaries), 2. * 0.2 * 0.2)
    };
    check_every_chamfer(hollowed, &[0, 0]);
}

/// The boolean leaves the mouth of this pocket an edge that has no point at some parameter.
#[test]
fn a_face_with_an_unresolved_edge_reports_a_diagnostic() {
    let rim = flat_rim();
    let block: Solid =
        builder::tsweep(&outline(rim.clone().into(), 0.), Vector3::unit_z() * HEIGHT);
    let wall = [2., 2., 3.4, 3.4, 2., 2., 2., 2., 1.7, 2., 2., 2.4, 2.];
    let tool = outline(heights(3, 0.6, 3.4, &wall).into(), 1.);
    let tool = builder::translated(&tool, -Vector3::unit_z());
    let tool: Solid = builder::tsweep(&tool, Vector3::unit_z() * 3.1);
    let solid = truck_shapeops::try_subtract(&block, &tool, 0.05).unwrap();
    let unresolved = |edge: Edge| match edge.curve() {
        Curve::IntersectionCurve(c) => c.try_parameter_division(c.range_tuple(), TOL).is_none(),
        _ => false,
    };
    assert!(solid.edge_iter().any(unresolved), "a case for this test");

    let shell = &solid.boundaries()[0];
    let [top, side] = [
        rim.subs(2.8) + Vector3::unit_z() * HEIGHT,
        Point3::new(0., 0., 1.),
    ]
    .map(|p| edge_through(shell, p).id());
    let before = serde_json::to_value(solid.compress()).unwrap();
    // The upright edge ends on the face around the mouth.
    for edges in [vec![side], vec![top, side], vec![side, top]] {
        let error = try_chamfer_solid_edges(&solid, &edges, 0.4, TOL).unwrap_err();
        assert_eq!(error.code, Code::ProjectionFailed, "{error}");
        assert_eq!(error.stage, "sample_boundary");
    }
    // The rim stays away from it.
    let result = try_chamfer_solid_edges(&solid, &[top], 0.4, TOL).unwrap();
    common::assert_topology(&result.solid, &[0]);
    assert_eq!(result.generated_faces.len(), 1);
    assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
}

/// The same hidden bulge with weights that change along the wall.
#[test]
fn a_rational_wall_blocks_the_bevel() {
    let wall = heights(3, 0.6, 3.4, &HIDDEN);
    let weights = [1., 2., 3., 2., 1., 1., 1., 1., 1., 1., 1., 1., 1.];
    let poles = wall.control_points().iter().zip(weights);
    let poles = poles.map(|(p, w)| (p.to_vec() * w).extend(w)).collect();
    let wall = NurbsCurve::new(BSplineCurve::new(wall.knot_vec().clone(), poles));
    check(&flat_rim(), &wall.into(), 1., 2.7, &[1.5, 2.1]);
}

/// A pocket cut by a boolean has intersection curves for edges, which have no box.
#[test]
fn a_pocket_from_a_boolean_blocks_the_bevel() {
    let rim = flat_rim();
    let block: Solid =
        builder::tsweep(&outline(rim.clone().into(), 0.), Vector3::unit_z() * HEIGHT);
    let mut heights_of_wall = HIDDEN;
    heights_of_wall[12] = 2.2;
    let wall = heights(3, 0.6, 3.4, &heights_of_wall);
    for (top, blocked) in [(2.7, true), (2.1, false)] {
        let gap = clearance(&rim, &wall.clone().into(), top, 1.);
        assert!(if blocked { gap < -0.02 } else { gap > 0.02 });
        let tool = builder::translated(&outline(wall.clone().into(), 1.), -Vector3::unit_z());
        let tool: Solid = builder::tsweep(&tool, Vector3::unit_z() * (1. + top));
        let solid = truck_shapeops::try_subtract(&block, &tool, 0.01).unwrap();
        let curved = |edge: Edge| matches!(edge.curve(), Curve::IntersectionCurve(_));
        assert!(solid.edge_iter().any(curved));
        for (size, motion) in placements() {
            let result = chamfer(&solid, &rim, 1., size, motion);
            if blocked {
                assert_rejected(result);
            } else {
                let result = result.unwrap().solid;
                common::assert_topology(&result, &[0]);
                assert!(result.is_geometric_consistent());
            }
        }
    }
}

/// A free-form ceiling with straight, level sides rises to a peak over one corner.
#[test]
fn a_peak_inside_a_free_form_ceiling_blocks_the_bevel() {
    let rim = flat_rim();
    let wall = Line(at(0.6, 3.2), at(3.4, 3.2));
    let (low, n) = (1.5, 13);
    let ceiling = |peak: f64| {
        let [xs, ys] = [(0.6, 3.4), (1., 3.2)].map(|(a, b)| heights(3, a, b, &vec![0.; n]));
        let poles = (0..n).map(|i| {
            let row = (0..n).map(|j| {
                let up = (2..=3).contains(&i) && (9..=10).contains(&j);
                let z = if up { low + peak } else { low };
                Point3::new(xs.control_point(i).x, ys.control_point(j).x, z)
            });
            row.collect()
        });
        let knots = (xs.knot_vec().clone(), ys.knot_vec().clone());
        BSplineSurface::new(knots, poles.collect())
    };
    for (peak, blocked) in [(2., true), (0.6, false)] {
        let surface = ceiling(peak);
        // Exact gap to the bevel, whose section lies `1 - depth` inside the nearly straight rim.
        let gap = |u: f64, v: f64| {
            let p = surface.subs(u, v);
            3.6 - p.y - (1. - (HEIGHT - p.z))
        };
        let grid = (0..=200).flat_map(|i| (0..=200).map(move |j| (i, j)));
        let gap = grid.fold(f64::INFINITY, |m, (i, j)| {
            m.min(gap(i as f64 / 200., j as f64 / 200.))
        });
        assert!(if blocked { gap < -0.1 } else { gap > 0.1 }, "{gap}");
        let solid = pocketed(&rim, wall.into(), low, Some(surface.into()));
        for (size, motion) in placements() {
            let result = chamfer(&solid, &rim, 1., size, motion);
            if blocked {
                assert_rejected(result);
            } else {
                common::assert_topology(&result.unwrap().solid, &[0]);
            }
        }
    }
}
