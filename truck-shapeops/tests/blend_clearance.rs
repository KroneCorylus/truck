//! Fillets beside pockets, cavities and islands that share no vertex with the new round. The
//! round may cut into them, or take away or fill all of the space around them.
mod common;
use common::{blend::edge_through, fillet_removed_volume, modeling::sphere};
use std::f64::consts::PI;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_modeling::*;
use truck_shapeops::fillet::*;

type Outcome = std::result::Result<BlendResult, Diagnostic>;

const TOL: f64 = 1e-3;
const LENGTH: f64 = 4.;
const WIDTH: f64 = 3.6;
const HEIGHT: f64 = 3.;
const RADIUS: f64 = 1.5;

fn cuboid(min: [f64; 3], max: [f64; 3]) -> Solid {
    common::modeling::cuboid(min.into(), max.into())
}

fn volume(min: [f64; 3], max: [f64; 3]) -> f64 { (0..3).map(|i| max[i] - min[i]).product() }

/// `solid` with `voids` as further boundaries.
fn hollow(solid: &Solid, voids: impl IntoIterator<Item = Solid>) -> Solid {
    let mut boundaries = solid.boundaries().clone();
    for mut void in voids {
        void.not();
        boundaries.extend(void.into_boundaries());
    }
    Solid::new(boundaries)
}

fn placements() -> [(f64, Matrix4); 3] {
    let turn = Matrix4::from_axis_angle(Vector3::new(1., 2., -1.).normalize(), Rad(0.7));
    let motion = Matrix4::from_translation(Vector3::new(7., -5., 3.)) * turn;
    let one = Matrix4::identity();
    [(1., one), (30., one), (1., motion)]
}

/// Rounds the edge `y = WIDTH`, `z = HEIGHT` by `RADIUS` through every public fillet. Where two
/// edges fit, the upright edge at the origin is rounded too, by the radius returned.
fn every_fillet(solid: &Solid, placed: Matrix4, size: f64) -> Vec<(&'static str, f64, Outcome)> {
    let before = serde_json::to_value(solid.compress()).unwrap();
    let [rim, side] = [
        Point3::new(LENGTH / 2., WIDTH, HEIGHT),
        Point3::new(0., 0., HEIGHT / 3.),
    ]
    .map(|p| edge_through(&solid.boundaries()[0], placed.transform_point(p)));
    let (wire, rim, side) = (wire![rim.clone()], rim.id(), side.id());
    let (r, half) = (RADIUS * size, RADIUS * size / 2.);
    let mut history = Default::default();
    let mut sources = FilletSources::default();
    let results = vec![
        ("one", 0., try_fillet_solid_edges(solid, &[rim], r, TOL)),
        (
            "two",
            RADIUS,
            try_fillet_solid_edges(solid, &[rim, side], r, TOL),
        ),
        (
            "history",
            RADIUS,
            try_fillet_solid_edges_with_history(solid, &[side, rim], r, TOL, &mut history),
        ),
        (
            "sources",
            0.,
            try_fillet_solid_edges_with_sources(solid, &[rim], r, TOL, &mut sources),
        ),
        (
            "equal radii",
            RADIUS,
            try_fillet_solid_edges_with_radii(solid, &[(rim, r), (side, r)], TOL),
        ),
        (
            "radii",
            RADIUS / 2.,
            try_fillet_solid_edges_with_radii(solid, &[(rim, r), (side, half)], TOL),
        ),
        (
            "wire",
            0.,
            try_fillet_solid_along_wire(solid, &wire, r, TOL),
        ),
    ];
    assert_eq!(
        fillet_solid_edges(solid, &[rim], r, TOL).is_some(),
        results[0].2.is_ok()
    );
    assert_eq!(
        fillet_solid_along_wire(solid, &wire, r, TOL).is_some(),
        results[6].2.is_ok()
    );
    if results[1].2.is_ok() {
        assert!(history.values().any(|&edge| edge == rim));
        assert!(history.values().any(|&edge| edge == side));
        assert!(sources.edges.values().all(|&edge| edge == rim));
        assert_eq!(sources.edges.len(), 1);
    }
    assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    results
}

fn assert_refused(outcome: Outcome, name: &str) {
    let error = outcome.map(drop).expect_err(name);
    assert_eq!(error.code, Code::OutsideNeighbour, "{name}: {error}");
    assert_eq!(error.stage, "validate_clearance", "{name}");
}

fn check_every_fillet(solid: &Solid, removed: Option<f64>, genera: &[usize]) {
    for (size, motion) in placements() {
        let placed = motion * Matrix4::from_scale(size);
        let solid = builder::transformed(solid, placed);
        for (name, upright, outcome) in every_fillet(&solid, placed, size) {
            let Some(removed) = removed else {
                assert_refused(outcome, name);
                continue;
            };
            let result = outcome.unwrap_or_else(|error| panic!("{name}: {error}"));
            let expected = LENGTH * WIDTH * HEIGHT
                - removed
                - fillet_removed_volume(RADIUS, LENGTH)
                - fillet_removed_volume(upright, HEIGHT);
            let scale = size.powi(3);
            common::assert_solid(&result.solid, expected * scale, genera, TOL * size);
            assert_eq!(result.solid.boundaries().len(), genera.len());
        }
    }
}

fn block() -> Solid { cuboid([0.; 3], [LENGTH, WIDTH, HEIGHT]) }

/// How far the corner at `y`, `z` stays inside the round.
fn gap(y: f64, z: f64) -> f64 { RADIUS - f64::hypot(y - (WIDTH - RADIUS), z - (HEIGHT - RADIUS)) }

#[test]
fn no_fillet_cuts_into_a_cavity() {
    let (min, max) = ([1., 2., 2.], [3., 3.4, 2.9]);
    assert!(gap(max[1], max[2]) < 0. && gap(min[1], min[2]) > 0.);
    check_every_fillet(&hollow(&block(), [cuboid(min, max)]), None, &[]);
}

#[test]
fn no_fillet_cuts_into_a_pocket() {
    for (top, removed) in [(2.9, None), (2.2, Some(2. * 1.4 * 2.2))] {
        assert_eq!(gap(3.4, top) < 0., removed.is_none());
        let tool = cuboid([1., 2., -1.], [3., 3.4, top]);
        let solid = truck_shapeops::try_subtract(&block(), &tool, 0.01).unwrap();
        check_every_fillet(&solid, removed, &[0]);
    }
}

#[test]
fn no_fillet_leaves_a_cavity_outside_the_body() {
    let (min, max) = ([1., 3.3, 2.7], [3., 3.5, 2.9]);
    assert!(gap(min[1], min[2]) < 0.);
    check_every_fillet(&hollow(&block(), [cuboid(min, max)]), None, &[]);
    // Beside one that stays.
    let kept = cuboid([1., 1., 1.], [3., 2., 2.]);
    check_every_fillet(&hollow(&block(), [kept, cuboid(min, max)]), None, &[]);
}

#[test]
fn fillets_keep_cavities_beside_the_round() {
    let near = HEIGHT - RADIUS + f64::sqrt((RADIUS - 0.01).powi(2) - 1.3_f64.powi(2));
    assert!((gap(3.4, near) - 0.01).abs() < 1e-12);
    let hollows = [
        vec![([1., 2., 2.], [3., 3.4, near])],
        vec![
            ([1., 1., 0.5], [3., 2., 2.8]),
            ([1., 3., 0.5], [3., 3.5, 1.5]),
        ],
    ];
    for boxes in hollows {
        let removed = boxes.iter().map(|&(min, max)| volume(min, max)).sum();
        let genera = vec![0; boxes.len() + 1];
        let solid = hollow(&block(), boxes.into_iter().map(|(a, b)| cuboid(a, b)));
        check_every_fillet(&solid, Some(removed), &genera);
    }
}

/// A disk of radius 4 whose rim is rounded, and balls below the rim.
#[test]
fn a_rounded_rim_stays_clear_of_balls() {
    let disk = common::modeling::cylinder(Point3::origin(), Vector3::unit_z(), 4., HEIGHT);
    let at = |x: f64, z: f64| Point3::new(x * f64::cos(0.4), x * f64::sin(0.4), z);
    // The center of the tube is at (2.5, 1.5).
    for (x, z, ball, clear) in [
        (3.4, 2.4, 0.4, false),
        (3.75, 2.75, 0.2, false),
        (3.2, 2.2, 0.4, true),
        (3.4, 2.4, 0.2, true),
    ] {
        let reach = f64::hypot(x - 2.5, z - 1.5) + ball;
        assert_eq!(reach < RADIUS, clear);
        let solid = hollow(&disk, [sphere(at(x, z), ball)]);
        let rim: Wire = solid.boundaries()[0]
            .iter()
            .find(|f| f.vertex_iter().all(|v| v.point().z > HEIGHT - TOLERANCE))
            .unwrap()
            .boundaries()[0]
            .clone();
        let outcome = try_fillet_solid_along_wire(&solid, &rim, RADIUS, TOL);
        if !clear {
            assert_refused(outcome, "rim");
            continue;
        }
        // Pappus: the corner square less its quarter disk.
        let (square, quarter) = (RADIUS * RADIUS, PI * RADIUS * RADIUS / 4.);
        let removed = 2.
            * PI
            * (square * (4. - RADIUS / 2.) - quarter * (4. - RADIUS + 4. * RADIUS / (3. * PI)));
        let expected = common::cylinder_volume(4., HEIGHT) - removed - common::sphere_volume(ball);
        common::assert_solid(&outcome.unwrap().solid, expected, &[0, 0], TOL);
    }
}

/// Rounding a corner of a cavity fills it. An island there would end up inside the material.
#[test]
fn a_concave_fillet_does_not_bury_an_island() {
    let void = cuboid([1.; 3], [5.; 3]);
    let solid = hollow(&cuboid([0.; 3], [6.; 3]), [void]);
    for (corner, clear) in [(4.6, false), (4.4, false), (3.5, true)] {
        // The round reaches `RADIUS` around y = z = 3.5, and the bevel lies on y + z = 8.9.
        let ends = [corner, corner + 0.3];
        assert_eq!(
            ends.map(|c| f64::hypot(c - 3.5, c - 3.5) < RADIUS) == [true; 2],
            clear
        );
        assert_eq!(ends.map(|c| 2. * c < 8.9) == [true; 2], clear);
        let island = cuboid([2., corner, corner], [4., corner + 0.3, corner + 0.3]);
        let mut boundaries = solid.boundaries().clone();
        boundaries.extend(island.into_boundaries());
        let solid = Solid::new(boundaries);
        let edge = edge_through(&solid.boundaries()[1], Point3::new(3., 5., 5.)).id();
        let outcome = try_fillet_solid_edges(&solid, &[edge], RADIUS, TOL);
        let bevel = try_chamfer_solid_edges(&solid, &[edge], 1.1, TOL);
        if !clear {
            assert_refused(outcome, "fillet");
            assert_refused(bevel, "chamfer");
            continue;
        }
        let expected = 216. - 64. + 2. * 0.09;
        let filled = expected + fillet_removed_volume(RADIUS, 4.);
        common::assert_solid(&outcome.unwrap().solid, filled, &[0, 0, 0], TOL);
        let filled = expected + 0.5 * 1.1 * 1.1 * 4.;
        common::assert_solid(&bevel.unwrap().solid, filled, &[0, 0, 0], TOL);
    }
}

/// Gives an edge between two faces a curve with ends but no point halfway, where its leader
/// stands still.
fn break_edge(shell: &Shell, edge: &Edge) {
    let shares = |face: &&Face| face.edge_iter().any(|e| e.id() == edge.id());
    let sides: Vec<_> = shell.iter().filter(shares).map(|f| f.surface()).collect();
    let [first, second]: [Surface; 2] = sides.try_into().unwrap();
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    let [front, middle, back] = [a, (a + b) / 2., b].map(|t| curve.subs(t));
    let poles = vec![front, middle, middle, middle, back];
    let leader = BSplineCurve::new(KnotVec::uniform_knot(2, 3), poles);
    let broken = IntersectionCurve::new(first, second, leader);
    assert!(broken
        .try_parameter_division(broken.range_tuple(), TOL)
        .is_none());
    edge.set_curve(broken.into());
}

/// A round blind hole from below, whose upper rim cannot be sampled on some of its arcs.
#[test]
fn a_hole_without_a_sampled_rim_only_blocks_a_round_that_may_reach_it() {
    // The hole reaches y = 3.4, on a seam between its two halves.
    for (top, arcs, expected) in [
        (2.9, 0, Some((Code::OutsideNeighbour, "validate_clearance"))),
        // The other half is known to cross the round.
        (2.9, 1, Some((Code::OutsideNeighbour, "validate_clearance"))),
        (2.9, 2, Some((Code::ProjectionFailed, "sample_boundary"))),
        (2., 0, None),
        (2., 1, None),
        (2., 2, None),
    ] {
        assert_eq!(gap(3.4, top) < 0., expected.is_some());
        let start = Point3::new(2., 2.6, -1.);
        let tool = common::modeling::cylinder(start, Vector3::unit_z(), 0.8, 1. + top);
        let solid = truck_shapeops::try_subtract(&block(), &tool, 0.01).unwrap();
        let shell = &solid.boundaries()[0];
        let on_top = |v: &Vertex| (v.point().z - top).abs() < TOLERANCE;
        let ceiling = shell.iter().find(|f| f.vertex_iter().all(|v| on_top(&v)));
        let rim: Vec<_> = ceiling.unwrap().edge_iter().collect();
        assert_eq!(rim.len(), 2);
        rim[..arcs].iter().for_each(|edge| break_edge(shell, edge));
        for (name, _, outcome) in every_fillet(&solid, Matrix4::identity(), 1.) {
            match (expected, outcome) {
                (None, Ok(result)) => common::assert_topology(&result.solid, &[0]),
                (Some((code, stage)), Err(error)) => {
                    assert_eq!((error.code, error.stage), (code, stage), "{name}: {error}")
                }
                (_, outcome) => panic!("{name} at {top}, {arcs} arcs: {:?}", outcome.err()),
            }
        }
    }
}

const DISK: f64 = 4.;

/// The disk with a blind hole of radius `HOLE` bored `depth` into its wall at the height `z`, and
/// the volume of that hole.
fn bored(z: f64, depth: f64) -> (Solid, f64) {
    let disk = common::modeling::cylinder(Point3::origin(), Vector3::unit_z(), DISK, HEIGHT);
    // Away from the seams of the wall.
    let out = Vector3::new(f64::cos(0.7), f64::sin(0.7), 0.);
    let start = Point3::new(0., 0., z) + out * (DISK - depth);
    let tool = common::modeling::cylinder(start, out, HOLE, depth + 1.);
    let solid = truck_shapeops::try_subtract(&disk, &tool, 0.01).unwrap();
    let n = 2000;
    let strip = |i: usize| {
        let y = HOLE * (2. * (i as f64 + 0.5) / n as f64 - 1.);
        let height = 2. * f64::sqrt(HOLE * HOLE - y * y);
        height * (f64::sqrt(DISK * DISK - y * y) - (DISK - depth)) * 2. * HOLE / n as f64
    };
    (solid, (0..n).map(strip).sum())
}

const HOLE: f64 = 0.1;

/// Blends the upper rim of the disk by `size` through every public call that accepts it, with
/// the volume that this removes.
fn every_rim_blend(solid: &Solid, size: f64) -> Vec<(&'static str, f64, Outcome)> {
    let on_top = |f: &&Face| f.vertex_iter().all(|v| v.point().z > HEIGHT - TOLERANCE);
    let cap = solid.boundaries()[0].iter().find(on_top).unwrap();
    let rim = cap.boundaries()[0].clone();
    let ids: Vec<_> = rim.iter().map(|edge| edge.id()).collect();
    let radii: Vec<_> = ids.iter().map(|&id| (id, size)).collect();
    let angle = Rad(PI / 4.);
    let (triangle, quarter) = (size * size / 2., PI * size * size / 4.);
    let bevel = 2. * PI * triangle * (DISK - size / 3.);
    let round = 2.
        * PI
        * (size * size * (DISK - size / 2.) - quarter * (DISK - size + 4. * size / (3. * PI)));
    let mut sources = FilletSources::default();
    vec![
        (
            "fillet wire",
            round,
            try_fillet_solid_along_wire(solid, &rim, size, TOL),
        ),
        (
            "fillet edges",
            round,
            try_fillet_solid_edges(solid, &ids, size, TOL),
        ),
        (
            "fillet sources",
            round,
            try_fillet_solid_edges_with_sources(solid, &ids, size, TOL, &mut sources),
        ),
        (
            "fillet radii",
            round,
            try_fillet_solid_edges_with_radii(solid, &radii, TOL),
        ),
        (
            "bevel wire",
            bevel,
            try_chamfer_solid_along_wire(solid, &rim, size, size, TOL),
        ),
        (
            "bevel chord",
            bevel,
            try_chamfer_solid_along_wire_chord(solid, &rim, size, size, TOL),
        ),
        (
            "bevel angle",
            bevel,
            try_chamfer_solid_along_wire_angle(solid, &rim, cap.id(), size, angle, TOL),
        ),
    ]
}

/// The blend trims the wall below the mouth of the hole, whose floor may lie outside the new face
/// too, so that nothing crosses.
#[test]
fn no_blend_leaves_a_hole_of_a_curved_wall_outside_the_body() {
    let size = 1.4;
    for (z, depth) in [(2.7, 0.15), (2.7, 0.3), (2.3, 0.05)] {
        let (solid, _) = bored(z, depth);
        // The lowest and innermost point of the floor.
        let (r, low) = (DISK - depth, z - HOLE);
        assert!(r + low > DISK + HEIGHT - size, "outside the bevel");
        assert!(
            f64::hypot(r - (DISK - size), low - (HEIGHT - size)) > size,
            "and the round"
        );
        let before = serde_json::to_value(solid.compress()).unwrap();
        for (name, _, outcome) in every_rim_blend(&solid, size) {
            let error = outcome.map(drop).expect_err(name);
            assert_eq!(error.code, Code::OutsideNeighbour, "{name} at {z}: {error}");
        }
        assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    }
}

/// The contact runs through the mouth of the hole, or the hole reaches the new face from below.
#[test]
fn no_blend_cuts_through_a_hole_of_a_curved_wall() {
    for (z, depth) in [(1.6, 0.3), (1.65, 0.05), (2., 1.)] {
        for (name, _, outcome) in every_rim_blend(&bored(z, depth).0, 1.4) {
            let error = outcome.map(drop).expect_err(name);
            assert_eq!(error.code, Code::OutsideNeighbour, "{name} at {z}: {error}");
        }
    }
}

#[test]
fn blends_keep_holes_of_a_curved_wall_below_the_contact() {
    // The contact is at z = 1.6.
    for (z, depth) in [(1.48, 0.3), (1.48, 0.05), (1., 0.3), (0.4, 1.)] {
        let (solid, hole) = bored(z, depth);
        for (name, removed, outcome) in every_rim_blend(&solid, 1.4) {
            let result = outcome.unwrap_or_else(|error| panic!("{name} at {z}: {error}"));
            let expected = common::cylinder_volume(DISK, HEIGHT) - hole - removed;
            common::assert_solid(&result.solid, expected, &[0], TOL);
            assert!(result.solid.is_geometric_consistent());
        }
    }
}
