//! Rounds on shells of three faces around one corner. The ball behind every point of a new face has
//! to touch both supports.

#[path = "common/shell_corner.rs"]
mod shell_corner;

use shell_corner::*;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

/// What the ball of a new round touches: two planes, or a plane and the round of edge 0.
#[derive(Clone, Copy, Debug)]
enum Rolls {
    Along(usize),
    RoundTheEnd,
}

impl Corner {
    /// How far the ball behind each point of `mesh` is from touching both of its supports.
    fn off_ball(&self, mesh: &PolygonMesh, rolls: Rolls, radii: [f64; 3]) -> f64 {
        let normal = |f: usize| {
            self.axis((f + 1) % 3)
                .cross(self.axis((f + 2) % 3))
                .normalize()
        };
        let radius = match rolls {
            Rolls::Along(i) => radii[i],
            Rolls::RoundTheEnd => radii[1],
        };
        let off_plane = |c: Point3, f: usize| (c.to_vec().dot(normal(f)).abs() - radius).abs();
        // The centres of the first round, inside the corner that the walls bound.
        let up = self.axis(0);
        let center = {
            let [a, b] = [normal(1), normal(2)];
            let (a, b) = (
                a * a.dot(self.axis(1)).signum(),
                b * b.dot(self.axis(2)).signum(),
            );
            (a + b) * radii[0] / (1. + a.dot(b))
        };
        let between = if self.reentrant {
            radii[0] + radius
        } else {
            radii[0] - radius
        };
        let off = |c: Point3| match rolls {
            Rolls::Along(i) => off_plane(c, (i + 1) % 3).max(off_plane(c, (i + 2) % 3)),
            Rolls::RoundTheEnd => {
                let gap = (c.to_vec() - center).cross(up).magnitude();
                off_plane(c, 0).max((gap - between).abs())
            }
        };
        let vertices = mesh.faces().triangle_iter().flatten();
        let vertices: Vec<_> = vertices
            .map(|v| (mesh.positions()[v.pos], mesh.normals()[v.nor.unwrap()]))
            .collect();
        // One side for all points of a face.
        let worst = |side: f64| {
            vertices
                .iter()
                .map(|&(p, n)| off(p + n * (side * radius)))
                .fold(0., f64::max)
        };
        worst(1.).min(worst(-1.))
    }
}

fn rounds(edges: &[Edge; 3], radii: [f64; 3]) -> Vec<(Edge, f64)> {
    let chosen = (0..3).filter(|&i| radii[i] > 0.);
    chosen.map(|i| (edges[i].clone(), radii[i])).collect()
}

/// Areas of the three faces and of the round between two others, for rounds on a square corner.
fn rounded_areas(radii: [f64; 3], reentrant: bool) -> Vec<Option<f64>> {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    let (l, rest) = (LENGTH, 1. - FRAC_PI_4);
    let chosen: Vec<_> = (0..3).filter(|&i| radii[i] > 0.).collect();
    if let &[j, k] = &chosen[..] {
        let floor = match reentrant {
            true => 4. * l * l - (l + radii[j]) * (l + radii[k]),
            false => (l - radii[j]) * (l - radii[k]),
        };
        // The wall of each edge is the face opposite to the other one.
        let (deep, shallow) = if radii[j] > radii[k] { (j, k) } else { (k, j) };
        let (r, low) = (radii[deep], radii[shallow]);
        let height = |x: f64| r - (r * r - (r - x).powi(2)).sqrt();
        let end = r - (r * r - (r - low).powi(2)).sqrt();
        let wrapped = integrate(0., end, |x| height(x) - low);
        let mut areas = vec![None; 5];
        areas[3 - j - k] = Some(floor);
        areas[shallow] = Some(l * (l - r));
        areas[deep] = Some(l * (l - low) + if reentrant { wrapped } else { -wrapped });
        return areas;
    }
    let [first, r, _] = radii;
    let (floor, joint) = if reentrant {
        let round = first + r;
        let floor = 4. * l * l - (l + r).powi(2) + rest * round * round;
        (floor, FRAC_PI_2 * r * (round * FRAC_PI_2 - r))
    } else {
        let round = first - r;
        let floor = (l - r).powi(2) - rest * round * round;
        (floor, FRAC_PI_2 * r * (round * FRAC_PI_2 + r))
    };
    let wall = (l - first) * (l - r);
    let round = |r: f64, length: f64| Some(FRAC_PI_2 * r * length);
    vec![
        Some(floor),
        Some(wall),
        Some(wall),
        round(first, l - r),
        round(r, l - first),
        round(r, l - first),
        Some(joint),
    ]
}

/// Whether the new faces of `result` are the surfaces of balls with these `radii`.
fn compare_rounds(
    corner: Corner,
    result: &Shell,
    radii: [f64; 3],
) -> std::result::Result<(), String> {
    let chosen: Vec<_> = (0..3).filter(|&i| radii[i] > 0.).collect();
    let faces = if chosen.len() == 3 {
        7
    } else {
        3 + chosen.len()
    };
    if result.len() != faces || !is_manifold(result) {
        return Err(format!("{} faces, or no manifold", result.len()));
    }
    // Only the areas need a fine mesh.
    let meshes = result.triangulation(if corner.axes == SQUARE { 1e-4 } else { 1e-3 });
    for (f, face) in meshes.iter().enumerate() {
        let mesh = face.surface().unwrap();
        if f >= 3 {
            let (rolls, limit) = match chosen.get(f - 3) {
                Some(i) => (Rolls::Along(i), 1e-9),
                None => (Rolls::RoundTheEnd, 0.5 * TOL),
            };
            let off = corner.off_ball(&mesh, rolls, radii);
            if off > limit {
                return Err(format!("{rolls:?} is off by {off}"));
            }
        }
        if corner.axes == SQUARE {
            let measured = size(&facets(mesh));
            let expected = rounded_areas(radii, corner.reentrant)[f];
            if let Some(expected) = expected.filter(|area| (area - measured).abs() > 2e-4) {
                return Err(format!("face {f}: {measured}, not {expected}"));
            }
        }
    }
    Ok(())
}

/// The rounds on the corner and its inverse, with the edges given in both directions and orders.
fn check_rounds(corner: Corner, radii: [f64; 3]) {
    let (shell, edges) = corner.build();
    let inverse: Shell = shell.face_iter().map(Face::inverse).collect();
    for shell in [shell, inverse] {
        for reversed in [false, true] {
            let mut request = rounds(&edges, radii);
            if reversed {
                request = request
                    .into_iter()
                    .rev()
                    .map(|(e, r)| (e.inverse(), r))
                    .collect();
            }
            let name = format!("{corner:?} {radii:?} {reversed}");
            let result = try_fillet_shell_edges(&shell, &request, TOL);
            let mut result = result.unwrap_or_else(|e| panic!("{name}: {e}"));
            if reversed {
                result[3..3 + request.len()].reverse();
            }
            compare_rounds(corner, &result, radii).unwrap_or_else(|e| panic!("{name}: {e}"));
        }
    }
    let (shell, edges) = corner.build();
    let result = try_fillet_shell_edges(&shell, &rounds(&edges, radii), TOL).unwrap();
    for i in (0..3).filter(|&i| radii[i] > 0.) {
        let mut wrong = radii;
        wrong[i] *= 1.001;
        assert!(
            compare_rounds(corner, &result, wrong).is_err(),
            "{corner:?} {radii:?} {i}"
        );
    }
}

#[test]
fn a_ball_rolls_round_the_end_of_the_first_round() {
    for corner in corners(false) {
        for radii in [[0.4, 0.2, 0.2], [0.5, 0.1, 0.1]] {
            check_rounds(corner, radii);
        }
    }
    for corner in corners(true) {
        for radii in [[0.4, 0.2, 0.2], [0.2, 0.3, 0.3], [0.2; 3]] {
            check_rounds(corner, radii);
        }
    }
}

#[test]
fn two_rounds_meet_in_a_crease() {
    for corner in corners(false) {
        for radii in [
            [0., 0.3, 0.3],
            [0., 0.3, 0.2],
            [0.1, 0., 0.4],
            [0.25, 0.3, 0.],
        ] {
            check_rounds(corner, radii);
        }
    }
    for corner in corners(true).into_iter().filter(|corner| !corner.splines) {
        check_rounds(corner, [0., 0.3, 0.3]);
    }
}

/// The round of the first edge ends those of the second and third. The second one in turn ends
/// those of the last two.
#[test]
fn rounds_follow_each_other_from_corner_to_corner() {
    let l = LENGTH;
    let shell = open_box();
    let edge = |ends: [[f64; 3]; 2], radius| (edge_between(&shell, ends), radius);
    let mut request = vec![
        edge([[0., 0., 0.], [0., 0., l]], 0.4),
        edge([[0., 0., l], [l, 0., l]], 0.3),
        edge([[0., 0., l], [0., l, l]], 0.3),
        edge([[l, 0., 0.], [l, 0., l]], 0.2),
        edge([[l, 0., l], [l, l, l]], 0.2),
    ];
    let rest = 1. - std::f64::consts::FRAC_PI_4;
    let faces = [
        (l - 0.5) * (l - 0.3) - rest * 0.01,
        (l - 0.6) * (l - 0.3),
        (l - 0.2).powi(2) - rest * 0.01,
        l * l - rest * (0.09 + 0.04),
        (l - 0.4) * (l - 0.3),
    ];
    for _ in 0..2 {
        let result = try_fillet_shell_edges(&shell, &request, TOL).unwrap();
        assert_eq!(result.len(), 12);
        assert!(is_manifold(&result));
        for (area, expected) in face_areas(&result).iter().zip(faces) {
            assert!((area - expected).abs() < 5e-5, "{area}, not {expected}");
        }
        request.reverse();
    }
}

#[test]
fn unsupported_rounds_are_refused() {
    let refusal = |corner: Corner, radii: [f64; 3]| {
        let (shell, edges) = corner.build();
        let error = try_fillet_shell_edges(&shell, &rounds(&edges, radii), TOL).unwrap_err();
        assert_eq!(error.operation, "fillet_shell_edges");
        (error.code, error.stage)
    };
    let [inside, around] = [false, true].map(|reentrant| corners(reentrant)[0]);
    let select = (Code::UnsupportedGeometry, "select_corner");
    // No round comes first, or no single ball follows it.
    assert_eq!(refusal(inside, [0.2; 3]), select);
    assert_eq!(refusal(inside, [0.2, 0.3, 0.3]), select);
    assert_eq!(refusal(inside, [0.4, 0.3, 0.2]), select);
    assert_eq!(refusal(around, [0.4, 0.3, 0.2]), select);
    let opposite = (Code::UnsupportedGeometry, "validate_corner");
    assert_eq!(refusal(around, [0.2, 0.2, 0.]), opposite);
    let (shell, edges) = inside.build();
    let stage = |request: &[(Edge, f64)]| {
        let error = try_fillet_shell_edges(&shell, request, TOL).unwrap_err();
        (error.code, error.stage)
    };
    assert_eq!(stage(&[]), (Code::EmptySelection, "validate_input"));
    let twice = [(edges[0].clone(), 0.1), (edges[0].inverse(), 0.1)];
    assert_eq!(stage(&twice), (Code::DuplicateSelection, "validate_input"));
    for radius in [0., -1., f64::NAN] {
        let radius = [(edges[0].clone(), radius)];
        assert_eq!(stage(&radius), (Code::InvalidParameter, "validate_input"));
    }
}

/// The contact of the second round misses the end of the first one, which is no curve beyond its
/// ends.
#[test]
fn a_round_past_the_end_of_another_is_diagnosed() {
    let corner = Corner {
        axes: OBLIQUE,
        reentrant: true,
        splines: false,
    };
    let (shell, edges) = corner.build();
    let first = try_fillet_shell_along_wire(&shell, &wire![edges[1].clone()], 0.3, TOL).unwrap();
    let second = first[0].edge_iter().find(|e| {
        let far = corner.point(place(&[(2, LENGTH)]));
        first[1].edge_iter().any(|other| other.id() == e.id())
            && (e.front().point().near(&far) || e.back().point().near(&far))
    });
    let error = try_fillet_shell_along_wire(&first, &wire![second.unwrap()], 0.2, TOL).unwrap_err();
    assert_eq!(error.code, Code::BlendConstructionFailed);
}

/// Two edges in one line are one wire, and no corner.
#[test]
fn edges_that_run_on_are_refused() {
    let line = |points: &[(f64, f64, f64)]| -> Vec<Vertex> {
        points
            .iter()
            .map(|&(x, y, z)| builder::vertex(Point3::new(x, y, z)))
            .collect()
    };
    let fold = line(&[(0., 0., 0.), (0., 0., 1.), (0., 0., 2.)]);
    let [low, high] = [0, 1].map(|i| builder::line(&fold[i], &fold[i + 1]));
    let wall = |x: f64, y: f64, fold: [Edge; 2]| {
        let far = line(&[(x, y, 0.), (x, y, 2.)]);
        let (start, end) = (fold[0].front().clone(), fold[1].back().clone());
        let (first, last) = if start.point().z < 1. { (0, 1) } else { (1, 0) };
        let [a, b] = fold;
        let around = [
            builder::line(&end, &far[last]),
            builder::line(&far[last], &far[first]),
            builder::line(&far[first], &start),
        ];
        builder::try_attach_plane(&[[a, b].into_iter().chain(around).collect::<Wire>()]).unwrap()
    };
    let walls = [
        wall(2., 0., [low.clone(), high.clone()]),
        wall(0., 2., [high.inverse(), low.inverse()]),
    ];
    let shell = Shell::from(walls.to_vec());
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    let wire = wire![low.clone(), high.clone()];
    try_chamfer_shell_along_wire(&shell, &wire, ChamferSize::Chords(0.3, 0.3), TOL).unwrap();
    try_fillet_shell_along_wire(&shell, &wire, 0.3, TOL).unwrap();
    let size = ChamferSize::Chords(0.3, 0.3);
    let chamfer =
        try_chamfer_shell_edges(&shell, &[(low.clone(), size), (high.clone(), size)], TOL);
    let round = try_fillet_shell_edges(&shell, &[(low, 0.3), (high, 0.3)], TOL);
    for error in [chamfer.unwrap_err(), round.unwrap_err()] {
        assert_eq!(
            (error.code, error.stage),
            (Code::UnsupportedTopology, "validate_corner")
        );
    }
}

/// Curves without a point at some parameters are refused or not needed, but never a panic.
#[test]
fn edges_without_a_point_are_diagnosed() {
    for reentrant in [false, true] {
        let corner = corners(reentrant)[0];
        let gaps = (0..20).map(|k| [k, k + 1].map(|k| k as f64 / 20.));
        let points = [0., 1. / 64., 0.5, 63. / 64., 1.].map(|t| [t; 2]);
        for gap in gaps.chain(points) {
            let count = corner.build().0.edge_iter().count();
            for n in 0..count {
                let (shell, edges) = corner.build();
                let broken = shell.edge_iter().nth(n).unwrap();
                break_edge(&broken, gap);
                for chosen in [vec![0, 1, 2], vec![1, 2], vec![0]] {
                    let mut radii = [0.; 3];
                    chosen.iter().for_each(|&i| radii[i] = [0.4, 0.2, 0.2][i]);
                    let request = rounds(&edges, radii);
                    let chamfers: Vec<_> = request
                        .iter()
                        .map(|(edge, d)| (edge.clone(), ChamferSize::Chords(*d, *d)))
                        .collect();
                    let results = [
                        try_chamfer_shell_edges(&shell, &chamfers, TOL),
                        try_fillet_shell_edges(&shell, &request, TOL),
                    ];
                    for result in results {
                        match result {
                            Ok(result) => assert!(result.len() > 3),
                            Err(error) => {
                                let expected = [
                                    Code::ProjectionFailed,
                                    Code::BlendConstructionFailed,
                                    Code::OutsideNeighbour,
                                ];
                                assert!(
                                    expected.contains(&error.code),
                                    "{gap:?} {n} {chosen:?}: {error}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
