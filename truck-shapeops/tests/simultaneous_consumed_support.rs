//! Parallel blends selected together that meet exactly and remove the face between them.
mod common;

use std::f64::consts::PI;
use truck_base::diagnostics::Code;
use truck_modeling::*;
use truck_shapeops::fillet::*;

const TOL: f64 = 0.001;
const HEIGHT: f64 = 10.;

/// A right prism over a counterclockwise polygon.
fn prism(points: &[(f64, f64)]) -> Solid {
    let vertices: Vec<_> = points
        .iter()
        .map(|&(x, y)| builder::vertex(Point3::new(x, y, 0.)))
        .collect();
    let wire: Wire = (0..vertices.len())
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % vertices.len()]))
        .collect();
    let base = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&base, Vector3::unit_z() * HEIGHT)
}

fn rectangle(x: f64, y: f64) -> Vec<(f64, f64)> { vec![(0., 0.), (x, 0.), (x, y), (0., y)] }

fn edge(solid: &Solid, point: Point3) -> EdgeID {
    common::blend::edge_through(&solid.boundaries()[0], point).id()
}

fn normal(face: &Face, point: Point3) -> Vector3 {
    let surface = face.oriented_surface();
    let (u, v) = surface.search_parameter(point, None, 100).unwrap();
    surface.normal(u, v).normalize()
}

fn snapshot(solid: &Solid) -> String { serde_json::to_string(&solid.compress()).unwrap() }

/// Every input face outside `vanished` has one successor on the same plane and side, and the
/// blends are exactly the faces without a source.
fn assert_history(input: &Solid, result: &BlendResult, vanished: &[FaceID]) {
    let mut sources = 0;
    for old in input.face_iter() {
        let successors: Vec<_> = result
            .solid
            .face_iter()
            .filter(|f| f.id() == old.id())
            .chain(
                result
                    .modified_faces
                    .iter()
                    .filter(|(id, _)| *id == old.id())
                    .map(|(_, f)| f),
            )
            .collect();
        assert_eq!(successors.len(), usize::from(!vanished.contains(&old.id())));
        let point = old.vertex_iter().next().unwrap().point();
        for new in successors {
            assert!(result.solid.face_iter().any(|f| f.id() == new.id()));
            assert!(normal(new, point).near(&normal(old, point)));
            if let Surface::Plane(_) = old.surface() {
                assert!(new
                    .vertex_iter()
                    .all(|v| (v.point() - point).dot(normal(old, point)).abs() < TOLERANCE));
            }
            sources += 1;
        }
    }
    for face in &result.generated_faces {
        assert!(result.solid.face_iter().any(|f| f.id() == face.id()));
        assert!(!result
            .modified_faces
            .iter()
            .any(|(_, f)| f.id() == face.id()));
        assert!(!input.face_iter().any(|f| f.id() == face.id()));
    }
    let total: usize = result.solid.boundaries().iter().map(|s| s.len()).sum();
    assert_eq!(total, sources + result.generated_faces.len());
}

#[test]
fn two_rounds_selected_together_replace_the_face_between_them() {
    for (a, scale, moved) in [
        (5., 1., false),
        (4., 1., false),
        (6., 3., true),
        (5., 0.25, true),
    ] {
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(-3., 8., 9.))
                * Matrix4::from_axis_angle(Vector3::new(2., 1., 3.).normalize(), Rad(0.43))
                * Matrix4::from_scale(scale)
        } else {
            Matrix4::identity()
        };
        let mut input = builder::transformed(&prism(&rectangle(10., 10.)), transform);
        if moved {
            input = Solid::new(vec![input.boundaries()[0].iter().rev().cloned().collect()]);
        }
        let at = |x, y, z| transform.transform_point(Point3::new(x, y, z));
        let tol = TOL * scale;
        let b = 10. - a;
        let ids = [0., 10.].map(|y| edge(&input, at(0., y, 5.)));
        let strip = input
            .face_iter()
            .find(|f| ids.iter().all(|id| f.edge_iter().any(|e| e.id() == *id)))
            .unwrap();
        let before = snapshot(&input);
        let volume = |a, b| {
            (1000. - common::fillet_removed_volume(a, 10.) - common::fillet_removed_volume(b, 10.))
                * scale.powi(3)
        };
        let round = |a: f64, b: f64, reverse: bool| {
            let mut selected = [(ids[0], a * scale), (ids[1], b * scale)];
            if reverse {
                selected.reverse();
            }
            let result = try_fillet_solid_edges_with_radii(&input, &selected, tol);
            assert_eq!(before, snapshot(&input));
            result
        };
        let mut previous = None;
        for reverse in [false, true] {
            let result = round(a, b, reverse).unwrap_or_else(|e| panic!("{a} + {b}: {e}"));
            common::assert_counts(&result.solid, 10, 15, 7);
            common::assert_solid(&result.solid, volume(a, b), &[0], tol);
            common::blend::assert_step(&result.solid, volume(a, b), tol);
            assert!(result.solid.is_geometric_consistent());
            assert_history(&input, &result, &[strip.id()]);

            let [first, second] = result.generated_faces.as_slice() else {
                panic!("expected two rounds")
            };
            let shared: Vec<_> = first
                .edge_iter()
                .filter(|e| second.edge_iter().any(|other| other.id() == e.id()))
                .collect();
            let [seam] = shared.as_slice() else {
                panic!("the rounds must share one edge")
            };
            for z in [0., 10.] {
                let end = at(0., a, z);
                assert!([seam.front(), seam.back()]
                    .iter()
                    .any(|v| v.point().near(&end)));
                for face in [first, second] {
                    assert!(normal(face, end).near(&normal(strip, end)));
                }
            }
            for (y, radius) in [(0., a), (10., b)] {
                let (corner, axis) = (at(0., y, 0.), at(radius, a, 0.));
                let middle = axis + (corner - axis).normalize() * radius * scale;
                let ends = [at(0., a, 0.), at(radius, y, 0.)];
                let bounded = result.generated_faces.iter().filter(|face| {
                    face.edge_iter().any(|e| {
                        let curve = e.curve();
                        let (t0, t1) = curve.range_tuple();
                        ends.iter()
                            .all(|p| e.front().point().near(p) || e.back().point().near(p))
                            && curve.subs((t0 + t1) / 2.).near(&middle)
                    })
                });
                assert_eq!(bounded.count(), 1);
            }
            let compressed = snapshot(&result.solid);
            assert!(previous
                .replace(compressed.clone())
                .is_none_or(|p| p == compressed));

            let strip = round(a, b - 0.02, reverse).unwrap();
            common::assert_counts(&strip.solid, 12, 18, 8);
            common::assert_solid(&strip.solid, volume(a, b - 0.02), &[0], tol);
            assert_history(&input, &strip, &[]);
            for overlap in [1e-8, 0.01] {
                for (a, b) in [
                    (a + overlap, b),
                    (a, b + overlap),
                    (a + overlap, b + overlap),
                ] {
                    assert_eq!(
                        round(a, b, reverse).unwrap_err().code,
                        Code::OutsideNeighbour
                    );
                }
            }
        }
    }
}

#[test]
fn a_ring_of_parallel_rounds_can_consume_several_faces() {
    let triangle = vec![(0., 0.), (12., 0.), (0., 9.)];
    let ell = vec![
        (0., 0.),
        (10., 0.),
        (10., 4.),
        (4., 4.),
        (4., 10.),
        (0., 10.),
    ];
    // Profile, rounded corners, consumed sides, and the distinct vertices of one cap.
    let cases = [
        (rectangle(10., 10.), vec![(0, 5.), (1, 5.), (3, 5.)], 2, 5),
        (
            rectangle(10., 10.),
            vec![(0, 5.), (1, 5.), (2, 5.), (3, 5.)],
            4,
            4,
        ),
        (
            rectangle(10., 10.),
            vec![(0, 4.), (1, 6.), (2, 4.), (3, 6.)],
            4,
            4,
        ),
        (
            rectangle(20., 10.),
            vec![(0, 5.), (1, 5.), (2, 5.), (3, 5.)],
            2,
            6,
        ),
        (triangle, vec![(0, 3.), (1, 3.), (2, 3.)], 3, 3),
        (ell, vec![(1, 2.), (2, 2.), (3, 1.)], 1, 8),
    ];
    for (points, corners, consumed, vertices) in cases {
        let input = prism(&points);
        let before = snapshot(&input);
        let n = points.len();
        let turn = |i: usize| {
            let (p, q, r) = (points[(i + n - 1) % n], points[i], points[(i + 1) % n]);
            let (u, v) = ((q.0 - p.0, q.1 - p.1), (r.0 - q.0, r.1 - q.1));
            (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1)
        };
        let corner = |i: usize| edge(&input, Point3::new(points[i].0, points[i].1, 5.));
        let mut area = 0.;
        let mut vanished = Vec::new();
        for i in 0..n {
            let j = (i + 1) % n;
            let (p, q) = (points[i], points[j]);
            area += (p.0 * q.1 - p.1 * q.0) / 2.;
            let used: f64 = corners
                .iter()
                .filter(|(k, _)| [i, j].contains(k))
                .map(|&(k, radius)| radius * (turn(k).abs() / 2.).tan())
                .sum();
            if ((q.0 - p.0).hypot(q.1 - p.1) - used).abs() < 1e-9 {
                let wall = input.face_iter().find(|f| {
                    [corner(i), corner(j)]
                        .iter()
                        .all(|id| f.edge_iter().any(|e| e.id() == *id))
                });
                vanished.push(wall.unwrap().id());
            }
        }
        let mut selected = Vec::new();
        for &(i, radius) in &corners {
            let half = turn(i) / 2.;
            area -= radius * radius * (half.tan() - half);
            selected.push((corner(i), radius));
        }
        assert_eq!(vanished.len(), consumed);
        let mut previous = None;
        for _ in 0..corners.len() {
            selected.rotate_left(1);
            let result = try_fillet_solid_edges_with_radii(&input, &selected, TOL)
                .unwrap_or_else(|e| panic!("{points:?} {corners:?}: {e}"));
            let faces = n + 2 - consumed + corners.len();
            common::assert_counts(&result.solid, 2 * vertices, 3 * vertices, faces);
            common::assert_solid(&result.solid, area * HEIGHT, &[0], TOL);
            common::blend::assert_step(&result.solid, area * HEIGHT, TOL);
            assert!(result.solid.is_geometric_consistent());
            assert_eq!(result.generated_faces.len(), corners.len());
            assert_history(&input, &result, &vanished);
            let compressed = snapshot(&result.solid);
            assert!(previous
                .replace(compressed.clone())
                .is_none_or(|p| p == compressed));
        }
        for overlap in [1e-8, 0.01] {
            let larger: Vec<_> = selected.iter().map(|&(id, r)| (id, r + overlap)).collect();
            assert!(try_fillet_solid_edges_with_radii(&input, &larger, TOL).is_err());
        }
        assert_eq!(before, snapshot(&input));
    }
}

#[test]
fn consumed_faces_leave_holes_through_the_prism_intact() {
    let cube = prism(&rectangle(10., 10.));
    let mut bore = common::modeling::cylinder(Point3::new(6., 5., -1.), Vector3::unit_z(), 2., 12.);
    bore.not();
    let input = truck_shapeops::and(&cube, &bore, TOL).unwrap();
    let ids = [0., 10.].map(|y| edge(&input, Point3::new(0., y, 5.)));
    let strip = input
        .face_iter()
        .find(|f| ids.iter().all(|id| f.edge_iter().any(|e| e.id() == *id)))
        .unwrap();
    let result = try_fillet_solid_edges(&input, &ids, 5., TOL).unwrap();
    let volume = 1000. - 2. * common::fillet_removed_volume(5., 10.) - PI * 4. * 10.;
    common::assert_solid(&result.solid, volume, &[1], TOL);
    common::blend::assert_step(&result.solid, volume, TOL);
    assert_eq!(result.generated_faces.len(), 2);
    assert_history(&input, &result, &[strip.id()]);
}

#[test]
fn two_bevels_selected_together_replace_the_face_between_them() {
    let input = prism(&rectangle(10., 10.));
    let before = snapshot(&input);
    let ids = [0., 10.].map(|y| edge(&input, Point3::new(0., y, 5.)));
    let strip = input
        .face_iter()
        .find(|f| ids.iter().all(|id| f.edge_iter().any(|e| e.id() == *id)))
        .unwrap()
        .id();
    // Setbacks follow shell face order; `on` is measured on the consumed face.
    let distances = |id: EdgeID, on: f64, off: f64| {
        let first = input
            .face_iter()
            .find(|f| f.edge_iter().any(|e| e.id() == id))
            .unwrap();
        (
            id,
            if first.id() == strip {
                [on, off]
            } else {
                [off, on]
            },
        )
    };
    for (a, b, off) in [(5., 5., [5., 5.]), (4., 6., [4., 6.]), (4., 6., [2., 3.])] {
        let cut = |b: f64, reverse: bool| {
            let mut selected = [distances(ids[0], a, off[0]), distances(ids[1], b, off[1])];
            if reverse {
                selected.reverse();
            }
            try_chamfer_solid_edges_with_distances(&input, &selected, &[], TOL)
        };
        for reverse in [false, true] {
            let result = cut(b, reverse).unwrap_or_else(|e| panic!("{a} + {b}, {off:?}: {e}"));
            let volume = 1000. - 5. * (a * off[0] + b * off[1]);
            common::assert_counts(&result.solid, 10, 15, 7);
            common::assert_solid(&result.solid, volume, &[0], TOL);
            common::blend::assert_step(&result.solid, volume, TOL);
            assert_eq!(result.generated_faces.len(), 2);
            assert_history(&input, &result, &[strip]);
            for overlap in [1e-8, 0.01] {
                assert!(cut(b + overlap, reverse).is_err());
            }
        }
    }
    assert_eq!(before, snapshot(&input));
}

#[test]
fn exact_contact_does_not_admit_folded_selections() {
    let input = prism(&rectangle(10., 10.));
    let before = snapshot(&input);
    let id = |x, y| edge(&input, Point3::new(x, y, 5.));
    let [a, b, opposite] = [id(0., 0.), id(0., 10.), id(10., 10.)];
    for selected in [vec![a], vec![a, opposite], vec![a, b]] {
        assert!(try_fillet_solid_edges(&input, &selected, 10., TOL).is_err());
        assert!(try_chamfer_solid_edges(&input, &selected, 10., TOL).is_err());
    }
    assert_eq!(before, snapshot(&input));
}

#[test]
fn separate_cuts_can_cross_a_consumed_face_pair() {
    let input = prism(&rectangle(10., 10.));
    let selected = [((0., 0., 5.), 4.), ((0., 10., 5.), 6.), ((10., 5., 0.), 2.)]
        .map(|((x, y, z), d)| (edge(&input, Point3::new(x, y, z)), d));
    let rounded = try_fillet_solid_edges_with_radii(&input, &selected, TOL).unwrap();
    let volume = 1000. - common::fillet_removed_volume((16_f64 + 36. + 4.).sqrt(), 10.);
    let bevels = selected.map(|(id, d)| (id, [d; 2]));
    let bevelled = try_chamfer_solid_edges_with_distances(&input, &bevels, &[], TOL).unwrap();
    for (result, volume) in [(rounded, volume), (bevelled, 1000. - 5. * (16. + 36. + 4.))] {
        common::assert_counts(&result.solid, 12, 18, 8);
        common::assert_solid(&result.solid, volume, &[0], TOL);
        common::blend::assert_step(&result.solid, volume, TOL);
        assert_eq!(result.generated_faces.len(), 3);
    }
}

#[test]
fn rounds_crossing_a_consumed_face_pair_do_not_depend_on_face_order() {
    let input = prism(&rectangle(10., 10.));
    let before = snapshot(&input);
    // Edge midpoints relative to the centre. The first two rounds consume the top face.
    let pair = [[0., -5., 5.], [0., 5., 5.]];
    let cases = [
        (vec![[5., -5., 0.]], Some((1, [11, 17, 8]))),
        (vec![[5., -5., 0.], [-5., 5., 0.]], Some((2, [12, 19, 9]))),
        // This edge bounds the consumed face.
        (vec![[-5., 0., 5.]], None),
        // Both crossing rounds need the same support.
        (vec![[-5., 0., -5.], [-5., -5., 0.]], None),
    ];
    // Two perpendicular rounds share this volume at their miter.
    let overlap = 125. * (5. / 3. - PI / 2.);
    for (crossing, expected) in cases {
        for symmetry in 0..48 {
            let axes = [
                [0, 1, 2],
                [0, 2, 1],
                [1, 0, 2],
                [1, 2, 0],
                [2, 0, 1],
                [2, 1, 0],
            ];
            let selected: Vec<_> = pair
                .iter()
                .chain(&crossing)
                .map(|p: &[f64; 3]| {
                    let q = [0, 1, 2].map(|i| {
                        let sign = if symmetry >> i & 1 == 0 { 1. } else { -1. };
                        5. + sign * p[axes[symmetry / 8][i]]
                    });
                    edge(&input, Point3::from(q))
                })
                .collect();
            let result = try_fillet_solid_edges(&input, &selected, 5., TOL);
            let Some((miters, [vertices, edges, faces])) = expected else {
                assert_eq!(result.unwrap_err().code, Code::OutsideNeighbour);
                continue;
            };
            let result = result.unwrap_or_else(|e| panic!("{crossing:?} {symmetry}: {e}"));
            let volume = 1000. - selected.len() as f64 * common::fillet_removed_volume(5., 10.)
                + miters as f64 * overlap;
            common::assert_counts(&result.solid, vertices, edges, faces);
            common::assert_solid(&result.solid, volume, &[0], TOL);
            assert!(result.solid.is_geometric_consistent());
            let vanished: Vec<_> = input
                .face_iter()
                .filter(|f| {
                    selected[..2]
                        .iter()
                        .all(|id| f.edge_iter().any(|e| e.id() == *id))
                })
                .map(|f| f.id())
                .collect();
            assert_history(&input, &result, &vanished);
            if symmetry % 8 == 0 {
                common::blend::assert_step(&result.solid, volume, TOL);
            }
        }
    }
    assert_eq!(before, snapshot(&input));
}
