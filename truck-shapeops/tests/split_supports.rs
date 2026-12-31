//! Rounds along supports that seams split into several faces of one surface.
//!
//! The ball meets the seams that leave one vertex of its guide at different stations. Expected
//! shapes come from the dimensions alone.
mod common;
use std::collections::HashSet;
use std::f64::consts::{PI, TAU};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{try_fillet_solid_along_wire, BlendResult};

const TOL: f64 = 1e-3;

/// Joins edges in any order and direction to a wire. It starts at an open end, if there is one.
fn chain(mut edges: Vec<Edge>) -> Wire {
    let uses = |v: &Vertex| {
        edges
            .iter()
            .filter(|e| e.front() == v || e.back() == v)
            .count()
    };
    let directed = edges.iter().flat_map(|e| [e.clone(), e.inverse()]);
    let open = directed.into_iter().find(|e| uses(e.front()) == 1);
    let start = open.unwrap_or_else(|| edges[0].clone());
    edges.retain(|e| e.id() != start.id());
    let mut wire = Wire::from(vec![start]);
    while !edges.is_empty() {
        let end = wire.back_vertex().unwrap().clone();
        let next = edges
            .iter()
            .position(|e| *e.front() == end || *e.back() == end);
        let edge = edges.remove(next.unwrap());
        let forward = *edge.front() == end;
        wire.push_back(if forward { edge } else { edge.inverse() });
    }
    wire
}

/// The distinct edges between one face that satisfies `a` and one that satisfies `b`.
fn edges_between(solid: &Solid, a: impl Fn(&Face) -> bool, b: impl Fn(&Face) -> bool) -> Wire {
    let of = |f: &dyn Fn(&Face) -> bool| -> Vec<Edge> {
        solid
            .face_iter()
            .filter(|face| f(face))
            .flat_map(|face| face.edge_iter())
            .collect()
    };
    let others: HashSet<_> = of(&b).iter().map(|e| e.id()).collect();
    chain(
        of(&a)
            .into_iter()
            .filter(|e| others.contains(&e.id()))
            .collect(),
    )
}

fn is_level(face: &Face, z: f64) -> bool {
    face.vertex_iter().all(|v| (v.point().z - z).abs() < 1e-8)
}

/// Every original face survives in its place, and each selected edge has one round.
fn assert_history(input: &Solid, wire: &Wire, result: &BlendResult) {
    assert_eq!(result.generated_faces.len(), wire.len());
    let faces: Vec<_> = result.solid.face_iter().map(|f| f.id()).collect();
    let kept = input.face_iter().map(|old| {
        let new = result.modified_faces.iter().find(|(id, _)| *id == old.id());
        new.map_or(old.id(), |(_, new)| new.id())
    });
    let generated = result.generated_faces.iter().map(|f| f.id());
    assert_eq!(kept.chain(generated).collect::<Vec<_>>(), faces);
    for (_, new) in &result.modified_faces {
        let old = input.face_iter().zip(result.solid.face_iter());
        let (old, _) = old
            .into_iter()
            .find(|(_, face)| face.id() == new.id())
            .unwrap();
        // A part of a face lies on its surface.
        for vertex in new.vertex_iter() {
            let surface = old.oriented_surface();
            let (u, v) = surface.search_parameter(vertex.point(), None, 100).unwrap();
            assert!(surface.subs(u, v).near(&vertex.point()));
        }
    }
}

/// Checks material, closure, STEP and that the ball centred on a curve at the distance `to_center`
/// touches every point of the rounds.
fn check(result: &BlendResult, volume: f64, radius: f64, to_center: impl Fn(Point3) -> f64) {
    assert!(result.solid.is_geometric_consistent());
    common::assert_solid(&result.solid, volume, &[0], TOL);
    common::blend::assert_step(&result.solid, volume, TOL);
    let rounds: Shell = result.generated_faces.clone().into();
    for face in rounds.triangulation(TOL).face_iter() {
        let mut mesh = face.surface().unwrap();
        mesh.remove_unused_attrs();
        for &p in mesh.positions() {
            let error = to_center(p) - radius;
            assert!(error.abs() < TOL, "{p:?} is {error:e} off the ball");
        }
    }
}

fn rotations(wire: &Wire) -> Vec<Wire> {
    let n = wire.len();
    let from = |k: usize| (0..n).map(|i| wire[(i + k) % n].clone()).collect::<Wire>();
    (0..n).map(from).chain([wire.inverse()]).collect()
}

#[cfg(feature = "step-test")]
mod imported {
    use super::*;
    use truck_shapeops::SplitClosedEdgesAndFaces;
    use truck_stepio::r#in::Table;

    /// OCCT's `blend/complex/G9`: a boss of radius 5 around x = 4.9 stands on the cap of a
    /// cylinder of radius 10 whose rim has a round of 3. The boss reaches across that round.
    const CENTER: f64 = 4.9;
    const BALL: f64 = 4.9;

    fn read() -> Solid {
        let text = include_str!("fixtures/split-supports/G9.input.p21");
        let table = Table::from_step(text).unwrap();
        let entity = table.manifold_solid_brep.values().next().unwrap();
        let (mut solid, skipped) = table.to_compressed_solid(entity).unwrap();
        assert!(skipped.is_empty(), "{skipped:?}");
        // Splits the boss and the round along slanted seams from one vertex of the foot.
        solid.split_closed_edges_and_faces(1e-5);
        let solid = solid.try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        );
        Solid::extract(solid.unwrap()).unwrap()
    }

    /// Height of the ball that rolls on the cap and its round, above a point `r` from the axis.
    fn height(r: f64) -> f64 {
        match r <= 7. {
            true => 20. + BALL,
            false => 17. + ((3. + BALL).powi(2) - (r - 7.).powi(2)).max(0.).sqrt(),
        }
    }

    fn center(angle: f64) -> Point3 {
        let reach = 5. + BALL;
        let (x, y) = (CENTER + reach * angle.cos(), reach * angle.sin());
        Point3::new(x, y, height(x.hypot(y)))
    }

    /// The least value of `f` near the best of `n` samples of a turn.
    fn least(n: usize, f: impl Fn(f64) -> f64) -> f64 {
        let step = TAU / n as f64;
        let best = (0..n)
            .map(|i| i as f64 * step)
            .min_by(|a, b| f(*a).total_cmp(&f(*b)));
        let (mut a, mut b) = (best.unwrap() - step, best.unwrap() + step);
        for _ in 0..40 {
            let (m, n) = (a + (b - a) * 0.382, a + (b - a) * 0.618);
            if f(m) < f(n) {
                b = n;
            } else {
                a = m;
            }
        }
        f((a + b) / 2.)
    }

    /// The space at the foot of the boss that no ball reaches, summed over columns around it.
    fn filled() -> f64 {
        let (turns, columns) = (240, 800);
        let mut sum = 0.;
        for i in 0..turns {
            let angle = PI * (i as f64 + 0.5) / turns as f64;
            let edge = (100. - (CENTER * angle.sin()).powi(2)).sqrt() - CENTER * angle.cos();
            let end = edge.min(5. + BALL);
            for j in 0..columns {
                // Finer towards the rim of the round, where the ground falls off steeply.
                let t = 1. - (j as f64 + 0.5) / columns as f64;
                let reach = end - (end - 5.) * t * t;
                let (x, y) = (CENTER + reach * angle.cos(), reach * angle.sin());
                let r = x.hypot(y);
                let lean = (r - 7.).max(0.) / 3.;
                let ground = if r <= 7. {
                    20.
                } else {
                    17. + 3. * (1. - lean * lean).sqrt()
                };
                // A ball resting on the ground here clears the boss.
                let scale = 1. + BALL * lean / r;
                if (x * scale - CENTER).hypot(y * scale) >= 5. + BALL {
                    continue;
                }
                let above = |a: f64| {
                    let c = center(angle + a);
                    let gap = BALL * BALL - (c.x - x).powi(2) - (c.y - y).powi(2);
                    if gap < 0. {
                        1e3 - gap
                    } else {
                        c.z - gap.sqrt()
                    }
                };
                let area = reach * (end - 5.) * 2. * t / columns as f64 * TAU / turns as f64;
                sum += (least(96, above) - ground) * area;
            }
        }
        sum
    }

    #[test]
    fn a_boss_across_a_round_keeps_its_ball_and_its_seams() {
        let solid = read();
        let boss = |face: &Face| match face.oriented_surface().elementary() {
            Some((Elementary::Cylinder { radius, .. }, _)) => (radius - 5.).abs() < 1e-6,
            _ => false,
        };
        let foot = edges_between(&solid, boss, |face| !boss(face) && !is_level(face, 30.));
        assert_eq!(foot.len(), 3);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        // The volume of the input: OCCT measures it on the exact solid.
        let volume = 6965.568126648207 + filled();
        assert!((volume - 7057.577).abs() < 0.005, "{volume}");
        for wire in rotations(&foot) {
            let result = try_fillet_solid_along_wire(&solid, &wire, BALL, TOL).unwrap();
            assert_history(&solid, &wire, &result);
            // Both halves of the boss still meet at two seams, and so do those of the round.
            for radius in [5., 3.] {
                let halves: Vec<HashSet<_>> = (result.solid.face_iter())
                    .take(solid.face_iter().count())
                    .filter(|face| match face.oriented_surface().elementary() {
                        Some((Elementary::Cylinder { radius: r, .. }, _)) => r.near(&radius),
                        Some((Elementary::Torus { minor: r, .. }, _)) => r.near(&radius),
                        _ => false,
                    })
                    .map(|face| face.edge_iter().map(|e| e.id()).collect())
                    .collect();
                let [a, b] = &halves[..] else {
                    panic!("{} parts", halves.len());
                };
                assert_eq!(a.intersection(b).count(), 2);
            }
            check(&result, volume, BALL, |p| {
                least(360, |angle| p.distance(center(angle)))
            });
        }
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}

const SECTORS: usize = 6;

fn on_circle(radius: f64, sector: f64, z: f64) -> Point3 {
    let angle = TAU * sector / SECTORS as f64;
    Point3::new(radius * angle.cos(), radius * angle.sin(), z)
}

/// A disc of radius 20 and height 5 with a boss of radius 5 and height 10 in its middle. The
/// seams of its top lead from the foot of the boss to the rim `skew` sectors further on.
fn boss_on_skewed_sectors(skew: usize) -> Solid {
    let n = SECTORS;
    let ring = |radius: f64, z: f64| -> (Vec<Vertex>, Vec<Edge>) {
        let at = |i: usize| builder::vertex(on_circle(radius, i as f64, z));
        let vertices: Vec<_> = (0..n).map(at).collect();
        let arc = |i: usize| {
            let middle = on_circle(radius, i as f64 + 0.5, z);
            builder::circle_arc(&vertices[i], &vertices[(i + 1) % n], middle)
        };
        let arcs = (0..n).map(arc).collect();
        (vertices, arcs)
    };
    let rings = [ring(20., 0.), ring(20., 5.), ring(5., 5.), ring(5., 15.)];
    let mut faces = Vec::new();
    for [below, above] in [[0, 1], [2, 3]] {
        let ((v, lower), (w, upper)) = (&rings[below], &rings[above]);
        let rise: Vec<_> = (0..n).map(|i| builder::line(&v[i], &w[i])).collect();
        for i in 0..n {
            let height = w[i].point() - v[i].point();
            let surface = ExtrudedCurve::by_extrusion(lower[i].oriented_curve(), height);
            let loops = [
                lower[i].clone(),
                rise[(i + 1) % n].clone(),
                upper[i].inverse(),
                rise[i].inverse(),
            ];
            let mut surface: Surface = surface.into();
            let (u, v) = surface
                .search_parameter(
                    on_circle(
                        if below == 0 { 20. } else { 5. },
                        i as f64 + 0.5,
                        v[i].point().z + 1.,
                    ),
                    None,
                    100,
                )
                .unwrap();
            if surface
                .normal(u, v)
                .dot(on_circle(1., i as f64 + 0.5, 0.).to_vec())
                < 0.
            {
                surface.invert();
            }
            faces.push(Face::new(vec![loops.into()], surface));
        }
    }
    let ((inner, foot), (outer, rim)) = (&rings[2], &rings[1]);
    let to = |i: usize| (i + skew) % n;
    let seams: Vec<_> = (0..n)
        .map(|i| builder::line(&inner[i], &outer[to(i)]))
        .collect();
    let plane = |z: f64| {
        Plane::new(
            Point3::new(0., 0., z),
            Point3::new(1., 0., z),
            Point3::new(0., 1., z),
        )
    };
    for i in 0..n {
        let loops = [
            foot[i].inverse(),
            seams[i].clone(),
            rim[to(i)].clone(),
            seams[(i + 1) % n].inverse(),
        ];
        faces.push(Face::new(vec![loops.into()], plane(5.).into()));
    }
    let bottom: Wire = rings[0].1.iter().rev().map(Edge::inverse).collect();
    faces.push(Face::new(vec![bottom], plane(0.).inverse().into()));
    faces.push(Face::new(
        vec![rings[3].1.clone().into()],
        plane(15.).into(),
    ));
    Solid::new(vec![faces.into()])
}

#[test]
fn a_ball_crosses_skewed_seams_of_a_flat_support() {
    let radius: f64 = 2.;
    // Pappus: the square of the radius less a quarter disc, turned around the axis of the boss.
    let moment = radius * radius * (5. + radius / 2.)
        - (PI / 4. * radius * radius * (5. + radius) - radius.powi(3) / 3.);
    let volume = PI * (400. * 5. + 25. * 10.) + TAU * moment;
    for skew in [0, 1] {
        let solid = boss_on_skewed_sectors(skew);
        common::assert_solid(&solid, PI * 2250., &[0], TOL);
        let wall =
            |face: &Face| face.vertex_iter().all(|v| v.point().z >= 5.) && !is_level(face, 5.);
        let foot = edges_between(&solid, |face| is_level(face, 5.), wall);
        assert_eq!(foot.len(), SECTORS);
        for wire in rotations(&foot) {
            let result = try_fillet_solid_along_wire(&solid, &wire, radius, TOL).unwrap();
            assert_history(&solid, &wire, &result);
            check(&result, volume, radius, |p| {
                (p.x.hypot(p.y) - 5. - radius).hypot(p.z - 5. - radius)
            });
        }
    }
}

/// A cylinder of radius 10 and height 20 whose cap is split along a chord of 120 degrees.
fn split_cap() -> Solid {
    let at = |i: usize| on_circle(10., 2. * i as f64, 0.);
    let [a, b] = [0, 1].map(|i| builder::vertex(at(i)));
    let base: Wire = [
        builder::circle_arc(&a, &b, on_circle(10., 1., 0.)),
        builder::circle_arc(&b, &a, on_circle(10., 4., 0.)),
    ]
    .into();
    let base: Face = builder::try_attach_plane(vec![base]).unwrap();
    let solid: Solid = builder::tsweep(&base, Vector3::unit_z() * 20.);
    let mut faces: Vec<Face> = solid.face_iter().cloned().collect();
    let cap = faces.iter().position(|face| is_level(face, 20.)).unwrap();
    let whole = faces.remove(cap);
    let arcs = whole.boundaries()[0].clone();
    let chord = builder::line(arcs[0].back(), arcs[0].front());
    for (arc, chord) in arcs.into_iter().zip([chord.clone(), chord.inverse()]) {
        let boundary = [arc, chord].into();
        faces.push(Face::new(vec![boundary], whole.oriented_surface()));
    }
    Solid::new(vec![faces.into()])
}

#[test]
fn a_seam_between_two_guide_vertices_keeps_its_middle() {
    let solid = split_cap();
    let rim = edges_between(
        &solid,
        |face| is_level(face, 20.),
        |face| !is_level(face, 20.),
    );
    assert_eq!(rim.len(), 2);
    for wire in rotations(&rim) {
        for radius in [0.5_f64, 4.] {
            let moment = radius * radius * (10. - radius / 2.)
                - (PI / 4. * radius * radius * (10. - radius) + radius.powi(3) / 3.);
            let result = try_fillet_solid_along_wire(&solid, &wire, radius, TOL).unwrap();
            assert_history(&solid, &wire, &result);
            check(&result, PI * 2000. - TAU * moment, radius, |p| {
                (p.x.hypot(p.y) - 10. + radius).hypot(p.z - 20. + radius)
            });
        }
        // The chord lies 5 from the axis, so nothing of it would be left of the cap.
        let before = serde_json::to_string(&solid.compress()).unwrap();
        for radius in [5., 6.] {
            let error = try_fillet_solid_along_wire(&solid, &wire, radius, TOL)
                .err()
                .unwrap();
            assert_eq!(error.code, Code::BlendConstructionFailed, "{error}");
        }
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}

/// A block with a half disc of radius 4 set apart on its top, against the middle of a long edge.
fn block_with_half_disc() -> Solid {
    let [v, w, a, b] = [(-10., 0.), (10., 0.), (-4., 0.), (4., 0.)]
        .map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let [c, d] = [10., -10.].map(|x| builder::vertex(Point3::new(x, 12., 0.)));
    let corners = [&v, &a, &b, &w, &c, &d, &v];
    let base: Wire = corners
        .windows(2)
        .map(|p| builder::line(p[0], p[1]))
        .collect();
    let base: Face = builder::try_attach_plane(vec![base]).unwrap();
    let solid: Solid = builder::tsweep(&base, Vector3::unit_z() * 8.);
    let mut faces: Vec<Face> = solid.face_iter().cloned().collect();
    let top = faces.iter().position(|face| is_level(face, 8.)).unwrap();
    let whole = faces.remove(top);
    let mut rest = whole.boundaries()[0].clone();
    let short = |e: &Edge| e.front().point().distance(e.back().point()).near(&8.);
    let middle = rest.iter().position(short).unwrap();
    let edge = rest[middle].clone();
    let arc = builder::circle_arc(edge.back(), edge.front(), Point3::new(0., 4., 8.));
    rest[middle] = arc.inverse();
    for boundary in [rest, [edge, arc].into()] {
        faces.push(Face::new(vec![boundary], whole.oriented_surface()));
    }
    Solid::new(vec![faces.into()])
}

#[test]
fn a_straight_contact_meets_one_curved_seam_twice() {
    let solid = block_with_half_disc();
    common::assert_solid(&solid, 1920., &[0], TOL);
    let front =
        |face: &Face| face.vertex_iter().all(|v| v.point().y.abs() < 1e-8) && !is_level(face, 8.);
    let edge = edges_between(&solid, |face| is_level(face, 8.), front);
    assert_eq!(edge.len(), 3);
    for wire in [edge.clone(), edge.inverse()] {
        for radius in [1., 3.5] {
            let result = try_fillet_solid_along_wire(&solid, &wire, radius, TOL).unwrap();
            assert_history(&solid, &wire, &result);
            let volume = 1920. - 20. * (1. - PI / 4.) * radius * radius;
            check(&result, volume, radius, |p| {
                (p.y - radius).hypot(p.z - 8. + radius)
            });
        }
        // The contact touches the arc or passes it, so the half disc is gone.
        for radius in [4., 5.] {
            let error = try_fillet_solid_along_wire(&solid, &wire, radius, TOL)
                .err()
                .unwrap();
            assert_eq!(error.code, Code::BlendConstructionFailed, "{error}");
        }
    }
}
