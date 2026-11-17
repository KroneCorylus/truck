use std::{hint::black_box, time::Instant};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{self, BlendResult};

fn fixture(name: &str) -> (Solid, Vec<Point3>) {
    let text = match name {
        "junction" => include_str!("../../truck-shapeops/tests/chamfer-selection-junction.fixture"),
        "disconnected" => {
            include_str!("../../truck-shapeops/tests/chamfer-selection-disconnected.fixture")
        }
        _ => include_str!("../../truck-shapeops/tests/chamfer-selection-bore.fixture"),
    };
    let data: serde_json::Value = serde_json::from_str(text).unwrap();
    let input = Solid::extract(serde_json::from_value(data["solid"].clone()).unwrap()).unwrap();
    let points: Vec<[Point3; 3]> =
        serde_json::from_value(data["selected_start_mid_end"].clone()).unwrap();
    (input, points.into_iter().map(|p| p[1]).collect())
}

fn edge_at(solid: &Solid, p: Point3) -> Edge {
    solid
        .edge_iter()
        .find(|e| {
            let c = e.curve();
            let (a, b) = c.range_tuple();
            c.search_parameter(p, None, 100)
                .is_some_and(|t| t >= a && t <= b)
        })
        .unwrap()
}

fn distances(solid: &Solid, id: EdgeID, inset: f64, depth: f64) -> [f64; 2] {
    let first = solid
        .face_iter()
        .find(|f| f.edge_iter().any(|e| e.id() == id))
        .unwrap();
    if first.oriented_surface().normal(0., 0.).z.abs() > 0.9 {
        [inset, depth]
    } else {
        [depth, inset]
    }
}

fn wire_at(solid: &Solid, points: &[Point3]) -> Wire {
    let mut edges: Vec<_> = points.iter().map(|&p| edge_at(solid, p)).collect();
    let mut wire: Wire = vec![edges.remove(0)].into();
    while !edges.is_empty() {
        let front = wire.front_vertex().unwrap();
        let back = wire.back_vertex().unwrap();
        let i = edges
            .iter()
            .position(|e| {
                [e.front(), e.back()]
                    .iter()
                    .any(|p| *p == front || *p == back)
            })
            .unwrap();
        let e = edges.remove(i);
        if e.front() == back {
            wire.push_back(e);
        } else if e.back() == back {
            wire.push_back(e.inverse());
        } else if e.back() == front {
            wire.push_front(e);
        } else {
            wire.push_front(e.inverse());
        }
    }
    wire
}

fn along(solid: &Solid, points: &[Point3], inset: f64, depth: f64) -> Solid {
    let wire = wire_at(solid, points);
    let first = solid
        .face_iter()
        .find(|f| f.edge_iter().any(|e| e.id() == wire[0].id()))
        .unwrap();
    let original = first.edge_iter().find(|e| e.id() == wire[0].id()).unwrap();
    let mut d = distances(solid, wire[0].id(), inset, depth);
    if original.orientation() != wire[0].orientation() {
        d.reverse();
    }
    fillet::try_chamfer_solid_along_wire(solid, &wire, d[0], d[1], 0.001)
        .unwrap()
        .solid
}

fn main() {
    for (name, inset, depth) in [
        ("junction", 0.3, 0.3),
        ("junction", 0.2, 0.4),
        ("disconnected", 0.3, 0.3),
        ("disconnected", 0.2, 0.4),
        ("bore", 0.5, 0.5),
    ] {
        let (input, points) = fixture(name);
        let selected: Vec<_> = points
            .iter()
            .map(|&p| {
                let id = edge_at(&input, p).id();
                (id, distances(&input, id, inset, depth))
            })
            .collect();
        let mut times = Vec::new();
        let mut last = None;
        for _ in 0..23 {
            let start = Instant::now();
            let result = black_box(fillet::try_chamfer_solid_edges_with_distances(
                black_box(&input),
                black_box(&selected),
                &[],
                0.001,
            ));
            times.push(start.elapsed().as_secs_f64() * 1000.);
            last = Some(result);
        }
        times.drain(..2);
        times.sort_by(f64::total_cmp);
        match last.unwrap() {
            Err(e) => println!(
                "{name} ({inset},{depth}) median_ms={:.6} failure={e}",
                times[times.len() / 2]
            ),
            Ok(BlendResult { solid, .. }) => {
                let sequential = if name == "bore" {
                    let outer: Vec<_> = selected[..4].iter().map(|e| e.0).collect();
                    let outer = fillet::try_chamfer_solid_edges(&input, &outer, inset, 0.001)
                        .unwrap()
                        .solid;
                    along(&outer, &points[4..], inset, depth)
                } else {
                    let chain = along(&input, &points[..3], inset, depth);
                    let id = edge_at(&chain, points[3]).id();
                    let d = distances(&chain, id, inset, depth);
                    fillet::try_chamfer_solid_edge(&chain, id, d[0], d[1], 0.001)
                        .unwrap()
                        .solid
                };
                let volume = solid.triangulation(0.001).to_polygon().volume();
                let sequential = sequential.triangulation(0.001).to_polygon().volume();
                println!("{name} ({inset},{depth}) median_ms={:.6} mesh_volume={volume:.12} sequential_mesh_volume={sequential:.12} difference={:.12}", times[times.len()/2],volume-sequential);
            }
        }
    }
}
