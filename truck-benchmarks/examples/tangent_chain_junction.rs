use std::{collections::HashSet, hint::black_box, time::Instant};
use truck_modeling::*;
use truck_shapeops::fillet::try_fillet_solid_edges;

fn main() {
    let input = Solid::extract(
        serde_json::from_str::<CompressedSolid>(include_str!(
            "../../truck-shapeops/tests/tangent-chain-notch.json"
        ))
        .unwrap(),
    )
    .unwrap();
    let points: Vec<Point3> = serde_json::from_str(include_str!(
        "../../truck-shapeops/tests/tangent-chain-notch-selection.json"
    ))
    .unwrap();
    let mut seen = HashSet::new();
    let edges: Vec<_> = input.edge_iter().filter(|e| seen.insert(e.id())).collect();
    let ids: Vec<_> = points
        .into_iter()
        .map(|p| {
            edges
                .iter()
                .find(|e| {
                    let c = e.curve();
                    let (a, b) = c.range_tuple();
                    c.search_parameter(p, None, 100)
                        .is_some_and(|t| a <= t && t <= b)
                })
                .unwrap()
                .id()
        })
        .collect();
    let mut samples = Vec::new();
    for i in 0..16 {
        let start = Instant::now();
        let output =
            try_fillet_solid_edges(black_box(&input), black_box(&ids), 0.5, 0.001).unwrap();
        let ms = start.elapsed().as_secs_f64() * 1000.;
        assert!(output.solid.is_geometric_consistent());
        black_box(output);
        if i > 0 {
            samples.push(ms);
        }
    }
    println!("samples_ms {samples:?}");
    samples.sort_by(f64::total_cmp);
    println!("median_ms {}", samples[samples.len() / 2]);
}
