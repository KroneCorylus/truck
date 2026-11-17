mod common;
use std::{f64::consts::PI, time::Instant};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::try_chamfer_solid_edges_with_distances;

fn fixture(name: &str) -> (Solid, Vec<EdgeID>) {
    let text = match name {
        "junction" => include_str!("chamfer-selection-junction.fixture"),
        "disconnected" => include_str!("chamfer-selection-disconnected.fixture"),
        _ => include_str!("chamfer-selection-bore.fixture"),
    };
    let data: serde_json::Value = serde_json::from_str(text).unwrap();
    let input = Solid::extract(serde_json::from_value(data["solid"].clone()).unwrap()).unwrap();
    let points: Vec<[Point3; 3]> =
        serde_json::from_value(data["selected_start_mid_end"].clone()).unwrap();
    let ids = points
        .iter()
        .map(|p| common::blend::edge_through(&input.boundaries()[0], p[1]).id())
        .collect();
    (input, ids)
}

fn run(name: &str, inset: f64, depth: f64, expected: f64, genus: usize) {
    let (input, ids) = fixture(name);
    let before = serde_json::to_value(input.compress()).unwrap();
    let edges: Vec<_> = ids
        .iter()
        .map(|&id| {
            let first = input
                .face_iter()
                .find(|f| f.edge_iter().any(|e| e.id() == id))
                .unwrap();
            let cap = first.oriented_surface().normal(0., 0.).z.abs() > 0.9;
            (id, if cap { [inset, depth] } else { [depth, inset] })
        })
        .collect();
    for edges in [edges.clone(), edges.into_iter().rev().collect()] {
        let start = Instant::now();
        let result = try_chamfer_solid_edges_with_distances(&input, &edges, &[], 0.001);
        eprintln!(
            "{name} ({inset},{depth}): {:?}, {:?}",
            start.elapsed(),
            result.as_ref().err()
        );
        assert_eq!(before, serde_json::to_value(input.compress()).unwrap());
        let output = result.expect("whole selection chamfer").solid;
        assert!(output.is_geometric_consistent());
        common::assert_solid(&output, expected, &[genus], 0.001);
        eprintln!(
            "oracle={expected:.12} mesh={:.12}",
            output.triangulation(0.001).to_polygon().volume()
        );
    }
}

fn rounded(junction: bool, inset: f64, depth: f64) -> f64 {
    let loss = 1. - PI / 4.;
    // Integrate horizontal sections: (10-s)*(10-s) or (10-s)*(10-2s),
    // minus the rounded corner's missing square sector, loss*(1-s)^2.
    let (linear, quadratic) = if junction { (30., 2.) } else { (20., 1.) };
    let removed =
        depth * ((linear - 2. * loss) * inset / 2. - (quadratic - loss) * inset * inset / 3.);
    1000.
        - 10. * loss
        - removed
        - if junction {
            0.
        } else {
            10. * inset * depth / 2.
        }
}

#[test]
fn rounded_junction_equal() { run("junction", 0.3, 0.3, rounded(true, 0.3, 0.3), 0); }
#[test]
fn rounded_junction_unequal() { run("junction", 0.2, 0.4, rounded(true, 0.2, 0.4), 0); }
#[test]
fn rounded_disconnected_equal() { run("disconnected", 0.3, 0.3, rounded(false, 0.3, 0.3), 0); }
#[test]
fn rounded_disconnected_unequal() { run("disconnected", 0.2, 0.4, rounded(false, 0.2, 0.4), 0); }
#[test]
fn bore_and_outer_corners() {
    // Integrate (20-2s)^2 - pi*(3+s)^2 over the top half millimeter.
    let d = 0.5;
    let expected =
        10. * (400. - 9. * PI) + d * ((-80. - 6. * PI) * d / 2. + (4. - PI) * d * d / 3.);
    run("bore", d, d, expected, 1);
}

#[test]
fn shell_order_pairs_must_not_swap_physical_chain_setbacks() {
    let (input, ids) = fixture("junction");
    let before = serde_json::to_value(input.compress()).unwrap();
    let edges: Vec<_> = ids.into_iter().map(|id| (id, [0.2, 0.4])).collect();
    let diagnostic = try_chamfer_solid_edges_with_distances(&input, &edges, &[], 0.001)
        .expect_err("incompatible sections at an internal tangent vertex");
    assert_eq!(diagnostic.stage, "partial_tangent_domain");
    assert_eq!(before, serde_json::to_value(input.compress()).unwrap());
}
