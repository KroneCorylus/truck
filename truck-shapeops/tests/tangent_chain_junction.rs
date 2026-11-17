mod common;

use std::f64::consts::PI;
use truck_modeling::*;

const TOL: f64 = 0.001;

#[test]
fn whole_notch_perimeter_fillet_includes_tangent_chain_junctions() {
    let input = Solid::extract(
        serde_json::from_str::<CompressedSolid>(include_str!("tangent-chain-notch.json")).unwrap(),
    )
    .unwrap();
    common::assert_solid(&input, 4000. - 45. * PI, &[0], TOL);
    let points: Vec<Point3> =
        serde_json::from_str(include_str!("tangent-chain-notch-selection.json")).unwrap();
    let ids: Vec<_> = points
        .into_iter()
        .map(|p| common::blend::edge_through(&input.boundaries()[0], p).id())
        .collect();
    assert_eq!(ids.len(), 7);
    let radius = 0.5;
    // Integrate the exact horizontal section: inset rectangle minus a circular segment.
    let section = |angle: f64| {
        let inset = radius * (1. - angle.cos());
        let bore = 3. + inset;
        let segment =
            bore * bore * (inset / bore).acos() - inset * (bore * bore - inset * inset).sqrt();
        ((20. - 2. * inset).powi(2) - segment) * radius * angle.cos()
    };
    let n = 4096;
    let step = PI / (2. * n as f64);
    let cap = (0..=n)
        .map(|i| {
            section(i as f64 * step)
                * if i == 0 || i == n {
                    1.
                } else if i % 2 == 0 {
                    2.
                } else {
                    4.
                }
        })
        .sum::<f64>()
        * step
        / 3.;
    let expected = (10. - radius) * (400. - 4.5 * PI) + cap;

    for ids in [ids.clone(), ids.into_iter().rev().collect()] {
        let output = truck_shapeops::fillet::try_fillet_solid_edges(&input, &ids, radius, TOL)
            .expect("whole notch junction")
            .solid;
        assert!(output.is_geometric_consistent());
        common::assert_solid(&output, expected, &[0], TOL);
    }
}
