mod common;
use std::{collections::HashSet, f64::consts::PI};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{
    try_chamfer_solid_along_wire, try_chamfer_solid_edges_with_distances,
};

fn captured(notch: bool) -> (Solid, Vec<(EdgeID, [f64; 2])>) {
    let text = if notch {
        include_str!("workflow-notch-both.fixture")
    } else {
        include_str!("box-top-junction-unequal.fixture")
    };
    let data: serde_json::Value = serde_json::from_str(text).unwrap();
    let solid = Solid::extract(serde_json::from_value(data["solid"].clone()).unwrap()).unwrap();
    if notch {
        let mut seen = HashSet::new();
        let selected: Vec<_> = solid
            .edge_iter()
            .filter(|e| {
                (e.front().point().z - 10.).abs() < 1e-9
                    && (e.back().point().z - 10.).abs() < 1e-9
                    && seen.insert(e.id())
            })
            .map(|e| (e.id(), [0.5; 2]))
            .collect();
        assert_eq!(selected.len(), data["edges"].as_array().unwrap().len());
        return (solid, selected);
    }
    let selected = data["edges"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| {
            let p = &e["point"];
            let p: Point3 = serde_json::from_value(p.clone()).unwrap();
            let edge = common::blend::edge_through(&solid.boundaries()[0], p);
            let d = serde_json::from_value(e["distances"].clone()).unwrap();
            (edge.id(), d)
        })
        .collect();
    (solid, selected)
}

fn volume(notch: bool) -> f64 {
    // Horizontal sections, integrated independently of the B-rep construction.
    // Simpson integration is exact for the box's piecewise quadratic sections.
    let section = |u: f64| {
        if notch {
            let s = (0.5 - u).max(0.);
            let r = 3. + s;
            (20. - 2. * s).powi(2) - r * r * (s / r).acos() + s * (r * r - s * s).sqrt()
        } else {
            let s = (0.2 - 0.5 * u).max(0.);
            let t = (0.4 - 2. * u).max(0.);
            (10. - s) * (10. - s - t) - (1. - PI / 4.) * (1. - s).powi(2)
        }
    };
    let depth = if notch { 0.5 } else { 0.4 };
    let n = 10000;
    let h = depth / n as f64;
    let integral = (0..=n)
        .map(|i| {
            let w = if i == 0 || i == n {
                1.
            } else if i % 2 == 0 {
                2.
            } else {
                4.
            };
            w * section(i as f64 * h)
        })
        .sum::<f64>()
        * h
        / 3.;
    section(depth) * (10. - depth) + integral
}

fn sequential(input: &Solid, selected: &[(EdgeID, [f64; 2])], notch: bool) -> Solid {
    let cap = input
        .face_iter()
        .find(|f| {
            selected
                .iter()
                .all(|(id, _)| f.edge_iter().any(|e| e.id() == *id))
        })
        .unwrap();
    let mut curved = Vec::new();
    let mut lines = Vec::new();
    for e in cap
        .edge_iter()
        .filter(|e| selected.iter().any(|(id, _)| *id == e.id()))
    {
        let p = e.curve().subs(e.curve().range_tuple().0);
        if if notch {
            matches!(e.curve(), Curve::Conic(_))
        } else {
            p.y < 9. || e.back().point().y < 9.
        } {
            curved.push(e);
        } else {
            lines.push(e);
        }
    }
    let mut wire = Wire::from(vec![curved.remove(0)]);
    while !curved.is_empty() {
        let i = curved
            .iter()
            .position(|e| {
                e.front() == wire.back_vertex().unwrap() || e.back() == wire.front_vertex().unwrap()
            })
            .unwrap();
        let e = curved.remove(i);
        if e.front() == wire.back_vertex().unwrap() {
            wire.push_back(e);
        } else {
            wire.push_front(e);
        }
    }
    let edge = &wire[0];
    let first = input.edge_iter().find(|e| e.id() == edge.id()).unwrap();
    let mut d = selected.iter().find(|(id, _)| *id == edge.id()).unwrap().1;
    if first.orientation() != edge.orientation() {
        d.reverse();
    }
    let partial = try_chamfer_solid_along_wire(input, &wire, d[0], d[1], 0.001)
        .unwrap()
        .solid;
    let remaining: Vec<_> = lines
        .iter()
        .map(|edge| {
            let curve = edge.curve();
            let (a, b) = curve.range_tuple();
            let residual =
                common::blend::edge_through(&partial.boundaries()[0], curve.subs((a + b) / 2.));
            (
                residual.id(),
                selected.iter().find(|(id, _)| *id == edge.id()).unwrap().1,
            )
        })
        .collect();
    try_chamfer_solid_edges_with_distances(&partial, &remaining, &[], 0.001)
        .unwrap()
        .solid
}

fn contacts(input: &Solid, output: &Solid, selected: &[(EdgeID, [f64; 2])]) {
    let cap = input
        .face_iter()
        .find(|f| {
            selected
                .iter()
                .all(|(id, _)| f.edge_iter().any(|e| e.id() == *id))
        })
        .unwrap();
    let normal = cap.oriented_surface().normal(0., 0.).normalize();
    for &(id, d) in selected {
        let edge = cap.edge_iter().find(|e| e.id() == id).unwrap();
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        let p = curve.subs((a + b) / 2.);
        let inward = normal.cross(curve.der((a + b) / 2.).normalize());
        let faces: Vec<_> = input
            .face_iter()
            .enumerate()
            .filter(|(_, f)| f.edge_iter().any(|e| e.id() == id))
            .collect();
        for (side, &(index, source)) in faces.iter().enumerate() {
            let contact = if source.id() == cap.id() {
                p + inward * d[side]
            } else {
                p - normal * d[side]
            };
            assert!(
                output.boundaries()[0][index].edge_iter().any(|e| {
                    let c = e.curve();
                    let (a, b) = c.range_tuple();
                    c.search_parameter(contact, None, 100)
                        .is_some_and(|t| t >= a - 1e-8 && t <= b + 1e-8)
                }),
                "distance {} lost on original face {index}",
                d[side]
            );
        }
    }
}

fn check(notch: bool) {
    let (input, selected) = captured(notch);
    let before = serde_json::to_value(input.compress()).unwrap();
    let sequential = sequential(&input, &selected, notch);
    let counts = |s: &Solid| {
        (
            s.face_iter().count(),
            s.edge_iter().map(|e| e.id()).collect::<HashSet<_>>().len(),
        )
    };
    common::assert_solid(&sequential, volume(notch), &[0], 0.0001);
    for transformed in [false, true] {
        let scale = if transformed { 0.2 } else { 1. };
        let transform = if transformed {
            Matrix4::from_translation(Vector3::new(2., -3., 4.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7))
                * Matrix4::from_scale(scale)
        } else {
            Matrix4::identity()
        };
        let mut source = builder::transformed(&input, transform);
        let pairs: Vec<_> = selected
            .iter()
            .map(|&(id, d)| {
                let e = input.edge_iter().find(|e| e.id() == id).unwrap();
                let c = e.curve();
                let (a, b) = c.range_tuple();
                let p = transform.transform_point(c.subs((a + b) / 2.));
                let id = common::blend::edge_through(&source.boundaries()[0], p).id();
                (
                    id,
                    if transformed {
                        [d[1] * scale, d[0] * scale]
                    } else {
                        d.map(|d| d * scale)
                    },
                )
            })
            .collect();
        if transformed {
            source = Solid::new(vec![source.boundaries()[0].iter().rev().cloned().collect()]);
        }
        let reference = builder::transformed(&sequential, transform);
        for reverse in [false, true] {
            let mut pairs = pairs.clone();
            if reverse {
                pairs.reverse();
            }
            let result =
                try_chamfer_solid_edges_with_distances(&source, &pairs, &[], 0.001 * scale)
                    .expect("captured whole rim selection must construct");
            let output = &result.solid;
            eprintln!(
                "notch={notch} transformed={transformed} counts={:?} volume={:.12}",
                counts(output),
                volume(notch) * scale.powi(3)
            );
            assert_eq!(counts(output), counts(&reference));
            let mesh_volume = |s: &Solid| s.triangulation(0.0001 * scale).to_polygon().volume();
            assert!((mesh_volume(output) - mesh_volume(&reference)).abs() < 1e-8);
            contacts(&source, output, &pairs);
            assert!(output.is_geometric_consistent());
            common::assert_solid(output, volume(notch) * scale.powi(3), &[0], 0.0001 * scale);
            assert_eq!(before, serde_json::to_value(input.compress()).unwrap());
        }
    }
}

#[test]
fn unequal_partial_rim_with_conflicting_cap_setbacks() {
    check(false);
}

#[test]
fn complete_concave_notch_rim() {
    check(true);
}
