mod common;

use std::collections::HashSet;
use std::f64::consts::PI;
use truck_modeling::*;
use truck_shapeops::fillet::try_fillet_solid_edges;

#[test]
fn rounded_vertical_corner_chain_meets_three_blend_corners() {
    let tol = 0.001;
    let (width, depth, height, large, radius) = (20., 16., 10., 3., 0.5);
    let input = primitive::cuboid(BoundingBox::from_iter([
        Point3::origin(),
        Point3::new(width, depth, height),
    ]));
    let vertical =
        common::blend::edge_through(&input.boundaries()[0], Point3::new(0., 0., height / 2.));
    let input = try_fillet_solid_edges(&input, &[vertical.id()], large, tol)
        .expect("initial large vertical round")
        .solid;
    let loss = 1. - PI / 4.;
    common::assert_solid(
        &input,
        height * (width * depth - loss * large * large),
        &[0],
        tol,
    );
    let shell = &input.boundaries()[0];
    let mut seen = HashSet::new();
    let selected: Vec<_> = shell
        .edge_iter()
        .filter(|e| seen.insert(e.id()))
        .filter(|e| {
            let upper = [e.front(), e.back()]
                .iter()
                .all(|v| (v.point().z - height).abs() < TOLERANCE);
            let sharp_vertical = matches!(e.curve(), Curve::Line(_))
                && (e.front().point().z - e.back().point().z).abs() > height / 2.
                && shell
                    .iter()
                    .filter(|f| f.edge_iter().any(|x| x.id() == e.id()))
                    .all(|f| matches!(f.surface(), Surface::Plane(_)));
            upper || sharp_vertical
        })
        .map(|e| e.id())
        .collect();
    assert_eq!(selected.len(), 8);
    // Below the upper band, three corners have radius r and one radius R.
    // At inset t=r(1-cos(theta)), their radii are r-t and R-t.
    let base_area = width * depth - loss * (large * large + 3. * radius * radius);
    let linear = -2. * (width + depth) + 2. * loss * (large + 3. * radius);
    let expected = height * base_area
        + linear * radius.powi(2) * loss
        + PI * radius.powi(3) * (5. / 3. - PI / 2.);
    for selected in [selected.clone(), selected.into_iter().rev().collect()] {
        let output = try_fillet_solid_edges(&input, &selected, radius, tol)
            .expect("tangent line-arc-line chain and three-blend corners")
            .solid;
        assert!(output.is_geometric_consistent());
        common::assert_solid(&output, expected, &[0], tol);
    }
}

fn subdivide_upper_edges(input: &Solid, height: f64, pieces: usize) -> Solid {
    let mut replacements = std::collections::HashMap::new();
    for edge in input.edge_iter() {
        if replacements.contains_key(&edge.id())
            || ![edge.front(), edge.back()]
                .iter()
                .all(|v| (v.point().z - height).abs() < TOLERANCE)
        {
            continue;
        }
        let mut tail = edge.absolute_clone();
        let (lo, hi) = tail.curve().range_tuple();
        let mut split = Vec::new();
        for i in 1..pieces {
            let t = lo + (hi - lo) * i as f64 / pieces as f64;
            let vertex = Vertex::new(tail.curve().subs(t));
            let (a, b) = tail.cut_with_parameter(&vertex, t).unwrap();
            split.push(a);
            tail = b;
        }
        split.push(tail);
        replacements.insert(edge.id(), split);
    }
    Solid::new(
        input
            .boundaries()
            .iter()
            .map(|shell| {
                shell
                    .iter()
                    .map(|face| {
                        let boundaries = face
                            .boundaries()
                            .into_iter()
                            .map(|wire| {
                                wire.into_iter()
                                    .flat_map(|edge| {
                                        if let Some(parts) = replacements.get(&edge.id()) {
                                            if edge.orientation() {
                                                parts.clone()
                                            } else {
                                                parts.iter().rev().map(Edge::inverse).collect()
                                            }
                                        } else {
                                            vec![edge]
                                        }
                                    })
                                    .collect()
                            })
                            .collect();
                        Face::new(boundaries, face.oriented_surface())
                    })
                    .collect()
            })
            .collect(),
    )
}

#[test]
fn subdivided_notch_chain_preserves_sections_under_rotation() {
    let original = Solid::extract(
        serde_json::from_str::<CompressedSolid>(include_str!("tangent-chain-notch.json")).unwrap(),
    )
    .unwrap();
    for pieces in [2, 4] {
        let input = subdivide_upper_edges(&original, 10., pieces);
        let mut seen = HashSet::new();
        let ids: Vec<_> = input
            .edge_iter()
            .filter(|e| seen.insert(e.id()))
            .filter(|e| {
                [e.front(), e.back()]
                    .iter()
                    .all(|v| (v.point().z - 10.).abs() < TOLERANCE)
            })
            .map(|e| e.id())
            .collect();
        assert_eq!(ids.len(), 7 * pieces);
        let transform = Matrix4::from_translation(Vector3::new(4., -7., 2.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7));
        let moved = builder::transformed(&input, transform);
        // Transforming creates new topology; recover the corresponding selected edges by midpoint.
        let points: Vec<_> = input
            .edge_iter()
            .filter(|e| ids.contains(&e.id()))
            .map(|e| {
                let c = e.curve();
                let (a, b) = c.range_tuple();
                transform.transform_point(c.subs((a + b) / 2.))
            })
            .collect();
        let mut selected = HashSet::new();
        let ids: Vec<_> = points
            .into_iter()
            .map(|p| common::blend::edge_through(&moved.boundaries()[0], p).id())
            .filter(|id| selected.insert(*id))
            .collect();
        let output = try_fillet_solid_edges(&moved, &ids, 0.5, 0.001)
            .expect("subdivided rotated notch")
            .solid;
        assert!(output.is_geometric_consistent());
        common::assert_solid(&output, 3854.2052876851453, &[0], 0.001);
    }
}
