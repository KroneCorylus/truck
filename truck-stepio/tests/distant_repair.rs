//! Repairs of STEP shells and solids do not depend on where the model is.
//!
//! The coordinates of these small models are so large here that roundoff alone moves the nearest
//! points on their faces by more than the searches for them settle to. The fixtures are
//! unmodified native OCCT captures. `shell-a7` is the input of `chamfer/dist_angle/A7`, and the
//! tests `import_repair` and `contact_repair` name the cases of the others.

use truck_modeling::{
    BoundedCurve, Curve, IncludeCurve, InnerSpace, Matrix4, MetricSpace, ParametricCurve, Point3,
    Rad, SquareMatrix, Surface, Transform, Transformed, Vector3,
};
use truck_stepio::r#in::{
    repair::*, ruststep::tables::EntityTable, step_geometry, EdgeCurveHolder, Table,
    VertexPointHolder,
};
use truck_topology::compress::CompressedShell;

type StepShell = CompressedShell<Point3, step_geometry::Curve3D, step_geometry::Surface>;

macro_rules! capture {
    ($name: literal) => {
        include_str!(concat!("fixtures/import-repair/", $name, ".step"))
    };
}

/// Rigid placements, 2.3e3 and 2.3e6 from the origin, and how closely coordinates there keep the
/// shape of a model.
fn placements() -> [(Matrix4, f64); 4] {
    [
        ((1., 2., 3.), 0.73, (1e3, -2e3, 500.), 1e-9),
        ((-3., 1., 0.5), 2.1, (-1500., 900., 1600.), 1e-9),
        ((1., 2., 3.), 0.73, (1e6, -2e6, 5e5), 2e-8),
        ((-3., 1., 0.5), 2.1, (-1.5e6, 9e5, 1.6e6), 2e-8),
    ]
    .map(|(axis, angle, shift, tolerance)| {
        let axis = Vector3::from(axis).normalize();
        let placement =
            Matrix4::from_translation(shift.into()) * Matrix4::from_axis_angle(axis, Rad(angle));
        (placement, tolerance)
    })
}

/// The file with its model moved.
fn placed(step: &str, placement: Matrix4) -> Table {
    let mut table = Table::from_step(step).unwrap();
    for point in table.cartesian_point.values_mut() {
        if let [x, y, z] = point.coordinates[..] {
            let moved = placement.transform_point(Point3::new(x, y, z));
            point.coordinates = vec![moved.x, moved.y, moved.z];
        }
    }
    for direction in table.direction.values_mut() {
        if let [x, y, z] = direction.direction_ratios[..] {
            let turned = placement.transform_vector(Vector3::new(x, y, z));
            direction.direction_ratios = vec![turned.x, turned.y, turned.z];
        }
    }
    table
}

/// Repairs the only solid or shell model of a file.
fn repair(table: &Table) -> Result<(Vec<StepShell>, Vec<Repaired>), RepairError> {
    match table.manifold_solid_brep.values().next() {
        Some(solid) => {
            let budget = RepairBudget {
                vertex: 1.1e-4,
                edge: 5e-6,
            };
            let (solid, changes) = table.to_repaired_solid(solid, budget)?;
            Ok((solid.boundaries, changes))
        }
        None => {
            let model = table.shell_based_surface_model.values().next().unwrap();
            let budget = RepairBudget {
                vertex: 1e-4,
                edge: 1e-4,
            };
            table.to_repaired_shells(model, budget)
        }
    }
}

fn moved(shell: &StepShell, placement: Matrix4) -> CompressedShell<Point3, Curve, Surface> {
    let shell = shell.try_mapped(
        |p| Some(placement.transform_point(*p)),
        |c| Some(Curve::try_from(c).ok()?.transformed(placement)),
        |s| Some(Surface::try_from(s).ok()?.transformed(placement)),
    );
    shell.unwrap()
}

/// The number of vertices that are not exactly where the file has one.
fn displaced(table: &Table, shells: &[StepShell]) -> usize {
    let ids = table.vertex_point.keys();
    let given: Vec<_> = ids
        .map(|id| EntityTable::<VertexPointHolder>::get_owned(table, *id).unwrap())
        .map(|vertex| Point3::from(&vertex.vertex_geometry))
        .collect();
    let vertices = shells.iter().flat_map(|shell| &shell.vertices);
    vertices.filter(|p| !given.contains(p)).count()
}

/// Compares the repair of a model far away with the one near the origin.
fn assert_same_repair(step: &str) {
    let near = Table::from_step(step).unwrap();
    let (near, needed) = repair(&near).unwrap();
    assert!(!needed.is_empty());
    for (placement, tolerance) in placements() {
        let table = placed(step, placement);
        let (far, changes) = repair(&table).unwrap();
        let vertices = changes.iter().filter(|c| c.entity == "VERTEX_POINT");
        assert_eq!(displaced(&table, &far), vertices.count());
        assert_eq!(changes.len(), needed.len());
        for (a, b) in needed.iter().zip(&changes) {
            assert_eq!((a.id, a.entity), (b.id, b.entity));
            assert!((a.displacement - b.displacement).abs() < tolerance);
        }
        assert_eq!(near.len(), far.len());
        for (near, far) in near.iter().zip(&far) {
            let near = moved(near, Matrix4::identity());
            let far = moved(far, placement.invert().unwrap());
            assert_eq!(near.vertices.len(), far.vertices.len());
            for (p, q) in near.vertices.iter().zip(&far.vertices) {
                assert!(p.distance(*q) < tolerance);
            }
            assert_eq!(near.edges.len(), far.edges.len());
            for (a, b) in near.edges.iter().zip(&far.edges) {
                assert_eq!(a.vertices, b.vertices);
                let point = |curve: &Curve, i: usize| {
                    let (from, to) = curve.range_tuple();
                    curve.subs(from + (to - from) * i as f64 / 100.)
                };
                for i in 0..=100 {
                    assert!(point(&a.curve, i).distance(point(&b.curve, i)) < tolerance);
                }
            }
            assert_eq!(near.faces.len(), far.faces.len());
            for (a, b) in near.faces.iter().zip(&far.faces) {
                assert_eq!(a.boundaries, b.boundaries);
                assert_eq!(a.orientation, b.orientation);
                for edge in b.boundaries.iter().flatten() {
                    assert!(b.surface.include(&far.edges[edge.index].curve));
                }
            }
        }
    }
}

#[test]
fn a_loose_solid_is_repaired_far_from_the_origin() {
    assert_same_repair(capture!("dist-angle-c1-004"));
}

#[test]
fn another_loose_solid_is_repaired_far_from_the_origin() {
    assert_same_repair(capture!("equal-dist-c1-005"));
}

#[test]
fn touching_faces_are_repaired_far_from_the_origin() {
    assert_same_repair(capture!("shell-e6"));
    assert_same_repair(capture!("shell-e9"));
    assert_same_repair(capture!("shell-r6"));
}

/// Nothing in this model with a torus needs a repair.
#[test]
fn consistent_faces_are_unchanged_far_from_the_origin() {
    for (placement, _) in placements() {
        let table = placed(capture!("shell-a7"), placement);
        let (shells, changes) = repair(&table).unwrap();
        assert!(changes.is_empty());
        assert_eq!(displaced(&table, &shells), 0);
    }
}

/// Some of these edges are imported on a surface, because their curves miss a vertex.
#[test]
fn edges_are_trimmed_alike_far_from_the_origin() {
    let step = capture!("dist-angle-c1-004");
    let near = Table::from_step(step).unwrap();
    for (placement, tolerance) in placements() {
        let (far, back) = (placed(step, placement), placement.invert().unwrap());
        for id in near.edge_curve.keys() {
            let [near, far] = [&near, &far].map(|table| {
                let edge = EntityTable::<EdgeCurveHolder>::get_owned(table, *id).unwrap();
                edge.parse_curve3d().ok()
            });
            assert_eq!(near.is_some(), far.is_some(), "#{id}");
            let Some((near, far)) = near.zip(far) else {
                continue;
            };
            let ((a, b), (c, d)) = (near.range_tuple(), far.range_tuple());
            for i in 0..=100 {
                let s = i as f64 / 100.;
                let (p, q) = (near.subs(a + (b - a) * s), far.subs(c + (d - c) * s));
                assert!(p.distance(back.transform_point(q)) < tolerance, "#{id}");
            }
        }
    }
}

/// The same displacements as near the origin are needed, and refused.
#[test]
fn repairs_beyond_the_budget_are_refused_far_from_the_origin() {
    // Ten times as large, this is `blend/simple/Q9`.
    let e6 = (capture!("shell-e6"), 10., 312, "EDGE_CURVE", 1.944e-4);
    let v7 = (capture!("shell-v7"), 1., 76, "VERTEX_POINT", 1.06452e-4);
    for (step, scale, id, entity, needed) in [e6, v7] {
        for (placement, tolerance) in placements() {
            let table = placed(step, placement * Matrix4::from_scale(scale));
            match repair(&table) {
                Err(RepairError::ExceedsBudget { required, .. }) => {
                    assert_eq!((required.id, required.entity), (id, entity));
                    assert!((required.displacement - needed).abs() < tolerance);
                }
                other => panic!("{other:?}"),
            }
        }
    }
}
