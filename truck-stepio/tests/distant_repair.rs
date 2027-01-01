//! Repairs of STEP shells and solids do not depend on where the model is.
//!
//! The coordinates of these small models are so large here that roundoff alone moves the nearest
//! points on their faces by more than the searches for them settle to. The fixtures are
//! unmodified native OCCT captures.

use truck_modeling::{
    BoundedCurve, Curve, IncludeCurve, InnerSpace, Matrix4, MetricSpace, ParametricCurve, Point3,
    Rad, SquareMatrix, Surface, Transform, Transformed, Vector3,
};
use truck_stepio::r#in::{repair::*, Table};
use truck_topology::compress::CompressedShell;

type Shell = CompressedShell<Point3, Curve, Surface>;

macro_rules! capture {
    ($name: literal) => {
        include_str!(concat!("fixtures/import-repair/", $name, ".step"))
    };
}

/// Rigid placements, 2.3e3 from the origin.
fn placements() -> [Matrix4; 2] {
    [
        ((1., 2., 3.), 0.73, (1000., -2000., 500.)),
        ((-3., 1., 0.5), 2.1, (-1500., 900., 1600.)),
    ]
    .map(|(axis, angle, shift)| {
        let axis = Vector3::from(axis).normalize();
        Matrix4::from_translation(shift.into()) * Matrix4::from_axis_angle(axis, Rad(angle))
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

/// Repairs the only solid or shell model of a file, and moves the result.
fn repair(table: &Table, back: Matrix4) -> Result<(Vec<Shell>, Vec<Repaired>), RepairError> {
    let (shells, changes) = match table.manifold_solid_brep.values().next() {
        Some(solid) => {
            let budget = RepairBudget {
                vertex: 1.1e-4,
                edge: 5e-6,
            };
            let (solid, changes) = table.to_repaired_solid(solid, budget)?;
            (solid.boundaries, changes)
        }
        None => {
            let model = table.shell_based_surface_model.values().next().unwrap();
            let budget = RepairBudget {
                vertex: 1e-4,
                edge: 1e-4,
            };
            table.to_repaired_shells(model, budget)?
        }
    };
    let moved = shells.iter().map(|shell| {
        shell.try_mapped(
            |p| Some(back.transform_point(*p)),
            |c| Some(Curve::try_from(c).ok()?.transformed(back)),
            |s| Some(Surface::try_from(s).ok()?.transformed(back)),
        )
    });
    Ok((moved.collect::<Option<_>>().unwrap(), changes))
}

/// Compares the repair of a model far away with the one near the origin.
fn assert_same_repair(step: &str) {
    let near = Table::from_step(step).unwrap();
    let (near, needed) = repair(&near, Matrix4::identity()).unwrap();
    assert!(!needed.is_empty());
    for placement in placements() {
        let table = placed(step, placement);
        let (far, changes) = repair(&table, placement.invert().unwrap()).unwrap();
        assert_eq!(changes.len(), needed.len());
        for (a, b) in needed.iter().zip(&changes) {
            assert_eq!((a.id, a.entity), (b.id, b.entity));
            assert!((a.displacement - b.displacement).abs() < 1e-9);
        }
        assert_eq!(near.len(), far.len());
        for (near, far) in near.iter().zip(&far) {
            assert_eq!(near.vertices.len(), far.vertices.len());
            for (p, q) in near.vertices.iter().zip(&far.vertices) {
                assert!(p.distance(*q) < 1e-9);
            }
            assert_eq!(near.edges.len(), far.edges.len());
            for (a, b) in near.edges.iter().zip(&far.edges) {
                assert_eq!(a.vertices, b.vertices);
                let point = |curve: &Curve, i: usize| {
                    let (from, to) = curve.range_tuple();
                    curve.subs(from + (to - from) * i as f64 / 100.)
                };
                for i in 0..=100 {
                    assert!(point(&a.curve, i).distance(point(&b.curve, i)) < 1e-9);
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
fn loose_solids_are_repaired_far_from_the_origin() {
    assert_same_repair(capture!("dist-angle-c1-004"));
    assert_same_repair(capture!("equal-dist-c1-005"));
}

#[test]
fn touching_faces_are_repaired_far_from_the_origin() {
    assert_same_repair(capture!("shell-e6"));
    assert_same_repair(capture!("shell-e9"));
    assert_same_repair(capture!("shell-r6"));
}

/// The same displacements as near the origin are needed, and refused.
#[test]
fn repairs_beyond_the_budget_are_refused_far_from_the_origin() {
    // Ten times as large, this is `blend/simple/Q9`.
    let e6 = (capture!("shell-e6"), 10., 312, "EDGE_CURVE", 1.944e-4);
    let v7 = (capture!("shell-v7"), 1., 76, "VERTEX_POINT", 1.06452e-4);
    for (step, scale, id, entity, needed) in [e6, v7] {
        for placement in placements() {
            let table = placed(step, placement * Matrix4::from_scale(scale));
            match repair(&table, Matrix4::identity()) {
                Err(RepairError::ExceedsBudget { required, .. }) => {
                    assert_eq!((required.id, required.entity), (id, entity));
                    assert!((required.displacement - needed).abs() < 1e-9);
                }
                other => panic!("{other:?}"),
            }
        }
    }
}
