//! Booleans of small bodies, whose result depends on which side of a mesh of small triangles a
//! point lies, and with small tolerances.
mod common;

use common::{modeling::*, *};
use std::f64::consts::{PI, TAU};
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::{
    try_and, try_or, try_solid_components, try_split_shell, try_split_shell_by_plane, try_subtract,
    try_subtract_with_effect, try_sweep_along_wire, try_trim_shell,
};

fn cube(center: Point3, size: f64) -> Solid {
    let half = Vector3::new(size, size, size) / 2.0;
    cuboid(center - half, center + half)
}

/// Sizes from meters to the smallest edges that meshes tell apart, straight and turned.
fn placements() -> Vec<(f64, Matrix4)> {
    let turn = Matrix4::from_axis_angle(Vector3::new(0.3, -0.5, 0.8).normalize(), Rad(0.7));
    let shift = Matrix4::from_translation(Vector3::new(3.0, -7.0, 5.0));
    [1e3, 1.0, 1e-2, 1e-3, 1e-4, 3e-5]
        .into_iter()
        .flat_map(|size| {
            let scale = Matrix4::from_scale(size);
            [(size, scale), (size, scale * shift * turn)]
        })
        .collect()
}

/// Checks genera, a closed mesh and the signed volume of each shell in units of `size` cubed.
fn check(solid: &Solid, size: f64, shells: &[f64]) {
    let tol = (0.005 * size).max(1e-5);
    assert_topology(solid, &vec![0; shells.len()]);
    assert_mesh_closed(solid, tol);
    let volume = |shell: &Shell| shell.triangulation(tol).to_polygon().volume() / size.powi(3);
    let mut volumes: Vec<_> = solid.boundaries().iter().map(volume).collect();
    volumes.sort_by(|a, b| b.total_cmp(a));
    let right = volumes
        .iter()
        .zip(shells)
        .all(|(a, b)| (a - b).abs() < 1e-9);
    assert!(right, "{volumes:?} instead of {shells:?} at {size}");
}

#[test]
fn a_cube_inside_a_block_at_every_size() {
    for (size, place) in placements() {
        let put = |solid: &Solid| builder::transformed(solid, place);
        let center = Point3::new(0.5, 0.45, 0.55);
        let [block, core, seed] = [1.0, 0.4, 0.2].map(|size| put(&cube(center, size)));
        let tol = (0.005 * size).max(1e-5);

        let cut = try_subtract_with_effect(&block, &core, tol).unwrap();
        let hollow = cut.solid;
        check(&hollow, size, &[1.0, -0.064]);
        assert!(cut.removed_material, "{size}");
        let none = try_subtract_with_effect(&core, &block, tol).unwrap();
        assert!(
            none.solid.boundaries().is_empty() && none.removed_material,
            "{size}"
        );
        for [a, b] in [[&block, &core], [&core, &block]] {
            check(&try_or(a, b, tol).unwrap(), size, &[1.0]);
            check(&try_and(a, b, tol).unwrap(), size, &[0.064]);
        }

        // The cavity is outside, and a cube in it is a body of its own.
        assert!(try_and(&hollow, &seed, tol)
            .unwrap()
            .boundaries()
            .is_empty());
        check(
            &try_subtract(&hollow, &seed, tol).unwrap(),
            size,
            &[1.0, -0.064],
        );
        let island = try_or(&hollow, &seed, tol).unwrap();
        check(&island, size, &[1.0, 0.008, -0.064]);
        assert_eq!(
            try_solid_components(&island, tol).unwrap().len(),
            2,
            "{size}"
        );

        // A cube beside the block stays separate.
        let beside = put(&cube(Point3::new(1.5, 0.5, 0.5), 0.4));
        check(&try_or(&block, &beside, tol).unwrap(), size, &[1.0, 0.064]);
        check(&try_subtract(&block, &beside, tol).unwrap(), size, &[1.0]);
    }
}

#[test]
fn boxes_that_cross_a_block_at_every_size() {
    let corner = (
        Point3::new(0.6, 0.7, 0.55),
        Vector3::new(1.0, 1.0, 1.0),
        0.054,
        0,
    );
    let through = (
        Point3::new(0.3, 0.25, -0.5),
        Vector3::new(0.4, 0.4, 2.0),
        0.16,
        1,
    );
    let pocket = (
        Point3::new(0.3, 0.25, 0.5),
        Vector3::new(0.4, 0.4, 1.0),
        0.08,
        0,
    );
    for (size, place) in placements() {
        let tol = (0.005 * size).max(1e-5);
        let block = cuboid(Point3::origin(), Point3::new(1.0, 1.0, 1.0));
        for (low, span, shared, genus) in [corner, through, pocket] {
            let tool = cuboid(low, low + span);
            let [a, b] = [&block, &tool].map(|solid| builder::transformed(solid, place));
            let whole = span.x * span.y * span.z;
            for (result, genus, expected) in [
                (try_subtract(&a, &b, tol), genus, 1.0 - shared),
                (try_and(&a, &b, tol), 0, shared),
                (try_or(&a, &b, tol), 0, 1.0 + whole - shared),
            ] {
                let solid = result.unwrap_or_else(|e| panic!("{low:?} at {size}: {e:?}"));
                assert_topology(&solid, &[genus]);
                assert_mesh_closed(&solid, tol);
                let volume = solid.triangulation(tol).to_polygon().volume() / size.powi(3);
                assert!(
                    (volume - expected).abs() < 1e-6,
                    "{volume} for {expected} at {size}"
                );
            }
        }
    }
}

/// A tube around z with the radii `major` and `minor`, each with its chords in the mesh.
fn ring(major: f64, minor: f64) -> Solid {
    let start = builder::vertex(Point3::new(major + minor, 0.0, 0.0));
    let center = Point3::new(major, 0.0, 0.0);
    let wire: Wire = builder::rsweep(&start, center, Vector3::unit_y(), Rad(7.0), 2);
    let shell: Shell = builder::rsweep(&wire, Point3::origin(), Vector3::unit_z(), Rad(7.0), 2);
    Solid::new(vec![shell])
}

#[test]
fn a_cube_inside_a_finely_meshed_ring() {
    // The sides of the mesh's triangles are about 1e-3 of the unit, and the ring is 0.28 wide.
    let (major, minor, tol) = (0.1, 0.04, 1e-4);
    let ring = ring(major, minor);
    let meshed = ring.triangulation(tol).to_polygon().volume();
    let expected = TAU * major * PI * minor * minor;
    assert!(
        (meshed - expected).abs() < expected * tol / minor,
        "{meshed}"
    );
    for turn in [0.4, 1.1, 1.6] {
        let core = cube(Point3::new(major, 0.0, 0.0), 0.01);
        let core = builder::rotated(&core, Point3::origin(), Vector3::unit_z(), Rad(turn));
        let hollow = try_subtract(&ring, &core, tol).unwrap();
        assert_topology(&hollow, &[0, 1]);
        let volume = hollow.triangulation(tol).to_polygon().volume();
        assert!(
            (volume - (meshed - 1e-6)).abs() < 1e-12,
            "{volume} at {turn}"
        );
    }
}

#[test]
fn a_tolerance_below_that_of_the_mesher_is_refused_where_a_mesh_is_needed() {
    let center = Point3::new(0.5, 0.5, 0.5);
    let (block, core, empty) = (cube(center, 1.0), cube(center, 0.4), Solid::new(vec![]));
    let sheet = &core.boundaries()[0];
    let plane = Plane::new(
        center,
        center + Vector3::unit_x(),
        center + Vector3::unit_y(),
    );
    let bent: Wire = {
        let [a, b, c] = [[-4.0, 0.0], [0.0, 0.0], [4.0, 4.0]]
            .map(|[x, y]| builder::vertex(Point3::new(x, y, 0.0)));
        let transit = Point3::new(4.0 - f64::sqrt(8.0), f64::sqrt(8.0), 0.0);
        vec![builder::line(&a, &b), builder::circle_arc(&b, &c, transit)].into()
    };
    let profile: Face = {
        let edge = builder::tsweep(
            &builder::vertex(Point3::new(-4.0, -0.1, -0.1)),
            Vector3::unit_y() * 0.2,
        );
        builder::tsweep(&edge, Vector3::unit_z() * 0.2)
    };
    let refused = |error: Diagnostic| {
        assert_eq!(error.code, Code::InvalidParameter, "{error:?}");
        assert_eq!(error.stage, "tessellate", "{error:?}");
        assert_eq!(error.context.parameter, Some("tol"), "{error:?}");
        (error.operation, error.context.operand)
    };
    for tol in [f64::MIN_POSITIVE, 1e-9, 1e-7, TOLERANCE * (1.0 - 1e-15)] {
        for (a, b, operand) in [(&block, &core, 0), (&block, &empty, 0), (&empty, &core, 1)] {
            let operand = Some(operand);
            let and = try_and(a, b, tol).unwrap_err();
            assert_eq!(refused(and), ("and", operand));
            let or = try_or(a, b, tol).unwrap_err();
            assert_eq!(refused(or), ("or", operand));
            let subtract = try_subtract(a, b, tol).unwrap_err();
            assert_eq!(refused(subtract), ("subtract", operand));
        }
        let components = try_solid_components(&block, tol).unwrap_err();
        assert_eq!(refused(components), ("solid_components", None));
        let split = try_split_shell_by_plane(sheet, plane, tol).unwrap_err();
        assert_eq!(refused(split), ("split_shell_by_plane", Some(0)));
        let split = try_split_shell(sheet, sheet, tol).unwrap_err();
        assert_eq!(refused(split), ("split_shell", Some(0)));
        let trim = try_trim_shell(sheet, &block, tol).unwrap_err();
        assert_eq!(refused(trim), ("trim_shell", Some(0)));
        let sweep = try_sweep_along_wire(&profile, &bent, tol).unwrap_err();
        assert_eq!(refused(sweep), ("sweep", None));

        // Nothing is meshed for empty solids and for an exact bore.
        for operation in [try_and, try_or, try_subtract] {
            let none = operation(&empty, &empty, tol).unwrap();
            assert!(none.boundaries().is_empty());
        }
        assert!(try_solid_components(&empty, tol).unwrap().is_empty());
        let drill = cylinder(Point3::new(0.5, 0.5, -1.0), Vector3::unit_z(), 0.2, 3.0);
        let bored = try_subtract(&block, &drill, tol).unwrap();
        assert_solid(&bored, 1.0 - cylinder_volume(0.2, 1.0), &[1], 1e-3);

        // The other errors of the input come first.
        let shell = try_split_shell_by_plane(&Shell::new(), plane, tol).unwrap_err();
        assert_eq!(shell.code, Code::InvalidInputTopology);
    }
    for tol in [0.0, -1e-7, f64::NAN] {
        let error = try_subtract(&block, &core, tol).unwrap_err();
        assert_eq!(error.code, Code::InvalidTolerance);
    }
    let hollow = try_subtract(&block, &core, TOLERANCE).unwrap();
    check(&hollow, 1.0, &[1.0, -0.064]);
}

#[cfg(feature = "step-test")]
mod captured {
    use super::*;
    use truck_stepio::r#in::{repair::RepairBudget, Table};

    /// A body of 0.29 x 0.14 x 0.13 with chamfers along a spline rim.
    fn body() -> Solid {
        let step = include_str!("fixtures/chamfer-sequence/dist_angle-007.step");
        let table = Table::from_step(step).unwrap();
        let solid = table.manifold_solid_brep.values().next().unwrap();
        let budget = RepairBudget {
            vertex: 1.1e-4,
            edge: 5e-6,
        };
        let (solid, _) = table.to_repaired_solid(solid, budget).unwrap();
        let solid = solid.try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        );
        Solid::extract(solid.unwrap()).unwrap()
    }

    /// How often the mesh encloses `point`, from the solid angles of its triangles.
    fn winding(mesh: &PolygonMesh, point: Point3) -> f64 {
        let angle = |[a, b, c]: [Vector3; 3]| {
            let [x, y, z] = [a, b, c].map(|v| v.magnitude());
            let size = x * y * z + a.dot(b) * z + b.dot(c) * x + c.dot(a) * y;
            2.0 * a.dot(b.cross(c)).atan2(size)
        };
        let triangles = mesh.faces().triangle_iter();
        let angles = triangles.map(|t| angle(t.map(|v| mesh.positions()[v.pos] - point)));
        angles.sum::<f64>() / (4.0 * PI)
    }

    /// Points at `distance` under and over the middle of every `step`th triangle.
    fn beside(mesh: &PolygonMesh, distance: f64, step: usize) -> Vec<[Point3; 2]> {
        let triangles = mesh.faces().triangle_iter().step_by(step);
        let corners = triangles.map(|t| t.map(|v| mesh.positions()[v.pos]));
        corners
            .filter_map(|[a, b, c]| {
                let normal = (b - a).cross(c - a);
                let middle = a + ((b - a) + (c - a)) / 3.0;
                let out = normal.normalize() * distance;
                (normal.magnitude() > 1e-16).then_some([middle - out, middle + out])
            })
            .collect()
    }

    #[test]
    fn the_sides_of_a_captured_body() {
        let mesh = body().triangulation(1e-4).to_polygon();
        for distance in [4e-4, 1e-5] {
            let points = beside(&mesh, distance, 17);
            assert!(points.len() > 600);
            for (point, expected) in points.iter().flat_map(|[p, q]| [(*p, 1.0), (*q, 0.0)]) {
                assert!((winding(&mesh, point) - expected).abs() < 1e-6, "{point:?}");
                assert_eq!(mesh.inside(point), expected == 1.0, "{point:?}");
                for direction in [Vector3::unit_x(), -Vector3::unit_y(), Vector3::unit_z()] {
                    let count = mesh.signed_crossing_faces(point, direction);
                    assert_eq!(count, expected as isize, "{point:?} along {direction:?}");
                }
            }
        }
    }

    #[test]
    fn cubes_inside_a_captured_body() {
        let (body, tol) = (body(), 1e-4);
        let mesh = body.triangulation(tol).to_polygon();
        let volume = mesh.volume();
        for [inside, _] in beside(&mesh, 3e-3, 793) {
            let core = cube(inside, 2e-3);
            let corners = core.vertex_iter().map(|v| winding(&mesh, v.point()));
            if corners.into_iter().any(|turns| (turns - 1.0).abs() > 1e-6) {
                continue;
            }
            let hollow = try_subtract(&body, &core, tol).unwrap();
            assert_eq!(hollow.boundaries().len(), 2, "{inside:?}");
            let cut = hollow.triangulation(tol).to_polygon().volume();
            assert!((cut - (volume - 8e-9)).abs() < 1e-13, "{cut} at {inside:?}");
        }
    }
}
