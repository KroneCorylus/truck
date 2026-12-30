mod common;

use common::{modeling::*, *};
use std::f64::consts::PI;
use truck_modeling::*;

const TOL: f64 = 0.01;

fn unit_cube() -> Solid { cuboid(Point3::origin(), Point3::new(1.0, 1.0, 1.0)) }

fn subtract(solid0: &Solid, solid1: &Solid, tol: f64) -> Option<Solid> {
    let mut solid1 = solid1.clone();
    solid1.not();
    truck_shapeops::and(solid0, &solid1, tol)
}

fn punched_cube_solid() -> Solid {
    let hole = cylinder(Point3::new(0.5, 0.5, -0.5), Vector3::unit_z(), 0.25, 2.0);
    subtract(&unit_cube(), &hole, TOL).unwrap()
}

#[test]
fn cube_is_valid() { assert_solid(&unit_cube(), 1.0, &[0], TOL); }

#[test]
fn cylinder_is_valid() {
    let roller = cylinder(Point3::new(0.0, 0.5, 1.25), Vector3::unit_x(), 0.25, 1.0);
    assert_solid(&roller, cylinder_volume(0.25, 1.0), &[0], TOL);
}

#[test]
fn sphere_is_valid() {
    let ball = sphere(Point3::new(0.5, 0.5, 1.25), 0.25);
    assert_solid(&ball, sphere_volume(0.25), &[0], TOL);
}

#[test]
fn punched_cube() {
    let punched = punched_cube_solid();
    assert_topology(&punched, &[1]);
    assert_volume(&punched, 1.0 - PI / 16.0, TOL);
}

#[test]
fn punched_cube_mesh_closed() { assert_mesh_closed(&punched_cube_solid(), TOL); }

/// Samples every intersection-curve edge densely and checks the points never turn back. Fails
/// if the leader of the curve wiggles, which also makes the projection onto the intersection
/// fail and panic in `subs`.
fn assert_intersection_edges_smooth(solid: &Solid) {
    for edge in solid.edge_iter() {
        let curve = edge.curve();
        if !matches!(curve, truck_modeling::Curve::IntersectionCurve(_)) {
            continue;
        }
        let (t0, t1) = curve.range_tuple();
        let n = 200;
        let points: Vec<Point3> = (0..=n)
            .map(|k| curve.subs(t0 + (t1 - t0) * k as f64 / n as f64))
            .collect();
        for k in 1..n {
            let (d0, d1) = (points[k] - points[k - 1], points[k + 1] - points[k]);
            assert!(
                d0.dot(d1) >= 0.0,
                "intersection edge turns back at {:?}",
                points[k]
            );
        }
    }
}

#[test]
fn punched_cube_edges_are_smooth() { assert_intersection_edges_smooth(&punched_cube_solid()); }

/// The hole's seam is rotated so that it no longer lines up with the cube's symmetry planes,
/// and a coarse tolerance is used; this combination used to panic during tessellation.
#[test]
fn punched_cube_rotated_seam() {
    let hole: Solid = {
        use truck_modeling::*;
        let base = Point3::new(0.5, 0.5, -0.5);
        let radial = Vector3::new(f64::cos(0.3), f64::sin(0.3), 0.0);
        let vertex = builder::vertex(base + radial * 0.25);
        let circle = builder::rsweep(&vertex, base, Vector3::unit_z(), Rad(7.0), 2);
        let disk = builder::try_attach_plane(&[circle]).unwrap();
        builder::tsweep(&disk, Vector3::unit_z() * 2.0)
    };
    let tol = 0.05;
    let punched = subtract(&unit_cube(), &hole, tol).unwrap();
    assert_intersection_edges_smooth(&punched);
    assert_solid(&punched, 1.0 - PI / 16.0, &[1], tol);
}

#[test]
fn union_disjoint_cubes() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(2.0, 0.0, 0.0), Point3::new(3.0, 1.0, 1.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_solid(&union, 2.0, &[0, 0], TOL);
}

#[test]
fn union_stacked_cubes() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(0.0, 0.0, 1.0), Point3::new(1.0, 1.0, 2.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_solid(&union, 2.0, &[0], TOL);
}

#[test]
fn union_offset_stacked_cubes() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(0.5, 0.5, 1.0), Point3::new(1.5, 1.5, 2.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_solid(&union, 2.0, &[0], TOL);
}

#[test]
fn subtract_flush_pocket() {
    let cube = unit_cube();
    let pocket = cuboid(Point3::new(0.5, 0.25, 0.25), Point3::new(1.0, 0.75, 0.75));
    let result = subtract(&cube, &pocket, TOL).unwrap();
    assert_solid(&result, 1.0 - 0.125, &[0], TOL);
}

/// Subtracting a solid that shares a face with the same outward normal leaves that face.
#[test]
fn subtract_stacked_cube() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(0.0, 0.0, 1.0), Point3::new(1.0, 1.0, 2.0));
    let difference = subtract(&cube0, &cube1, TOL).unwrap();
    assert_solid(&difference, 1.0, &[0], TOL);
}

/// A box inside the cube sharing four of its faces in part.
fn inner_box() -> Solid { cuboid(Point3::origin(), Point3::new(0.5, 0.5, 1.0)) }

#[test]
fn union_inner_box_sharing_faces() {
    let union = truck_shapeops::or(&unit_cube(), &inner_box(), TOL).unwrap();
    assert_solid(&union, 1.0, &[0], TOL);
}

#[test]
fn intersect_inner_box_sharing_faces() {
    let intersection = truck_shapeops::and(&unit_cube(), &inner_box(), TOL).unwrap();
    assert_solid(&intersection, 0.25, &[0], TOL);
}

#[test]
fn union_cylinder_on_plane() {
    let cube = unit_cube();
    let roller = cylinder(Point3::new(0.0, 0.5, 1.25), Vector3::unit_x(), 0.25, 1.0);
    let union = truck_shapeops::or(&cube, &roller, TOL).unwrap();
    assert_solid(&union, 1.0 + cylinder_volume(0.25, 1.0), &[0, 0], TOL);
}

/// Subtracting a solid that only touches leaves the other solid unchanged.
#[test]
fn subtract_cylinder_on_plane() {
    let cube = unit_cube();
    let roller = cylinder(Point3::new(0.0, 0.5, 1.25), Vector3::unit_x(), 0.25, 1.0);
    let difference = subtract(&cube, &roller, TOL).unwrap();
    assert_solid(&difference, 1.0, &[0], TOL);
}

#[test]
fn union_sphere_on_plane() {
    let cube = unit_cube();
    let ball = sphere(Point3::new(0.5, 0.5, 1.25), 0.25);
    let union = truck_shapeops::or(&cube, &ball, TOL).unwrap();
    assert_solid(&union, 1.0 + sphere_volume(0.25), &[0, 0], TOL);
}

#[test]
fn union_boxes_sharing_edge() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(1.0, 1.0, 0.0), Point3::new(2.0, 2.0, 1.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_solid(&union, 2.0, &[0, 0], TOL);
}

#[test]
fn subtract_boxes_sharing_edge() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(1.0, 1.0, 0.0), Point3::new(2.0, 2.0, 1.0));
    let difference = subtract(&cube0, &cube1, TOL).unwrap();
    assert_solid(&difference, 1.0, &[0], TOL);
}

#[test]
fn union_boxes_sharing_corner() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(1.0, 1.0, 1.0), Point3::new(2.0, 2.0, 2.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_solid(&union, 2.0, &[0, 0], TOL);
}

/// The tessellation tolerance only seeds the operation. Loosening it a hundredfold must not
/// change the topology of the result, and the result stays exact since the cut edges are
/// interpolated through points on both surfaces. The coarsest tolerance is still below the
/// hole's radius; above it each half circle collapses to one chord and the operation fails.
#[test]
fn punched_cube_tolerance_stability() {
    let hole = cylinder(Point3::new(0.5, 0.5, -0.5), Vector3::unit_z(), 0.25, 2.0);
    let tol = 0.001;
    for tol in [tol, 10.0 * tol, 100.0 * tol] {
        let punched = subtract(&unit_cube(), &hole, tol).unwrap();
        assert_counts(&punched, 12, 18, 8);
        assert_solid(&punched, 1.0 - PI / 16.0, &[1], TOL);
    }
}

/// The disk of the cylinder lies on the top of the cube. The circle is discretised far
/// coarser than `TOLERANCE`, and both faces must be cut along the same polyline: no extra
/// vertices on the circle and no extra edges on either face.
#[test]
fn union_cylinder_standing_on_cube() {
    let cube = unit_cube();
    let post = cylinder(Point3::new(0.5, 0.5, 1.0), Vector3::unit_z(), 0.25, 1.0);
    let union = truck_shapeops::or(&cube, &post, TOL).unwrap();
    assert_counts(&union, 12, 18, 9);
    assert_solid(&union, 1.0 + cylinder_volume(0.25, 1.0), &[0], TOL);
}

/// Two boxes sharing part of a face, with the cuts landing exactly on the box vertices.
#[test]
fn union_offset_stacked_cubes_counts() {
    let cube0 = unit_cube();
    let cube1 = cuboid(Point3::new(0.5, 0.5, 1.0), Point3::new(1.5, 1.5, 2.0));
    let union = truck_shapeops::or(&cube0, &cube1, TOL).unwrap();
    assert_counts(&union, 18, 28, 12);
}

fn steinmetz_cylinders() -> (Solid, Solid) {
    let x = cylinder(Point3::new(-2.0, 0.0, 0.0), Vector3::unit_x(), 1.0, 4.0);
    let z = cylinder(Point3::new(0.0, 0.0, -2.0), Vector3::unit_z(), 1.0, 4.0);
    assert_solid(&x, 4.0 * PI, &[0], TOL);
    assert_solid(&z, 4.0 * PI, &[0], TOL);
    (x, z)
}

/// Equal-radius perpendicular cylinders cross at two tangent points, with four branches each.
/// Parent 2330028a panics in Solid::new: the output shell is not oriented and closed.
#[test]
fn tangent_steinmetz_intersection() {
    let (x, z) = steinmetz_cylinders();
    let result = truck_shapeops::and(&x, &z, TOL).expect("Steinmetz intersection");
    assert_solid(&result, 16.0 / 3.0, &[0], TOL);
}

/// The shared volume of two radius-one cylinders of length four is 16/3.
/// Parent 2330028a panics in Solid::new: the output shell is not oriented and closed.
#[test]
fn tangent_steinmetz_union() {
    let (x, z) = steinmetz_cylinders();
    let result = truck_shapeops::or(&x, &z, TOL).expect("Steinmetz union");
    assert_solid(&result, 8.0 * PI - 16.0 / 3.0, &[0], TOL);
}

/// The sphere touches the bore along its equator and cuts a height-1/2 cap below its floor.
/// The cap volume is pi h^2 (r - h/3) = 5 pi / 24.
/// Parent 2330028a returns None for the sphere subtraction; the blind bore passes.
#[test]
fn tangent_sphere_in_equal_radius_bore() {
    let block = cuboid(Point3::new(-2.0, -2.0, -2.0), Point3::new(2.0, 2.0, 2.0));
    let bore = cylinder(Point3::new(0.0, 0.0, -0.5), Vector3::unit_z(), 1.0, 3.0);
    let ball = sphere(Point3::origin(), 1.0);
    assert_solid(&block, 64.0, &[0], TOL);
    assert_solid(&bore, 3.0 * PI, &[0], TOL);
    assert_solid(&ball, sphere_volume(1.0), &[0], TOL);
    let bored = subtract(&block, &bore, TOL).expect("blind bore");
    assert_solid(&bored, 64.0 - 2.5 * PI, &[0], TOL);
    let result = subtract(&bored, &ball, TOL).expect("sphere seated in bore");
    assert_solid(&result, 64.0 - 2.5 * PI - 5.0 * PI / 24.0, &[0], TOL);
}

/// A radius-one rod crosses both end walls of a width-two through slot, removing two
/// unit lengths of cylinder. The vertical slot and the two new passages give genus three.
/// Parent 2330028a returns closed topology of genus three, but its tessellated mesh is open.
#[test]
fn tangent_rod_in_equal_width_slot() {
    let block = cuboid(Point3::new(-2.0, -2.0, -2.0), Point3::new(2.0, 2.0, 2.0));
    let slot = cuboid(Point3::new(-1.0, -1.0, -3.0), Point3::new(1.0, 1.0, 3.0));
    let rod = cylinder(Point3::new(-3.0, 0.0, 0.0), Vector3::unit_x(), 1.0, 6.0);
    assert_solid(&block, 64.0, &[0], TOL);
    assert_solid(&slot, 24.0, &[0], TOL);
    assert_solid(&rod, 6.0 * PI, &[0], TOL);
    let slotted = subtract(&block, &slot, TOL).expect("through slot");
    assert_solid(&slotted, 48.0, &[1], TOL);
    let result = subtract(&slotted, &rod, TOL).expect("rod in slot");
    assert_solid(&result, 48.0 - 2.0 * PI, &[3], TOL);
}

#[test]
fn untouched_boolean_faces_keep_their_topology() {
    let stock = cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let before = serde_json::to_string(&stock.compress()).unwrap();
    let tool = cuboid(Point3::new(9., 9., 9.), Point3::new(11., 11., 11.));
    let result = truck_shapeops::try_subtract(&stock, &tool, TOL).unwrap();
    assert_solid(&result, 999., &[0], TOL);
    let untouched: Vec<_> = stock
        .face_iter()
        .filter(|face| (0..3).any(|axis| face.vertex_iter().all(|v| v.point()[axis] == 0.)))
        .collect();
    assert_eq!(untouched.len(), 3);
    for face in untouched {
        let retained = result
            .face_iter()
            .find(|f| f.id() == face.id())
            .expect("untouched face identity");
        assert_eq!(retained, face);
        assert_eq!(retained.absolute_boundaries(), face.absolute_boundaries());
    }
    assert_eq!(serde_json::to_string(&stock.compress()).unwrap(), before);
    let tool = builder::translated(&tool, Vector3::new(-10., 0., 0.));
    let second = truck_shapeops::try_subtract(&result, &tool, TOL).unwrap();
    assert_solid(&second, 998., &[0], TOL);
    for face in result.face_iter().filter(|face| {
        face.vertex_iter()
            .all(|v| v.point().y == 0. || v.point().z == 0.)
    }) {
        assert!(second.face_iter().any(|f| f == face));
    }
}

#[test]
fn hemispherical_pocket_on_flat_face() {
    let block = cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let ball = sphere(Point3::new(5., 5., 10.), 2.);
    let cut = truck_shapeops::try_subtract_with_effect(&block, &ball, TOL).unwrap();
    assert!(cut.removed_material);
    for original in block.face_iter() {
        assert!(cut
            .face_sources
            .values()
            .any(|&source| source == original.id()));
    }
    let volume = 1000. - 16. * PI / 3.;
    assert_solid(&cut.solid, volume, &[0], 0.001);
    common::blend::assert_step(&cut.solid, volume, 0.001);
    assert!(cut.solid.is_geometric_consistent());
}

#[test]
fn hemispherical_floor_on_equal_radius_bore() {
    let block = cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    for depth in [0.5, 2., 5.] {
        let center = Point3::new(5., 5., 10. - depth);
        let v = builder::vertex(center + 2. * Vector3::unit_x());
        let circle: Wire = builder::rsweep(&v, center, Vector3::unit_z(), Rad(2. * PI), 2);
        let disc = builder::try_attach_plane(vec![circle]).unwrap();
        let bore: Solid = builder::tsweep(&disc, Vector3::unit_z() * 7.);
        let bored = truck_shapeops::try_subtract(&block, &bore, TOL).unwrap();
        let ball = sphere(center, 2.);
        let cut = truck_shapeops::try_subtract_with_effect(&bored, &ball, TOL).unwrap();
        assert!(cut.removed_material);
        for edge in bored.edge_iter() {
            assert!(cut.solid.edge_iter().any(|e| e.id() == edge.id()));
        }
        assert_eq!(cut.face_sources.len(), bored.face_iter().count() - 1);
        let volume = 1000. - 4. * PI * depth - 16. * PI / 3.;
        assert_solid(&cut.solid, volume, &[0], 0.001);
        common::blend::assert_step(&cut.solid, volume, 0.001);
        assert!(cut.solid.is_geometric_consistent());
    }
}

#[test]
fn separate_hemispherical_pockets_on_a_tilted_face() {
    let block = cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let axis = Vector3::new(1., 2., 3.).normalize();
    let rotate = |solid: &Solid| builder::rotated(solid, Point3::origin(), axis, Rad(0.7));
    let mut stock = rotate(&block);
    for x in [3., 7.] {
        let tool = rotate(&sphere(Point3::new(x, 5., 0.), 1.5));
        stock = truck_shapeops::try_subtract(&stock, &tool, TOL).unwrap();
    }
    assert_solid(&stock, 1000. - sphere_volume(1.5), &[0], 0.001);
    assert!(stock.is_geometric_consistent());
}
