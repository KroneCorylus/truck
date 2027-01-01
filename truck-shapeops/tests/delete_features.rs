//! Deleting complete local features heals the retained planar trims.
mod common;
use common::{blend::from_modeling, *};
use std::f64::consts::PI;
use truck_geometry::prelude::*;
use truck_modeling::*;
use truck_shapeops::local::{delete_face, delete_faces, try_delete_faces};

fn rectangle(z: f64, lo: f64, hi: f64) -> Wire {
    let v = builder::vertices([
        Point3::new(lo, lo, z),
        Point3::new(hi, lo, z),
        Point3::new(hi, hi, z),
        Point3::new(lo, hi, z),
    ]);
    (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect()
}
fn circle(z: f64, x: f64) -> Wire {
    primitive::circle(
        Point3::new(x + 1., 5., z),
        Point3::new(x, 5., z),
        Vector3::unit_z(),
        2,
    )
}
fn through_hole(single: bool) -> (Solid, Vec<FaceID>) {
    let face =
        builder::try_attach_plane(&[rectangle(0., 0., 10.), circle(0., 5.).inverse()]).unwrap();
    let plate: Solid = builder::tsweep(&face, Vector3::unit_z() * 2.);
    let walls: Shell = plate
        .face_iter()
        .filter(|f| matches!(f.surface(), Surface::Extruded(_)))
        .cloned()
        .collect();
    if !single {
        return (plate, walls.iter().map(Face::id).collect());
    }
    let surface = Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
        Curve::Line(Line(Point3::new(6., 5., 0.), Point3::new(6., 5., 2.))),
        Point3::new(5., 5., 0.),
        Vector3::unit_z(),
    )));
    let wall = Face::new(walls.extract_boundaries(), surface);
    let mut shell: Shell = plate
        .face_iter()
        .filter(|f| !walls.iter().any(|w| w.id() == f.id()))
        .cloned()
        .collect();
    shell.push(wall.clone());
    (Solid::new(vec![shell]), vec![wall.id()])
}
fn capped_feature(rectangular: bool, height: f64) -> (Solid, Vec<FaceID>) {
    let base: Solid = builder::tsweep(
        &builder::try_attach_plane(&[rectangle(0., 0., 10.)]).unwrap(),
        Vector3::unit_z() * 2.,
    );
    let profile = if rectangular {
        rectangle(2., 4., 6.)
    } else {
        circle(2., 5.)
    };
    let disk = builder::try_attach_plane(std::slice::from_ref(&profile)).unwrap();
    let feature: Solid = builder::tsweep(&disk, Vector3::unit_z() * height);
    let top = base
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - 2.).abs() < 1e-8))
        .unwrap();
    let ring = Face::new(
        vec![top.boundaries()[0].clone(), profile.inverse()],
        top.oriented_surface(),
    );
    let mut shell: Shell = base
        .face_iter()
        .map(|f| {
            if f.id() == top.id() {
                ring.clone()
            } else {
                f.clone()
            }
        })
        .collect();
    let selected: Vec<Face> = feature
        .face_iter()
        .filter(|f| !f.vertex_iter().all(|v| (v.point().z - 2.).abs() < 1e-8))
        .cloned()
        .collect();
    let ids = selected.iter().map(Face::id).collect();
    shell.extend(selected);
    (Solid::new(vec![shell]), ids)
}
fn delete_selection(solid: &Solid, faces: &[FaceID]) -> Solid {
    if faces.len() == 1 {
        delete_face(solid, faces[0]).unwrap()
    } else {
        delete_faces(solid, faces).unwrap()
    }
}
fn check(solid: Solid, selected: Vec<FaceID>, original_volume: f64, genus: usize) {
    assert!(solid.is_geometric_consistent());
    assert_solid(&from_modeling(&solid), original_volume, &[genus], 0.001);
    let healed = delete_selection(&solid, &selected);
    assert_counts(&from_modeling(&healed), 8, 12, 6);
    assert_solid(&from_modeling(&healed), 200., &[0], 0.001);
    assert!(healed.is_geometric_consistent());
    assert_solid(&from_modeling(&solid), original_volume, &[genus], 0.001);
}
#[test]
fn delete_through_hole_single_wall() {
    let (s, ids) = through_hole(true);
    check(s, ids, 200. - 2. * PI, 1);
}
#[test]
fn delete_through_hole_split_walls() {
    let (s, ids) = through_hole(false);
    check(s, ids, 200. - 2. * PI, 1);
}
#[test]
fn delete_blind_hole_wall_and_bottom() {
    let (s, ids) = capped_feature(false, -1.);
    check(s, ids, 200. - PI, 0);
}
#[test]
fn delete_cylindrical_boss_sides_and_top() {
    let (s, ids) = capped_feature(false, 3.);
    check(s, ids, 200. + 3. * PI, 0);
}
#[test]
fn delete_rectangular_boss_sides_and_top() {
    let (s, ids) = capped_feature(true, 3.);
    check(s, ids, 212., 0);
}

#[test]
fn incomplete_holes_bosses_and_outer_loops_are_rejected() {
    let (hole, walls) = through_hole(false);
    assert!(try_delete_faces(&hole, &walls[..1]).is_err());
    let (boss, faces) = capped_feature(false, 3.);
    assert!(try_delete_faces(&boss, &faces[..faces.len() - 1]).is_err());
    assert!(try_delete_faces(&boss, &boss.face_iter().map(Face::id).collect::<Vec<_>>()).is_err());
    let unknown = builder::try_attach_plane(&[rectangle(10., 0., 1.)]).unwrap();
    assert!(try_delete_faces(&boss, &[unknown.id()]).is_err());
}
#[test]
fn duplicate_selections_and_order_do_not_change_healing() {
    let (solid, mut selected) = capped_feature(true, 3.);
    selected.reverse();
    selected.push(selected[0]);
    let healed = try_delete_faces(&solid, &selected).unwrap();
    assert_solid(&from_modeling(&healed), 200., &[0], 0.001);
}

#[test]
fn deleting_one_hole_preserves_the_other_inner_loop_and_face_order() {
    let face = builder::try_attach_plane(&[
        rectangle(0., 0., 10.),
        circle(0., 3.).inverse(),
        circle(0., 7.).inverse(),
    ])
    .unwrap();
    let solid: Solid = builder::tsweep(&face, Vector3::unit_z() * 2.);
    let selected: Vec<_> = solid
        .face_iter()
        .filter(|f| {
            matches!(f.surface(), Surface::Extruded(_)) && f.vertex_iter().all(|v| v.point().x < 5.)
        })
        .map(Face::id)
        .collect();
    assert_eq!(selected.len(), 2);
    let healed = try_delete_faces(&solid, &selected).unwrap();
    assert_solid(&from_modeling(&solid), 200. - 4. * PI, &[2], 0.001);
    assert_solid(&from_modeling(&healed), 200. - 2. * PI, &[1], 0.001);
    let removed_edges: std::collections::HashSet<_> = solid
        .face_iter()
        .filter(|f| selected.contains(&f.id()))
        .flat_map(|f| f.edge_iter().map(|e| e.id()))
        .collect();
    for (source, result) in solid
        .face_iter()
        .filter(|f| !selected.contains(&f.id()))
        .zip(healed.face_iter())
    {
        let (a, b) = (source.oriented_surface(), result.oriented_surface());
        for (u, v) in [(0., 0.), (0.3, 0.7), (1., 1.)] {
            assert_near!(a.subs(u, v), b.subs(u, v));
            assert_near!(a.normal(u, v), b.normal(u, v));
        }
        if !source.edge_iter().any(|e| removed_edges.contains(&e.id())) {
            assert_eq!(source.id(), result.id());
        }
    }
}

#[test]
fn batch_chamfers_track_neighbours_rebuilt_by_an_earlier_deletion() {
    let v = builder::vertices([
        Point3::new(1., 0., 0.),
        Point3::new(9., 0., 0.),
        Point3::new(10., 1., 0.),
        Point3::new(10., 10., 0.),
        Point3::new(0., 10., 0.),
        Point3::new(0., 1., 0.),
    ]);
    let wire: Wire = (0..6)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 6]))
        .collect();
    let solid: Solid = builder::tsweep(
        &builder::try_attach_plane(&[wire]).unwrap(),
        Vector3::unit_z() * 2.,
    );
    let selected: Vec<_> = solid
        .face_iter()
        .filter(|f| {
            let normal = f.oriented_surface().normal(0., 0.);
            normal.x.abs() > 0.1 && normal.y.abs() > 0.1
        })
        .map(Face::id)
        .collect();
    assert_eq!(selected.len(), 2);
    assert_solid(&from_modeling(&solid), 198., &[0], 0.001);
    let healed = try_delete_faces(&solid, &selected).unwrap();
    assert_solid(&from_modeling(&healed), 200., &[0], 0.001);
    assert_counts(&from_modeling(&healed), 8, 12, 6);
}
