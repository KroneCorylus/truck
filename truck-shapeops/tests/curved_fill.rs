mod common;
use truck_meshalgo::prelude::*;
use truck_modeling::*;

#[test]
fn coons_cap_reuses_model_edges_and_sews_to_a_valid_solid() {
    let v = builder::vertex(Point3::origin());
    let e: Edge = builder::tsweep(&v, Vector3::unit_x());
    let f: Face = builder::tsweep(&e, Vector3::unit_y());
    let solid: Solid = builder::tsweep(&f, Vector3::unit_z());
    let mut faces = solid.boundaries()[0].iter().cloned().collect::<Vec<_>>();
    let source = faces.pop().unwrap();
    let fill = builder::try_fill(&source.boundaries()[0], 1e-6).unwrap();
    assert!(fill.is_geometric_consistent());
    faces.push(fill);
    let result = Solid::try_new(vec![faces.into()]).unwrap();
    common::assert_solid(&result, 1.0, &[0], 0.01);
}

#[test]
fn curved_triangle_and_saddle_tessellate_as_single_valid_faces() {
    for points in [
        vec![[-1., -1., 1.], [1., -1., -1.], [1., 1., 1.], [-1., 1., -1.]],
        vec![[0., 0., 0.], [4., 0., 0.], [2., 3., 1.]],
    ] {
        let v: Vec<_> = points.iter().map(|p| builder::vertex(*p)).collect();
        let wire: Wire = (0..v.len())
            .map(|i| {
                if i == 1 && v.len() == 3 {
                    builder::bezier(&v[i], &v[(i + 1) % v.len()], vec![Point3::new(4., 2., 3.)])
                } else {
                    builder::line(&v[i], &v[(i + 1) % v.len()])
                }
            })
            .collect();
        let face = builder::try_fill(&wire, 1e-6).unwrap();
        let shell: Shell = vec![face].into();
        let mesh = shell.triangulation(0.01).to_polygon();
        assert!(!mesh.positions().is_empty());
        assert!(mesh.positions().iter().all(|p| p.is_finite()));
        assert!(mesh.faces().triangle_iter().count() >= 1);
        assert_eq!(mesh.shell_condition(), ShellCondition::Oriented);
    }
}
