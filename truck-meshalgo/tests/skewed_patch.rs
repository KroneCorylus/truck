//! Regular Bézier patches with skewed parameters, whose best triangles in the parameter plane
//! fold in space, or which fold right behind the edges of their domain.

use truck_meshalgo::prelude::*;
use truck_modeling::*;

const TOL: f64 = 0.02;

/// Meshes the patch of these control points, three by three, and checks the mesh.
fn mesh(points: [[f64; 3]; 9]) -> PolygonMesh {
    let points: Vec<Vec<Point3>> = points
        .chunks(3)
        .map(|row| row.iter().map(|&p| p.into()).collect())
        .collect();
    let knots = KnotVec::bezier_knot(2);
    let surface = BSplineSurface::new((knots.clone(), knots), points);

    // The patch is regular, so each of its points has one normal and one side.
    let parameters = || (0..=60).map(|i| f64::from(i) / 60.);
    let middle = surface.normal(0.5, 0.5);
    let mut area = 0.;
    for u in parameters() {
        for v in parameters() {
            let normal = surface.uder(u, v).cross(surface.vder(u, v));
            assert!(normal.dot(middle) > 0., "irregular at {u} {v}");
            let ends = [u, v].into_iter().filter(|&t| t == 0. || t == 1.).count();
            area += normal.magnitude() / 3600. * 0.5_f64.powi(ends as i32);
        }
    }

    let boundary = surface.splitted_boundary();
    let vertices: Vec<_> = (boundary.iter())
        .map(|curve| Vertex::new(curve.front()))
        .collect();
    let wire: Wire = (boundary.into_iter().enumerate())
        .map(|(i, curve)| {
            let ends = [&vertices[i], &vertices[(i + 1) % 4]];
            Edge::new(ends[0], ends[1], Curve::BSplineCurve(curve))
        })
        .collect();
    let face = Face::new(
        vec![wire],
        Surface::NurbsSurface(NurbsSurface::from(surface)),
    );
    let shell: Shell = vec![face].into();
    let mesh = shell.triangulation(TOL)[0]
        .surface()
        .expect("the patch was not meshed");

    let mut meshed_area = 0.;
    for triangle in mesh.faces().triangle_iter() {
        let [p, q, r] = triangle.map(|v| mesh.positions()[v.pos]);
        let normal = (q - p).cross(r - p);
        let outward: Vector3 = triangle
            .iter()
            .map(|v| mesh.normals()[v.nor.unwrap()])
            .sum();
        assert!(normal.dot(outward) >= 0., "folded triangle");
        meshed_area += normal.magnitude() / 2.;
    }
    assert!(
        (meshed_area / area - 1.).abs() < 0.01,
        "area {meshed_area}, expected {area}"
    );
    for uv in mesh.uv_coords() {
        let outside = (uv.x - 0.5).abs().max((uv.y - 0.5).abs()) - 0.5;
        assert!(outside < 1e-6, "meshed outside the domain: {uv:?}");
    }
    mesh
}

#[test]
fn folded_triangles_do_not_refine_the_whole_patch() {
    for points in [
        [
            [-0.6, 0.1, -0.1],
            [0.3, 0.9, 0.7],
            [0.6, 2.3, 0.6],
            [3.4, 0.7, 0.6],
            [0.4, 1.8, 0.6],
            [2.2, 1.6, -0.2],
            [3.1, -0.1, 0.5],
            [3.7, 1.2, 0.6],
            [4.6, 1.7, -0.5],
        ],
        [
            [0.0, 0.0, 0.0],
            [0.94, 0.05, 0.0],
            [-0.7, 2.0, 0.2],
            [0.5, 0.0, 0.0],
            [4.1, 1.4, 0.2],
            [4.3, 1.4, -0.4],
            [10.4, 0.4, -0.1],
            [8.9, 1.7, -0.5],
            [9.9, 2.2, 0.0],
        ],
    ] {
        let count = mesh(points).faces().triangle_iter().count();
        assert!(count < 1000, "{count} triangles");
    }
}

#[test]
fn boundary_next_to_a_fold_is_found_inside_the_domain() {
    mesh([
        [0.0, 0.0, 0.0],
        [0.98, 0.08, 0.0],
        [-1.2, 1.9, -0.2],
        [0.54, 0.0, 0.0],
        [1.3, 1.1, -0.1],
        [1.9, 2.8, 0.7],
        [5.1, -0.4, 0.6],
        [6.0, 1.4, 0.3],
        [5.0, 1.8, 0.2],
    ]);
}
