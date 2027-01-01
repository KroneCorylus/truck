use super::*;
use std::f64::consts::{PI, TAU};

fn mesh(positions: Vec<Point3>, faces: Faces) -> PolygonMesh {
    let attributes = StandardAttributes {
        positions,
        ..Default::default()
    };
    PolygonMesh::new(attributes, faces)
}

/// The cube from -1 to 1. Its faces are single quads, so a ray to a corner or to the middle of a
/// face runs through edges or diagonals.
fn cube() -> PolygonMesh {
    let corner = |i: usize| Point3::new(sign(i & 1), sign(i >> 1 & 1), sign(i >> 2 & 1));
    let faces = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    mesh((0..8).map(corner).collect(), Faces::from_iter(faces))
}

fn sign(bit: usize) -> f64 { 2.0 * bit as f64 - 1.0 }

/// A torus about z with the radii 1 and 0.4, whose vertices lie on the exact surface.
fn ring(around: usize, across: usize) -> PolygonMesh {
    let position = |i: usize, j: usize| {
        let (sin, cos) = (TAU * i as f64 / around as f64).sin_cos();
        let (height, reach) = (TAU * j as f64 / across as f64).sin_cos();
        let r = 1.0 + 0.4 * reach;
        Point3::new(r * cos, r * sin, 0.4 * height)
    };
    let index = |i: usize, j: usize| (i % around) * across + j % across;
    let grid = (0..around).flat_map(|i| (0..across).map(move |j| (i, j)));
    let faces = grid.clone().flat_map(|(i, j)| {
        let [a, b, c, d] =
            [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(i, j)| index(i, j));
        [[a, b, c], [a, c, d]]
    });
    mesh(
        grid.clone().map(|(i, j)| position(i, j)).collect(),
        Faces::from_iter(faces),
    )
}

fn moved(mesh: &PolygonMesh, matrix: Matrix4) -> PolygonMesh {
    let mut mesh = mesh.clone();
    let positions = mesh.positions_mut().iter_mut();
    positions.for_each(|p| *p = matrix.transform_point(*p));
    mesh
}

/// Sizes down to edges of a nanometer, turns and, as far as rounding allows, shifts.
fn placements() -> Vec<Matrix4> {
    let axis = Vector3::new(0.3, -0.5, 0.8).normalize();
    let sizes = [1e6, 1.0, 1e-2, 1e-3, 1e-4, 1e-9];
    let turns = [0.0, 0.7, 2.0].map(|t| Matrix4::from_axis_angle(axis, Rad(t)));
    let shifts = [Vector3::zero(), Vector3::new(30.0, -7.0, 11.0)];
    let place = |size: f64, turn: Matrix4, shift: Vector3| {
        Matrix4::from_translation(shift * size) * turn * Matrix4::from_scale(size)
    };
    sizes
        .into_iter()
        .flat_map(|size| turns.map(|turn| shifts.map(|shift| place(size, turn, shift))))
        .flatten()
        .collect()
}

fn directions(count: usize) -> impl Iterator<Item = Vector3> {
    (0..count).map(|i| hash::take_one_unit(Point3::new(i as f64, 0.5, -2.0)))
}

/// Checks the count along `direction`, which is turned and scaled with the mesh, its opposite and
/// the same rays through the inverted mesh.
fn assert_count(
    mesh: &PolygonMesh,
    matrix: Matrix4,
    point: Point3,
    direction: Vector3,
    expected: isize,
) {
    let (placed, inverse) = (moved(mesh, matrix), moved(&mesh.inverse(), matrix));
    let p = matrix.transform_point(point);
    let d = matrix.transform_vector(direction);
    for d in [d, -d, d.normalize() * 1e-5] {
        let found = [&placed, &inverse].map(|mesh| mesh.signed_crossing_faces(p, d));
        let context = format!("{point:?} along {direction:?} in {matrix:?}");
        assert_eq!(found, [expected, -expected], "{context}");
    }
}

#[test]
fn small_bodies_have_an_inside() {
    let (cube, ring) = (cube(), ring(40, 24));
    for matrix in placements() {
        let [cube, ring] = [&cube, &ring].map(|mesh| moved(mesh, matrix));
        // The chords of the ring cut off less than 0.02 of its radius.
        for i in 0..40 {
            let (sin, cos) = (TAU * i as f64 / 40.0 + 0.3).sin_cos();
            for (radius, height) in [
                (1.0, 0.0),
                (1.3, 0.1),
                (0.75, -0.2),
                (0.0, 0.0),
                (1.0, 0.45),
                (1.3, 0.3),
            ] {
                let point = Point3::new(radius * cos, radius * sin, height);
                let expected = f64::hypot(radius - 1.0, height) < 0.38;
                assert_eq!(
                    ring.inside(matrix.transform_point(point)),
                    expected,
                    "{point:?}"
                );
            }
            for size in [0.99, 1.01] {
                let u = hash::take_one_unit(Point3::new(i as f64, 3.0, 1.0));
                let point = Point3::from_vec(u / u.x.abs().max(u.y.abs()).max(u.z.abs()) * size);
                assert_eq!(
                    cube.inside(matrix.transform_point(point)),
                    size < 1.0,
                    "{point:?}"
                );
            }
        }
    }
}

#[test]
fn rays_through_edges_and_corners_cross_once() {
    let cube = cube();
    let steps = [-1.0, 0.0, 1.0];
    let all = || {
        steps.into_iter().flat_map(move |x| {
            steps
                .into_iter()
                .flat_map(move |y| steps.map(|z| Vector3::new(x, y, z)))
        })
    };
    for matrix in placements() {
        // From the center, these run through the corners, the edges and the diagonals of the faces.
        for direction in all().filter(|d| d.magnitude2() > 0.0) {
            assert_count(&cube, matrix, Point3::origin(), direction, 1);
            // From outside, they come from beyond a corner, an edge or a face and go on through it.
            assert_count(
                &cube,
                matrix,
                Point3::from_vec(-3.0 * direction),
                direction,
                0,
            );
        }
    }
}

#[test]
fn rays_within_a_face_do_not_cross_it() {
    let cube = cube();
    // In the plane of the top and outside it: towards it, along an edge, through a corner and past it.
    for (point, direction) in [
        (Point3::new(-3.0, 0.2, 1.0), Vector3::unit_x()),
        (Point3::new(-3.0, 1.0, 1.0), Vector3::unit_x()),
        (Point3::new(-3.0, -3.0, 1.0), Vector3::new(1.0, 1.0, 0.0)),
        (Point3::new(-3.0, -1.0, 1.0), Vector3::new(1.0, 2.0, 0.0)),
        (Point3::new(-3.0, 0.3, 1.0), Vector3::new(1.0, 5.0, 0.0)),
    ] {
        for matrix in placements() {
            assert_count(&cube, matrix, point, direction, 0);
        }
    }
}

#[test]
fn slivers_and_degenerate_triangles_do_not_count() {
    // A tetrahedron with its face opposite the origin cut along lines that nearly or fully coincide.
    for height in [0.0, 1e-300, 1e-17, 1e-13, 1e-9, 1e-5] {
        let corners = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let mut positions: Vec<_> = corners.map(|[x, y, z]| Point3::new(x, y, z)).to_vec();
        let middle = Point3::new(0.5, 0.5, 0.0);
        positions.push(middle + Vector3::new(-0.5, -0.5, 1.0) * height);
        positions.push(positions[3]);
        let faces = [
            [0, 2, 1],
            [0, 1, 3],
            [0, 3, 2],
            [1, 4, 3],
            [4, 2, 3],
            [1, 2, 4],
            [3, 5, 2],
            [3, 2, 5],
        ];
        let body = mesh(positions, Faces::from_iter(faces));
        for matrix in placements() {
            let (inside, outside) = (Point3::new(0.2, 0.3, 0.1), Point3::new(0.6, 0.6, 0.1));
            let aimed = [
                middle - inside,
                Point3::new(0.0, 0.0, 1.0) - inside,
                Vector3::new(1.0, -1.0, 0.0),
            ];
            for direction in directions(20).chain(aimed) {
                assert_count(&body, matrix, inside, direction, 1);
                assert_count(&body, matrix, outside, direction, 0);
            }
        }
    }
}

#[test]
fn a_single_triangle_counts_by_its_side() {
    let triangle = mesh(
        vec![
            Point3::new(1.0, 0.0, 2.0),
            Point3::new(0.0, 1.0, 2.0),
            Point3::new(-1.0, -1.0, 2.0),
        ],
        Faces::from_iter([[0, 1, 2]]),
    );
    for matrix in placements() {
        let count = |point: Point3, direction: Vector3| {
            let (p, d) = (
                matrix.transform_point(point),
                matrix.transform_vector(direction),
            );
            moved(&triangle, matrix).signed_crossing_faces(p, d)
        };
        let (low, high) = (Point3::new(0.1, 0.1, 0.0), Point3::new(0.1, 0.1, 5.0));
        assert_eq!(count(low, Vector3::unit_z()), 1);
        assert_eq!(count(high, -Vector3::unit_z()), -1);
        assert_eq!(count(low, -Vector3::unit_z()), 0);
        assert_eq!(count(high, Vector3::unit_z()), 0);
        assert_eq!(count(Point3::new(0.9, 0.9, 0.0), Vector3::unit_z()), 0);
        // A slope of 1e-4 to its plane crosses it as well.
        assert_eq!(
            count(
                Point3::new(-9.9, 0.1, 2.0 - 1e-3),
                Vector3::new(1.0, 0.0, 1e-4)
            ),
            1
        );
        assert_eq!(
            count(
                Point3::new(-9.9, 0.1, 2.0 - 1e-3),
                Vector3::new(1.0, 0.0, 2e-4)
            ),
            0
        );
    }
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

#[test]
fn counts_agree_with_solid_angles() {
    // Linked rings, one of them inverted, and a cube around them enclose points -1 to 2 times.
    let turn = Matrix4::from_translation(Vector3::unit_x()) * Matrix4::from_angle_x(Rad(PI / 2.0));
    let mut all = ring(60, 30);
    all.merge(moved(&ring(60, 30), turn).inverse());
    all.merge(moved(&cube(), Matrix4::from_scale(1.2)));
    let mut seen = std::collections::BTreeSet::new();
    for matrix in placements() {
        let placed = moved(&all, matrix);
        for (i, u) in directions(150).enumerate() {
            let point = matrix.transform_point(Point3::from_vec(u * (0.01 * i as f64 + 0.1)));
            let expected = winding(&placed, point);
            assert!((expected - expected.round()).abs() < 1e-6);
            let expected = expected.round() as isize;
            for direction in [u, -u, hash::take_one_unit(point)] {
                assert_eq!(
                    placed.signed_crossing_faces(point, direction),
                    expected,
                    "{i} in {matrix:?}"
                );
            }
            seen.insert(expected);
        }
    }
    assert!(seen.len() >= 3, "{seen:?}");
}
