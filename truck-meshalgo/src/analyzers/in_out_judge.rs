use super::*;

/// A ray from `origin`, with the axis of space that it follows most last in `axes`.
#[derive(Clone, Copy, Debug)]
struct Ray {
    origin: Point3,
    axes: [usize; 3],
    slopes: [f64; 2],
    forward: f64,
}

impl Ray {
    fn new(origin: Point3, direction: Vector3) -> Self {
        let size = direction.map(f64::abs);
        let main = match size.x > size.y && size.x > size.z {
            true => 0,
            false if size.y > size.z => 1,
            false => 2,
        };
        let forward = direction[main].signum();
        let [mut i, mut j] = [(main + 1) % 3, (main + 2) % 3];
        if forward < 0.0 {
            std::mem::swap(&mut i, &mut j);
        }
        Self {
            origin,
            axes: [i, j, main],
            slopes: [i, j].map(|k| direction[k] / direction[main]),
            forward,
        }
    }

    /// Two right-handed coordinates across the ray, which are zero on it, and one along it.
    fn place(self, point: Point3) -> Vector3 {
        let v = point - self.origin;
        let [x, y, z] = self.axes.map(|k| v[k]);
        let [a, b] = self.slopes;
        Vector3::new(x - a * z, y - b * z, z * self.forward)
    }

    /// The sign of the product of the ray and the normal of the triangle if they cross, or else 0.
    ///
    /// Every comparison is between numbers of one edge that do not depend on the triangle or the
    /// direction of the edge. So the triangles around an edge or a corner agree on which of them
    /// a ray through it crosses, whatever their size and their angle to the ray.
    fn crossing(self, triangle: [Point3; 3]) -> isize {
        let p = triangle.map(|p| self.place(p));
        let above = p.map(|p| p.y > 0.0);
        let Some(lone) = (0..3).find(|&i| {
            let [next, last] = [above[(i + 1) % 3], above[(i + 2) % 3]];
            above[i] != next && next == last
        }) else {
            return 0;
        };
        // Where the edges pass the plane y = 0, times the positive height between their ends.
        let cut = |low: Vector3, high: Vector3| low * high.y - high * low.y;
        let [p, next, last] = [0, 1, 2].map(|i| p[(lone + i) % 3]);
        let [up, down] = match above[lone] {
            true => [cut(last, p), cut(next, p)],
            false => [cut(p, next), cut(p, last)],
        };
        let sign = isize::from(up.x > 0.0) - isize::from(down.x > 0.0);
        let ahead = (up.x * down.z - down.x * up.z) * sign as f64 > 0.0;
        if ahead {
            sign
        } else {
            0
        }
    }
}

/// whether a point is in a domain rounded by a closed polygon.
pub trait IncludingPointInDomain {
    /// Count signed number of faces crossing ray with origin `point` and direction `ray_direction`.
    /// Counter increase if the dot product of the ray and the normal of a face is positive,
    /// and decrease if it is negative.
    ///
    /// For a closed mesh this is how often it encloses `point`, also if the ray runs through edges
    /// and corners or within a face. It is undefined for a point on the mesh.
    ///
    /// # Examples
    /// ```
    /// use truck_meshalgo::prelude::*;
    /// let simplex = PolygonMesh::new(
    ///     StandardAttributes {
    ///         positions: vec![
    ///             Point3::new(0.0, 0.0, 0.0),
    ///             Point3::new(1.0, 0.0, 0.0),
    ///             Point3::new(0.0, 1.0, 0.0),
    ///             Point3::new(0.0, 0.0, 1.0),
    ///         ],
    ///         ..Default::default()
    ///     },
    ///     Faces::from_iter(vec![
    ///         [0, 2, 1],
    ///         [0, 1, 3],
    ///         [0, 3, 2],
    ///         [1, 2, 3],
    ///     ]),
    /// );
    ///
    /// assert_eq!(simplex.signed_crossing_faces(Point3::new(0.1, 0.1, 0.1), Vector3::unit_x()), 1);
    /// assert_eq!(simplex.signed_crossing_faces(Point3::new(-0.1, 0.1, 0.1), Vector3::unit_x()), 0);
    /// ```
    fn signed_crossing_faces(&self, point: Point3, ray_direction: Vector3) -> isize;
    /// whether `point` is in a domain rounded by a closed polygon.
    ///
    /// # Examples
    /// ```
    /// use truck_meshalgo::prelude::*;
    /// let simplex = PolygonMesh::new(
    ///     StandardAttributes {
    ///         positions: vec![
    ///             Point3::new(0.0, 0.0, 0.0),
    ///             Point3::new(1.0, 0.0, 0.0),
    ///             Point3::new(0.0, 1.0, 0.0),
    ///             Point3::new(0.0, 0.0, 1.0),
    ///         ],
    ///         ..Default::default()
    ///     },
    ///     Faces::from_iter(vec![
    ///         [0, 2, 1],
    ///         [0, 1, 3],
    ///         [0, 3, 2],
    ///         [1, 2, 3],
    ///     ]),
    /// );
    ///
    /// assert!(simplex.inside(Point3::new(0.1, 0.1, 0.1)));
    /// assert!(!simplex.inside(Point3::new(-0.1, 0.1, 0.1)));
    /// ```
    fn inside(&self, point: Point3) -> bool;
}

impl IncludingPointInDomain for PolygonMesh {
    fn signed_crossing_faces(&self, point: Point3, ray_direction: Vector3) -> isize {
        let ray = Ray::new(point, ray_direction);
        let crossing = |face: &[StandardVertex], i: usize| {
            ray.crossing([face[0], face[i - 1], face[i]].map(|v| self.positions()[v.pos]))
        };
        self.face_iter()
            .map(|face| (2..face.len()).map(|i| crossing(face, i)).sum::<isize>())
            .sum()
    }
    fn inside(&self, point: Point3) -> bool {
        let dir = hash::take_one_unit(point);
        self.signed_crossing_faces(point, dir) >= 1
    }
}

#[test]
fn inside100() {
    let positions = vec![
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 1.0),
    ];
    let faces: Faces = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]]
        .into_iter()
        .collect();
    let simplex = PolygonMesh::new(
        StandardAttributes {
            positions,
            ..Default::default()
        },
        faces,
    );

    for _ in 0..100 {
        assert!(simplex.inside(Point3::new(0.1, 0.1, 0.1)));
        assert!(!simplex.inside(Point3::new(-0.1, 0.1, 0.1)));
    }
}
