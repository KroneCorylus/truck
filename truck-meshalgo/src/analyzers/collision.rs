use super::*;
use array_macro::array;
use std::ops::ControlFlow;

/// Find collisions between two polygon meshes and extract interference lines.
///
/// # Details
///
/// The algorithm for mesh extraction is as follows.
/// All the triangles are projected toward the axis to form intervals.
/// By looking at the overlap of these intervals, we can narrow down the interfering triangles.
/// The overlap of the intervals is obtained by sorting the endpoints.
///
/// # Remarks
///
/// We see that the surfaces that are in contact are not interfering with each other.
/// Therefore, polygon meshes included in one plane are not interfering.
pub trait Collision {
    /// If `self` and `other` collide, then returns only one interference line.
    /// Otherwise, returns `None`.
    fn collide_with(&self, other: &PolygonMesh) -> Option<(Point3, Point3)>;
    /// Extract all interference lines between `self` and `other`.
    /// # Remarks
    /// The results is not arranged so that included lines make continuous maximal polyline curve.
    fn extract_interference(&self, other: &PolygonMesh) -> Vec<(Point3, Point3)>;
}

impl Collision for PolygonMesh {
    #[inline(always)]
    fn collide_with(&self, other: &PolygonMesh) -> Option<(Point3, Point3)> {
        are_colliding(self, other)
    }
    #[inline(always)]
    fn extract_interference(&self, other: &PolygonMesh) -> Vec<(Point3, Point3)> {
        collision(self, other)
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum EndPointType {
    Front,
    Back,
}

#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
struct EndPoint {
    entity: f64,
    r#type: EndPointType,
    segnum: usize,
    index: usize,
}

impl EndPoint {
    #[inline(always)]
    fn new(entity: f64, r#type: EndPointType, segnum: usize, index: usize) -> EndPoint {
        EndPoint {
            entity,
            r#type,
            segnum,
            index,
        }
    }
    #[inline(always)]
    fn from_seg(seg: (f64, f64), segnum: usize, index: usize) -> [EndPoint; 2] {
        [
            EndPoint::new(seg.0, EndPointType::Front, segnum, index),
            EndPoint::new(seg.1, EndPointType::Back, segnum, index),
        ]
    }
}

fn tri_to_seg(tri: [Point3; 3], unit: Vector3) -> (f64, f64) {
    let a = tri[0].to_vec().dot(unit);
    let b = tri[1].to_vec().dot(unit);
    let c = tri[2].to_vec().dot(unit);
    (f64::min(f64::min(a, b), c), f64::max(f64::max(a, b), c))
}

fn endpoints(
    tris: &[[Point3; 3]],
    segnum: usize,
    unit: Vector3,
) -> impl Iterator<Item = EndPoint> + '_ {
    tris.iter()
        .enumerate()
        .filter(|(_, tri)| !is_flat(tri))
        .flat_map(move |(i, tri)| EndPoint::from_seg(tri_to_seg(*tri, unit), segnum, i))
}

fn sorted_endpoints(tris0: &[[Point3; 3]], tris1: &[[Point3; 3]], unit: Vector3) -> Vec<EndPoint> {
    let mut res: Vec<EndPoint> = endpoints(tris0, 0, unit)
        .chain(endpoints(tris1, 1, unit))
        .collect();
    res.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Greater));
    res
}

fn disjoint_bdbs(bdb0: &BoundingBox<Point3>, bdb1: &BoundingBox<Point3>) -> bool {
    bdb0.max()[0] < bdb1.min()[0]
        || bdb1.max()[0] < bdb0.min()[0]
        || bdb0.max()[1] < bdb1.min()[1]
        || bdb1.max()[1] < bdb0.min()[1]
        || bdb0.max()[2] < bdb1.min()[2]
        || bdb1.max()[2] < bdb0.min()[2]
}

/// Whether `tri` is too thin to have a plane. If its sides are up to 1 long, that is when its
/// height is at most `TOLERANCE`.
fn is_flat(tri: &[Point3; 3]) -> bool {
    let [a, b, c] = [tri[1] - tri[0], tri[2] - tri[1], tri[0] - tri[2]];
    let longest2 = a.magnitude2().max(b.magnitude2()).max(c.magnitude2());
    a.cross(b).magnitude2() <= TOLERANCE2 * longest2.min(1.0)
}

/// Where `seg` crosses `tri`, which must not be flat.
fn collide_seg_triangle(seg: [Point3; 2], tri: [Point3; 3], precise: bool) -> Option<Point3> {
    let ab = tri[1] - tri[0];
    let bc = tri[2] - tri[1];
    let ca = tri[0] - tri[2];
    let nor = ab.cross(ca);
    let ap = seg[0] - tri[0];
    let aq = seg[1] - tri[0];
    let dotapnor = ap.dot(nor);
    let dotaqnor = aq.dot(nor);
    // A shared edge may land just off the other triangle's plane through rounding.
    // Classify its endpoints by distance before rejecting a same-side segment.
    let scale = seg
        .iter()
        .chain(&tri)
        .map(|p| p.to_vec().magnitude())
        .fold(1.0, f64::max);
    let roundoff = 64.0 * f64::EPSILON * scale;
    let area = nor.magnitude();
    let tolerance = if precise { roundoff } else { TOLERANCE } * area;
    let h = match (dotapnor.abs() < tolerance, dotaqnor.abs() < tolerance) {
        (true, true) => return None,
        (true, false) => seg[0],
        (false, true) => seg[1],
        (false, false) if dotapnor * dotaqnor > 0.0 => return None,
        (false, false) => seg[0] + dotapnor / (dotapnor - dotaqnor) * (seg[1] - seg[0]),
    };
    // The edge tests scale with the edge length and normal, so allow the same roundoff
    // distance as the plane test. A wider margin joins faces separated by a real gap.
    let margin = |edge: Vector3| {
        let length = edge.magnitude();
        // As a margin, `TOLERANCE2` is a distance that grows as the triangle shrinks. Around a
        // small one the distance itself is at most `TOLERANCE2` or roundoff.
        let least = TOLERANCE2.min(TOLERANCE2.max(roundoff) * area * length);
        if precise {
            least.max(tolerance * length)
        } else {
            least
        }
    };
    if f64::signum(ab.cross(nor).dot(h - tri[0]) + margin(ab))
        + f64::signum(bc.cross(nor).dot(h - tri[1]) + margin(bc))
        + f64::signum(ca.cross(nor).dot(h - tri[2]) + margin(ca))
        >= 2.0
    {
        Some(h)
    } else {
        None
    }
}

fn collide_triangles(tri0: [Point3; 3], tri1: [Point3; 3]) -> Option<(Point3, Point3)> {
    collide_triangles_with_precision(tri0, tri1, false)
}

fn collide_triangles_with_precision(
    tri0: [Point3; 3],
    tri1: [Point3; 3],
    precise: bool,
) -> Option<(Point3, Point3)> {
    let mut tuple = (None, None);
    [
        collide_seg_triangle([tri0[0], tri0[1]], tri1, precise),
        collide_seg_triangle([tri0[1], tri0[2]], tri1, precise),
        collide_seg_triangle([tri0[2], tri0[0]], tri1, precise),
        collide_seg_triangle([tri1[0], tri1[1]], tri0, precise),
        collide_seg_triangle([tri1[1], tri1[2]], tri0, precise),
        collide_seg_triangle([tri1[2], tri1[0]], tri0, precise),
    ]
    .into_iter()
    .for_each(|pt| match tuple {
        (None, _) => tuple.0 = pt,
        (Some(_), None) => tuple.1 = pt,
        (Some(ref mut p), Some(ref mut q)) => {
            if let Some(pt) = pt {
                let dist0 = pt.distance2(*p);
                let dist1 = pt.distance2(*q);
                let dist2 = p.distance2(*q);
                if dist2 < dist0 {
                    *q = pt;
                } else if dist2 < dist1 {
                    *p = pt;
                }
            }
        }
    });
    match tuple {
        (Some(a), Some(b)) => Some((a, b)),
        _ => None,
    }
}

fn make_pos_tri(poly: &PolygonMesh, face: [StandardVertex; 3]) -> [Point3; 3] {
    array![i => poly.positions()[face[i].pos]; 3]
}

/// The triangles of `poly`, degenerate ones included, so that indices follow the faces.
fn triangles(poly: &PolygonMesh) -> Vec<[Point3; 3]> {
    poly.faces()
        .triangle_iter()
        .map(|face| make_pos_tri(poly, face))
        .collect()
}

/// Calls `f` on the pairs of triangles, one of each mesh, whose bounding boxes overlap, in the
/// order of a sweep along one axis, until `f` breaks.
fn for_each_close_pair(
    poly0: &PolygonMesh,
    poly1: &PolygonMesh,
    mut f: impl FnMut([Point3; 3], [Point3; 3]) -> ControlFlow<()>,
) {
    let unit = match poly0.positions().first() {
        Some(point) => hash::take_one_unit(*point),
        None => return,
    };
    let tris = [triangles(poly0), triangles(poly1)];
    let boxes = tris.each_ref().map(|tris| {
        tris.iter()
            .map(|tri| tri.iter().collect::<BoundingBox<Point3>>())
            .collect::<Vec<_>>()
    });
    // A triangle outside the box of the other mesh meets none of its triangles. It still takes
    // part in the sweep, since the order of the pairs decides how the segments are joined.
    let hulls: [BoundingBox<Point3>; 2] =
        [poly0, poly1].map(|poly| poly.positions().iter().collect());
    let near: [Vec<bool>; 2] = [0, 1].map(|s| {
        boxes[s]
            .iter()
            .map(|bdb| !disjoint_bdbs(bdb, &hulls[1 - s]))
            .collect()
    });
    let mut current = [Vec::<usize>::new(), Vec::<usize>::new()];
    for EndPoint {
        r#type,
        segnum,
        index,
        ..
    } in sorted_endpoints(&tris[0], &tris[1], unit)
    {
        match r#type {
            EndPointType::Front => {
                current[segnum].push(index);
                if !near[segnum][index] {
                    continue;
                }
                let other = 1 - segnum;
                for &i in &current[other] {
                    let [i0, i1] = if segnum == 0 { [index, i] } else { [i, index] };
                    if near[other][i]
                        && !disjoint_bdbs(&boxes[0][i0], &boxes[1][i1])
                        && f(tris[0][i0], tris[1][i1]).is_break()
                    {
                        return;
                    }
                }
            }
            EndPointType::Back => {
                let i = current[segnum]
                    .iter()
                    .position(|idx| *idx == index)
                    .unwrap();
                current[segnum].swap_remove(i);
            }
        }
    }
}

/// Interference with only roundoff-sized plane-distance classification.
/// Unlike the model-space contact margin of [`Collision::extract_interference`], this
/// preserves thin triangle crossings for subsequent exact-surface projection.
pub fn precise_interference(poly0: &PolygonMesh, poly1: &PolygonMesh) -> Vec<(Point3, Point3)> {
    let mut lines = Vec::new();
    for_each_close_pair(poly0, poly1, |tri0, tri1| {
        lines.extend(collide_triangles_with_precision(tri0, tri1, true));
        ControlFlow::Continue(())
    });
    lines
}

fn collision(poly0: &PolygonMesh, poly1: &PolygonMesh) -> Vec<(Point3, Point3)> {
    let mut lines = Vec::new();
    for_each_close_pair(poly0, poly1, |tri0, tri1| {
        lines.extend(collide_triangles(tri0, tri1));
        ControlFlow::Continue(())
    });
    lines
}

fn are_colliding(poly0: &PolygonMesh, poly1: &PolygonMesh) -> Option<(Point3, Point3)> {
    let mut line = None;
    for_each_close_pair(poly0, poly1, |tri0, tri1| {
        line = collide_triangles(tri0, tri1);
        match line {
            Some(_) => ControlFlow::Break(()),
            None => ControlFlow::Continue(()),
        }
    });
    line
}

#[test]
fn triangle_seams_survive_roundoff_without_turning_coplanar_faces_into_crossings() {
    for scale in [0.1, 1.0, 1000.0] {
        let plane = [
            Point3::new(0.0, 0.0, 10.0),
            Point3::new(scale, 0.0, 10.0),
            Point3::new(0.0, scale, 10.0),
        ];
        for offset in [-1.0e-14, 0.0, 1.0e-14] {
            let seam = [
                Point3::new(0.0, 0.0, 10.0 + offset),
                Point3::new(scale, 0.0, 10.0 + offset),
                Point3::new(0.0, 0.0, 10.0 + scale),
            ];
            for (first, second) in [(plane, seam), (seam, plane)] {
                let (a, b) = collide_triangles(first, second).unwrap();
                assert!((a.distance(b) - scale).abs() < TOLERANCE);
            }
        }
        assert!(collide_triangles(plane, plane).is_none());
        let above = plane.map(|p| p + Vector3::unit_z() * (2.0 * TOLERANCE));
        assert!(collide_triangles(plane, above).is_none());
    }
}

#[test]
fn precise_seam_on_a_split_face_keeps_both_pieces() {
    // The face diagonal crosses the seam, and roundoff puts the crossing just off the seam.
    for scale in [0.001, 0.1, 1.0, 10.0] {
        let p = |x, y, z| Point3::new(x, y, z) * scale;
        let face = [
            [p(100., 100., 40.), p(0., 0., 40.), p(100., 0., 40.)],
            [p(0., 100., 40.), p(0., 0., 40.), p(100., 100., 40.)],
        ];
        let seam = [
            p(30., 70., 40.),
            p(30., 20., 40.),
            p(29.210171606315285, 70., 37.88530335792049),
        ];
        let length: f64 = face
            .iter()
            .filter_map(|&tri| collide_triangles_with_precision(tri, seam, true))
            .map(|(a, b)| a.distance(b))
            .sum();
        assert!((length - 50. * scale).abs() < 1.0e-9 * scale, "{scale}");
    }
}

#[test]
fn precise_edge_contact_rejects_a_near_miss_at_every_scale() {
    for scale in [10.0, 100.0, 10000.0] {
        let p = |x, y, z| Point3::new(x, y, z) * scale;
        let tri = [p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.)];
        let hits = |y| {
            let seg = [p(0.3, y, -1.), p(0.3, y, 1.)];
            collide_seg_triangle(seg, tri, true).is_some()
        };
        assert!(hits(1.0e-13) && hits(0.0) && hits(-1.0e-14), "{scale}");
        assert!(!hits(-1.0e-13), "{scale}");
    }
}

#[test]
fn small_triangles_cross_within_their_edges() {
    for scale in [1.0, 1.0e-2, 2.0e-3, 1.0e-3, 1.0e-4] {
        let p = |x, y, z| Point3::new(x, y, z) * scale;
        let tri = [p(0., 0., 0.), p(1., 0., 0.), p(0., 1., 0.)];
        // It stands on y = y0 and crosses the plane of `tri` from x = -1 to 1.
        let upright = |y: f64| [p(-1., y, -1.), p(1., y, -1.), p(0., y, 1.)];
        for precise in [false, true] {
            let cross = |y| collide_triangles_with_precision(tri, upright(y), precise);
            let (a, b) = cross(0.3).unwrap();
            assert!(
                (a.distance(b) - 0.5 * scale).abs() < 1.0e-9 * scale,
                "{scale}"
            );
            // Without `precise`, points up to `TOLERANCE` from a plane lie on it.
            let gap = if precise {
                1.0e-6 * scale
            } else {
                2.0 * TOLERANCE
            };
            assert!(cross(-gap / scale).is_none(), "{scale}");
            assert!(cross(1.0 + gap / scale).is_none(), "{scale}");
        }
    }
}

#[test]
fn a_thin_triangle_is_flat_at_every_rotation_or_at_none() {
    let cut = |base: f64, height: f64, normal: Vector3| {
        let z = normal.normalize();
        let x = z.cross(Vector3::new(0.3, -0.5, 0.1)).normalize();
        let turn = Matrix3::from_cols(x, z.cross(x), z);
        let mesh = |tri: [[f64; 3]; 3]| {
            let positions = tri
                .iter()
                .map(|p| Point3::from_vec(turn * Vector3::from(*p)))
                .collect();
            let attributes = StandardAttributes {
                positions,
                ..Default::default()
            };
            PolygonMesh::new(attributes, [[0, 1, 2]].into_iter().collect())
        };
        let thin = mesh([[0., 0., 0.], [base, 0., 0.], [0.5 * base, height, 0.]]);
        // It crosses the thin one where that is half as high.
        let [x, s] = [0.25 * base, base];
        let across = mesh([[x, -s, -s], [x, s, -s], [x, 0., s]]);
        [(&thin, &across), (&across, &thin)].map(|(a, b)| {
            let lines = precise_interference(a, b);
            lines.iter().map(|(p, q)| p.distance(*q)).sum::<f64>()
        })
    };
    for base in [1.0e-4, 1.0e-3, 1.0e-2, 1.0] {
        for normal in [[0., 0., 1.], [1., 1., 1.], [0., 1., -1.], [-3., 1., 2.]] {
            let height = 1.3 * TOLERANCE;
            for length in cut(base, height, normal.into()) {
                assert!(
                    (length - 0.5 * height).abs() < 1.0e-3 * height,
                    "{length} at {base}, {normal:?}"
                );
            }
            assert_eq!(cut(base, 0.9 * TOLERANCE, normal.into()), [0.0; 2]);
        }
    }
}

#[test]
fn small_triangles_far_from_the_origin_leave_no_gap_between_them() {
    for (size, far) in [
        (1.0e-2, 1.0),
        (1.0e-3, 1.0e5),
        (1.0e-2, 1.0e5),
        (0.1, 1.0e5),
    ] {
        let center = Point3::new(far, -0.7 * far, 0.4 * far);
        for i in 0..1000 {
            let t = i as f64;
            let turn = Matrix3::from_angle_x(Rad(t)) * Matrix3::from_angle_y(Rad(0.7 * t));
            let p = |x: f64, y: f64, z: f64| center + turn * (Vector3::new(x, y, z) * size);
            let [a, b] = [p(-1., 0., 0.), p(1., 0., 0.)];
            let fold = [[a, b, p(0., 1., 2.)], [b, a, p(0., -1., 2.)]];
            // It passes through the edge `ab`.
            let x = 0.8 * t.sin();
            let seg = [p(x, -0.3, -1.), p(x, 0.3, 1.)];
            for precise in [false, true] {
                let hit = |&tri: &[Point3; 3]| collide_seg_triangle(seg, tri, precise).is_some();
                assert!(fold.iter().any(hit), "{size} at {far}, {precise}, {i}");
            }
        }
    }
}

#[test]
fn collide_triangles_test() {
    let tri0 = [
        Point3::origin(),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    ];
    let tri1 = [
        Point3::new(0.0, 0.0, -1.0),
        Point3::new(-1.0, -1.0, 1.0),
        Point3::new(1.0, 1.0, 1.0),
    ];
    assert!(collide_triangles(tri0, tri1).is_some());
    let tri0 = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    ];
    let tri1 = [
        Point3::new(0.0, 0.0, 0.5),
        Point3::new(1.0, 0.0, 1.0),
        Point3::new(1.0, 1.0, 1.0),
    ];
    assert!(collide_triangles(tri0, tri1).is_none());
}

#[test]
fn sweep_finds_every_crossing_pair() {
    let n = 20;
    let positions = (0..=n)
        .flat_map(|i| {
            (0..=n).map(move |j| {
                let (x, y) = (i as f64 / n as f64, j as f64 / n as f64);
                Point3::new(10.0 * x - 5.0, 10.0 * y - 5.0, 0.0)
            })
        })
        .collect();
    let idx = |i: usize, j: usize| i * (n + 1) + j;
    let faces: Faces = (0..n)
        .flat_map(|i| {
            (0..n).flat_map(move |j| {
                [
                    [idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)],
                    [idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)],
                ]
            })
        })
        .collect();
    let grid = PolygonMesh::new(
        StandardAttributes {
            positions,
            ..Default::default()
        },
        faces,
    );
    let c = Point3::new(0.3, 0.1, 0.05);
    let octahedron = PolygonMesh::new(
        StandardAttributes {
            positions: [
                Vector3::unit_x(),
                -Vector3::unit_x(),
                Vector3::unit_y(),
                -Vector3::unit_y(),
                Vector3::unit_z(),
                -Vector3::unit_z(),
            ]
            .map(|v| c + 0.7 * v)
            .to_vec(),
            ..Default::default()
        },
        [
            [0, 2, 4],
            [2, 1, 4],
            [1, 3, 4],
            [3, 0, 4],
            [2, 0, 5],
            [1, 2, 5],
            [3, 1, 5],
            [0, 3, 5],
        ]
        .into_iter()
        .collect(),
    );
    let all_pairs = |poly0: &PolygonMesh, poly1: &PolygonMesh| {
        let proper = |tri: &&[Point3; 3]| !(tri[1] - tri[0]).cross(tri[2] - tri[0]).so_small();
        let tris1 = triangles(poly1);
        triangles(poly0)
            .iter()
            .filter(proper)
            .flat_map(|tri0| {
                tris1.iter().filter(proper).filter_map(|tri1| {
                    let bdb0 = tri0.iter().collect();
                    let bdb1 = tri1.iter().collect();
                    match disjoint_bdbs(&bdb0, &bdb1) {
                        true => None,
                        false => collide_triangles(*tri0, *tri1),
                    }
                })
            })
            .collect::<Vec<_>>()
    };
    let sorted = |lines: Vec<(Point3, Point3)>| {
        let mut keys: Vec<[f64; 6]> = lines
            .iter()
            .map(|(a, b)| [a.x, a.y, a.z, b.x, b.y, b.z])
            .collect();
        keys.sort_by(|a, b| a.partial_cmp(b).unwrap());
        keys
    };
    for (poly0, poly1) in [(&grid, &octahedron), (&octahedron, &grid)] {
        let expected = all_pairs(poly0, poly1);
        assert!(!expected.is_empty());
        assert_eq!(sorted(poly0.extract_interference(poly1)), sorted(expected));
        assert!(poly0.collide_with(poly1).is_some());
    }
}
