//! Rounds of different radii at corners whose walls lean, on convex solids and in pockets:
//! creases and pivots between edges at any angle.
//! Volumes and contacts come from the plane sections computed here, not from the kernel.

mod common;
use std::collections::{HashMap, HashSet};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

const TOL: f64 = 0.001;
const BLOCK: f64 = 60. * 60. * 10.;

/// A polygon with straight walls below it. Wall `i` starts at `outline[i]` and stays inside
/// `normal . x <= offset + slope * depth`.
struct Frustum {
    walls: Vec<(Vector2, f64, f64)>,
    height: f64,
}

/// The intersection of two lines `normal . x = offset`.
fn meet((n, a): (Vector2, f64), (m, b): (Vector2, f64)) -> Point2 {
    Point2::new(a * m.y - b * n.y, n.x * b - m.x * a) / (n.x * m.y - n.y * m.x)
}

fn area(ring: &[Point2]) -> f64 {
    let next = ring.iter().cycle().skip(1);
    let cross = |(p, q): (&Point2, &Point2)| p.x * q.y - p.y * q.x;
    ring.iter().zip(next).map(cross).sum::<f64>() / 2.
}

/// Integrates section areas over depth. The substitution removes the square root at the top.
fn integrate(height: f64, steps: usize, section: impl Fn(f64) -> f64) -> f64 {
    let h = height.sqrt() / steps as f64;
    (0..steps)
        .map(|i| (i as f64 + 0.5) * h)
        .map(|t| section(t * t) * 2. * t * h)
        .sum()
}

impl Frustum {
    fn new(outline: &[[f64; 2]], slopes: &[f64], height: f64) -> Self {
        let walls = (0..outline.len())
            .map(|i| {
                let (p, q) = (outline[i], outline[(i + 1) % outline.len()]);
                let (p, q) = (Vector2::from(p), Vector2::from(q));
                let along = (q - p).normalize();
                let normal = Vector2::new(along.y, -along.x);
                (normal, normal.dot(p), slopes[i])
            })
            .collect();
        Self { walls, height }
    }

    fn ring(&self, offset: impl Fn(usize) -> f64) -> Vec<Point2> {
        let n = self.walls.len();
        let line = |i: usize| (self.walls[i % n].0, offset(i % n));
        (0..n).map(|i| meet(line(i + n - 1), line(i))).collect()
    }

    /// The section at `depth` below the top. Walls with a radius are rounded.
    fn section(&self, radii: &[f64], depth: f64) -> Vec<Point2> {
        self.ring(|i| self.rounded(i, radii[i], depth))
    }

    /// Length of a wall's side of a section, negative where its neighbours cross.
    fn side(&self, wall: usize, section: &[Point2]) -> f64 {
        let normal = self.walls[wall].0;
        let next = section[(wall + 1) % section.len()];
        (next - section[wall]).dot(Vector2::new(-normal.y, normal.x))
    }

    /// Where the round on a wall ends below the top.
    fn depth(&self, wall: usize, radius: f64) -> f64 {
        let slope = self.walls[wall].2;
        radius * (1. - slope / slope.hypot(1.))
    }

    /// Where the wall ends at `depth` once a round of `radius` joins it to the top.
    fn rounded(&self, wall: usize, radius: f64, depth: f64) -> f64 {
        let (_, offset, slope) = self.walls[wall];
        let k = slope.hypot(1.);
        if depth >= radius * (1. - slope / k) {
            offset + slope * depth
        } else {
            offset + slope * radius - radius * k + (depth * (2. * radius - depth)).sqrt()
        }
    }

    fn volume(&self, radii: &[f64]) -> f64 {
        integrate(self.height, 20_000, |depth| {
            area(&self.section(radii, depth))
        })
    }

    /// The solid below the top, or a block with this shape as a pocket below its rim.
    fn solid(&self, pocket: bool) -> Solid {
        let n = self.walls.len();
        let mut points: Vec<_> = [0., self.height]
            .into_iter()
            .flat_map(|depth| {
                self.ring(|i| self.walls[i].1 + self.walls[i].2 * depth)
                    .into_iter()
                    .map(move |p| self.place(pocket, p, depth))
            })
            .collect();
        let next = |i: usize| (i + 1) % n;
        let mut faces = vec![vec![(0..n).collect::<Vec<_>>()]];
        faces.extend((0..n).map(|i| vec![vec![i, n + i, n + next(i), next(i)]]));
        if pocket {
            for z in [self.height - 10., self.height] {
                let ends = [[-20., -20.], [40., -20.], [40., 40.], [-20., 40.]];
                points.extend(ends.map(|p| Point3::new(p[0], p[1], z)));
            }
            let (low, high) = (2 * n, 2 * n + 4);
            faces.push(vec![(low..high).rev().collect()]);
            faces.extend((0..4).map(|i| {
                let j = (i + 1) % 4;
                vec![vec![low + i, low + j, high + j, high + i]]
            }));
            faces.push(vec![(high..high + 4).collect(), (n..2 * n).rev().collect()]);
        } else {
            faces.push(vec![(n..2 * n).rev().collect()]);
        }
        let vertices = builder::vertices(points);
        let mut edges = HashMap::new();
        let mut wire = |ids: &Vec<usize>| -> Wire {
            let next = ids.iter().cycle().skip(1);
            ids.iter()
                .zip(next)
                .map(|(&a, &b)| {
                    let (p, q) = (a.min(b), a.max(b));
                    let edge = edges
                        .entry((p, q))
                        .or_insert_with(|| builder::line(&vertices[p], &vertices[q]));
                    if a < b {
                        edge.clone()
                    } else {
                        edge.inverse()
                    }
                })
                .collect()
        };
        let shell = faces
            .iter()
            .map(|loops| {
                let wires: Vec<_> = loops.iter().map(&mut wire).collect();
                builder::try_attach_plane(wires).unwrap()
            })
            .collect();
        Solid::new(vec![shell])
    }

    /// A point in space. Depth runs down from the top, or up from the floor of a pocket.
    fn place(&self, pocket: bool, p: Point2, depth: f64) -> Point3 {
        Point3::new(p.x, p.y, if pocket { depth } else { self.height - depth })
    }

    /// The edge along the top of a wall.
    fn rim(&self, pocket: bool, wall: usize) -> [Point3; 2] {
        let top = self.ring(|i| self.walls[i].1);
        [wall, (wall + 1) % top.len()].map(|i| self.place(pocket, top[i], 0.))
    }
}

fn select(solid: &Solid, [p, q]: [Point3; 2], place: Matrix4) -> EdgeID {
    let [p, q] = [p, q].map(|p| place.transform_point(p));
    solid
        .edge_iter()
        .find(|e| {
            let (a, b) = (e.front().point(), e.back().point());
            (a.near(&p) && b.near(&q)) || (a.near(&q) && b.near(&p))
        })
        .unwrap()
        .id()
}

fn text(solid: &Solid) -> String { serde_json::to_string(&solid.compress()).unwrap() }

/// Rounds the edges in both selection orders and checks that neither the order nor the
/// operation itself leaves a trace on the result or the input.
fn round(solid: &Solid, selection: &[(EdgeID, f64)], tol: f64) -> BlendResult {
    let before = text(solid);
    let mut result = try_fillet_solid_edges_with_radii(solid, selection, tol).unwrap();
    let reversed: Vec<_> = selection.iter().rev().copied().collect();
    let other = try_fillet_solid_edges_with_radii(solid, &reversed, tol).unwrap();
    assert_eq!(text(&result.solid), text(&other.solid), "order dependence");
    assert_eq!(before, text(solid), "input changed");
    assert!(result.solid.is_geometric_consistent());
    let old = solid.face_iter().count();
    assert_eq!(
        result.solid.face_iter().count(),
        old + result.generated_faces.len()
    );
    result.generated_faces.sort_by(|a, b| {
        let radius = |f: &Face| cylinder(f).map_or(f64::MAX, |(_, _, radius)| radius);
        radius(a).total_cmp(&radius(b))
    });
    result
}

/// Checks the failure in both selection orders, and that it leaves the input alone.
fn assert_rejected(solid: &Solid, selection: &[(EdgeID, f64)], code: Code) {
    let before = text(solid);
    let reversed: Vec<_> = selection.iter().rev().copied().collect();
    for selection in [selection, &reversed] {
        let error = try_fillet_solid_edges_with_radii(solid, selection, TOL).unwrap_err();
        assert_eq!(error.code, code, "{}", error.stage);
        assert_eq!(before, text(solid), "input changed");
    }
}

fn cylinder(face: &Face) -> Option<(Point3, Vector3, f64)> {
    match face.oriented_surface().elementary()?.0 {
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        } => Some((origin, axis.normalize(), radius)),
        _ => None,
    }
}

fn shared(a: &Face, b: &Face) -> Vec<Edge> {
    a.edge_iter()
        .filter(|e| b.edge_iter().any(|f| f.id() == e.id()))
        .collect()
}

fn samples(edge: &Edge) -> Vec<Point3> {
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    (0..=64)
        .map(|i| curve.subs(a + (b - a) * i as f64 / 64.))
        .collect()
}

/// Both rounds are exact cylinders, and the crease between them lies on both.
fn assert_crease(result: &BlendResult, radii: [f64; 2]) {
    let [a, b] = &result.generated_faces[..] else {
        panic!("two rounds expected")
    };
    let creases = shared(a, b);
    assert_eq!(creases.len(), 1);
    for (face, expected) in [a, b].into_iter().zip(radii) {
        let (origin, axis, radius) = cylinder(face).unwrap();
        assert!((radius - expected).abs() < 1e-6, "{radius} {expected}");
        for p in samples(&creases[0]) {
            let distance = (p - origin).cross(axis).magnitude();
            assert!((distance - radius).abs() < 1e-7, "{p:?} {distance}");
        }
    }
}

/// Checks a crease at corner 0 against the plane sections: where it runs, how its rounds meet
/// their supports, and that only this corner and the far ends of the two edges changed.
fn assert_corner(
    frustum: &Frustum,
    pocket: bool,
    radii: &[f64],
    solid: &Solid,
    result: &BlendResult,
) {
    let count = |solid: &Solid| {
        let vertices: HashSet<_> = solid.vertex_iter().map(|v| v.id()).collect();
        let edges: HashSet<_> = solid.edge_iter().map(|e| e.id()).collect();
        [vertices.len(), edges.len(), solid.face_iter().count()]
    };
    let ([v, e, f], after) = (count(solid), count(&result.solid));
    assert_eq!(after, [v + 4, e + 6, f + 2]);

    let last = radii.len() - 1;
    let end = frustum
        .depth(0, radii[0])
        .min(frustum.depth(last, radii[last]));
    let [a, b] = &result.generated_faces[..] else {
        panic!("two rounds expected")
    };
    let mut depths = Vec::new();
    for p in samples(&shared(a, b)[0]) {
        let depth = if pocket { p.z } else { frustum.height - p.z };
        depths.push(depth);
        // Next to the top a section moves faster than its depth can be measured.
        if depth > 1e-3 {
            let corner = frustum.section(radii, depth)[0];
            let off = corner.distance(Point2::new(p.x, p.y));
            assert!(off < 1e-6, "crease off its section by {off}");
        }
    }
    if depths[0] > end / 2. {
        depths.reverse();
    }
    assert!(depths.windows(2).all(|d| d[0] < d[1]));
    assert!(depths[0].abs() < 1e-7 && (depths[64] - end).abs() < 1e-7);

    for round in [a, b] {
        let (_, axis, _) = cylinder(round).unwrap();
        let contacts: Vec<_> = result
            .solid
            .face_iter()
            .filter(|f| f.id() != round.id())
            .flat_map(|f| shared(round, f).into_iter().map(move |e| (f, e)))
            .filter(|(_, e)| {
                let along = e.back().point() - e.front().point();
                along.cross(axis).magnitude() < 1e-9 * along.magnitude()
            })
            .collect();
        assert_eq!(contacts.len(), 2, "a round touches two supports");
        for (support, contact) in contacts {
            for p in samples(&contact) {
                let [n, m] = [round, support].map(|face| {
                    let surface = face.oriented_surface();
                    let (u, v) = surface.search_nearest_parameter(p, None, 100).unwrap();
                    assert!(surface.subs(u, v).distance(p) < 1e-7);
                    surface.normal(u, v).normalize()
                });
                assert!(n.distance(m) < 1e-6, "contact is not tangent");
            }
        }
    }
}

const SQUARE: [[f64; 2]; 4] = [[0., 0.], [20., 0.], [20., 20.], [0., 20.]];
const SKEW: [[f64; 2]; 4] = [[0., 0.], [20., 0.], [25., 20.], [5., 20.]];
const OBTUSE: [[f64; 2]; 4] = [[0., 0.], [20., 0.], [15., 20.], [-8., 20.]];
/// Corner 0 turns by 150 degrees, and by 30 degrees in the next one.
const SHARP: [[f64; 2]; 4] = [[0., 0.], [24., 0.], [36., 12.], [20., 11.547005383792516]];
const BLUNT: [[f64; 2]; 4] = [[0., 0.], [16., 0.], [6., 20.], [-13.856406460551018, 8.]];
/// The corner at index 0 turns the other way.
const NOTCHED: [[f64; 2]; 6] = [
    [0., 0.],
    [2., 12.],
    [-9., 12.],
    [-9., -8.],
    [12., -8.],
    [12., 1.],
];
/// The same with perpendicular edges.
const INWARD: [[f64; 2]; 6] = [
    [0., 0.],
    [0., 12.],
    [-9., 12.],
    [-9., -8.],
    [12., -8.],
    [12., 0.],
];

/// A convex outline with this angle at corner 0.
fn corner(degrees: f64) -> [[f64; 2]; 4] {
    let (y, x) = degrees.to_radians().sin_cos();
    let (p, q) = (Point2::new(16., 0.), Point2::new(16. * x, 16. * y));
    let along = (q - p).normalize();
    let bulge = if degrees < 40. { 4. } else { 12. };
    let far = p + (q - p) / 2. + Vector2::new(along.y, -along.x) * bulge;
    [[0., 0.], p.into(), far.into(), q.into()]
}

/// One of a series of rotations and offsets, `far` times as far out as the solid is large.
fn placement(step: usize, scale: f64, far: f64) -> Matrix4 {
    let turn = 0.4 * step as f64;
    Matrix4::from_translation(Vector3::new(40., -25., 10. + turn) * scale * far)
        * Matrix4::from_axis_angle(Vector3::new(1., turn, 3.).normalize(), Rad(turn))
        * Matrix4::from_scale(scale)
}

#[test]
fn two_rounds_crease_between_walls_of_any_slope() {
    for (outline, slopes, radii) in [
        (&SQUARE[..], [0., 0.], [2., 1.]),
        (&SQUARE[..], [0.4, 0.], [1., 2.]),
        (&SQUARE[..], [-0.3, 0.5], [2., 1.]),
        (&SQUARE[..], [0.3, -0.3], [0.6, 0.5]),
        // The smaller round reaches deeper than the larger one.
        (&SQUARE[..], [0.7, 0.1], [2., 1.9]),
        (&INWARD[..], [0., 0.], [2., 1.]),
        (&INWARD[..], [0., 0.3], [1., 2.]),
        (&INWARD[..], [-0.3, 0.2], [2., 1.]),
        (&SKEW[..], [0., 0.], [2., 1.]),
        (&SKEW[..], [0.4, -0.3], [1., 2.]),
        (&SHARP[..], [0., 0.], [1., 0.5]),
        (&SHARP[..], [0.3, 0.5], [0.4, 1.2]),
        (&OBTUSE[..], [0., 0.], [1., 2.]),
        (&OBTUSE[..], [-0.3, 0.5], [2., 1.]),
        // The crease first runs backwards along the larger round.
        (&BLUNT[..], [0., 0.], [2., 0.5]),
        (&BLUNT[..], [0.7, 0.1], [2., 1.9]),
        (&NOTCHED[..], [0., 0.], [2., 1.]),
        (&NOTCHED[..], [0.3, -0.2], [1., 2.]),
    ] {
        let n = outline.len();
        let mut all = vec![0.; n];
        (all[0], all[n - 1]) = (slopes[0], slopes[1]);
        let frustum = Frustum::new(outline, &all, 6.);
        (all[0], all[n - 1]) = (radii[0], radii[1]);
        let volume = frustum.volume(&all);
        for pocket in [false, true] {
            let solid = frustum.solid(pocket);
            let selection = [(0, radii[0]), (n - 1, radii[1])].map(|(wall, radius)| {
                let rim = frustum.rim(pocket, wall);
                (select(&solid, rim, Matrix4::identity()), radius)
            });
            let result = round(&solid, &selection, TOL);
            let volume = if pocket { BLOCK - volume } else { volume };
            common::assert_solid(&result.solid, volume, &[0], TOL / 4.);
            common::blend::assert_step(&result.solid, volume, TOL);
            assert_crease(&result, [radii[0].min(radii[1]), radii[0].max(radii[1])]);
            assert_corner(&frustum, pocket, &all, &solid, &result);
        }
    }
}

#[test]
fn creases_of_overhanging_walls_stay_on_their_rounds() {
    // Below the center of the smaller round the crease turns back along the larger one.
    for (outline, slopes, radii) in [
        (&SQUARE, [-0.1, -0.1], [3., 2.75]),
        (&SQUARE, [-0.1, -0.6], [0.75, 0.5]),
        (&SKEW, [-0.4, -0.6], [2.25, 1.5]),
        (&OBTUSE, [-0.6, -0.5], [1., 2.]),
    ] {
        let radii = [radii[0], 0., 0., radii[1]];
        let frustum = Frustum::new(outline, &[slopes[0], 0., 0., slopes[1]], 6.);
        let volume = frustum.volume(&radii);
        for pocket in [false, true] {
            let solid = frustum.solid(pocket);
            let selection = [0, 3].map(|wall| {
                let rim = frustum.rim(pocket, wall);
                (select(&solid, rim, Matrix4::identity()), radii[wall])
            });
            let result = round(&solid, &selection, TOL);
            let volume = if pocket { BLOCK - volume } else { volume };
            common::assert_solid(&result.solid, volume, &[0], TOL);
            assert_corner(&frustum, pocket, &radii, &solid, &result);
        }
    }
}

#[test]
fn creases_follow_the_placement_and_scale_of_the_solid() {
    for outline in [&SQUARE, &SKEW, &OBTUSE] {
        let frustum = Frustum::new(outline, &[0.2, 0., 0., -0.1], 6.);
        let volume = frustum.volume(&[2., 0., 0., 1.]);
        for scale in [0.1, 3.] {
            let place = Matrix4::from_translation(Vector3::new(2., -3., 5.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                * Matrix4::from_scale(scale);
            let solid = builder::transformed(&frustum.solid(false), place);
            let selection = [(0, 2.), (3, 1.)].map(|(wall, radius)| {
                let edge = select(&solid, frustum.rim(false, wall), place);
                (edge, radius * scale)
            });
            let result = round(&solid, &selection, TOL * scale);
            common::assert_solid(&result.solid, volume * scale.powi(3), &[0], TOL * scale);
            assert_crease(&result, [scale, 2. * scale]);
        }
    }
}

#[test]
fn creases_do_not_depend_on_roundoff_in_the_placement() {
    // The second round's contact line touches the first cylinder, so the point where they
    // meet is a double root that any roundoff splits.
    for outline in [&SQUARE, &SKEW, &OBTUSE] {
        let frustum = Frustum::new(outline, &[0.2, 0., 0., -0.1], 6.);
        let volume = frustum.volume(&[2., 0., 0., 1.]);
        for (i, scale) in [1., 5., 10., 30.].into_iter().cycle().take(16).enumerate() {
            let place = placement(i, scale, 1.);
            let solid = builder::transformed(&frustum.solid(false), place);
            let selection = [(0, 2.), (3, 1.)].map(|(wall, radius)| {
                let edge = select(&solid, frustum.rim(false, wall), place);
                (edge, radius * scale)
            });
            let result = round(&solid, &selection, TOL * scale);
            common::assert_solid(&result.solid, volume * scale.powi(3), &[0], TOL * scale);
            assert_crease(&result, [scale, 2. * scale]);
        }
    }
}

#[test]
fn creases_of_sharp_and_flat_corners_do_not_depend_on_the_placement() {
    // The contact lines are almost parallel here, which magnifies the same roundoff.
    for (degrees, slopes, radii, scale, far, steps) in [
        (15.5, [0.2, -0.1], [2., 1.], 30., 1., [4, 5]),
        (158., [0., 0.], [1., 2.], 30., 1., [4, 6]),
        (160., [0., 0.], [1., 2.], 30., 1., [5, 28]),
        (171., [0., 0.], [1., 2.], 30., 1., [4, 5]),
        (171., [0.2, -0.1], [2., 1.], 30., 1., [11, 27]),
        // Far out the direction from a contact to its axis is less exact than the axis.
        (171., [0., 0.], [1., 2.], 10., 10., [8, 9]),
        (171., [-0.1, -0.2], [1.5, 1.], 10., 10., [9, 23]),
    ] {
        let frustum = Frustum::new(&corner(degrees), &[slopes[0], 0., 0., slopes[1]], 6.);
        let volume = frustum.volume(&[radii[0], 0., 0., radii[1]]);
        for (pocket, step) in [false, true]
            .into_iter()
            .flat_map(|p| steps.map(|s| (p, s)))
        {
            let place = placement(step, scale, far);
            let solid = builder::transformed(&frustum.solid(pocket), place);
            let selection = [(0, radii[0]), (3, radii[1])].map(|(wall, radius)| {
                let edge = select(&solid, frustum.rim(pocket, wall), place);
                (edge, radius * scale)
            });
            let result = round(&solid, &selection, TOL * scale);
            let volume = if pocket { BLOCK - volume } else { volume } * scale.powi(3);
            common::assert_solid(&result.solid, volume, &[0], TOL * scale);
            common::blend::assert_step(&result.solid, volume, TOL * scale);
            let [small, large] = [radii[0].min(radii[1]), radii[0].max(radii[1])];
            assert_crease(&result, [small * scale, large * scale]);
        }
    }
}

/// Checks the volume at the construction tolerance and finer, and samples the crease finer still.
fn assert_any_density(solid: &Solid, crease: &Edge, volume: f64, tol: f64) {
    for refinement in [1., 4., 16.] {
        common::assert_solid(solid, volume, &[0], tol / refinement);
    }
    for curve in [crease.curve(), crease.curve().inverse()] {
        for refinement in [64., 1024., 16384.] {
            curve.parameter_division(curve.range_tuple(), tol / refinement);
        }
    }
}

#[test]
fn creases_far_out_are_refused_or_mesh_at_any_density() {
    // The cylinders touch where the crease starts. Out here roundoff leaves them apart or
    // overlapping there, by more than the accuracy that a corner is admitted with.
    let frustum = Frustum::new(&corner(171.), &[0.; 4], 6.);
    let volume = frustum.volume(&[1., 0., 0., 2.]);
    let (mut refused, scale) = (0, 30.);
    for (pocket, step) in [false, true]
        .into_iter()
        .flat_map(|p| (0..40).map(move |s| (p, s)))
    {
        let place = placement(step, scale, 7.);
        let solid = builder::transformed(&frustum.solid(pocket), place);
        let selection = [(0, 1.), (3, 2.)].map(|(wall, radius)| {
            let edge = select(&solid, frustum.rim(pocket, wall), place);
            (edge, radius * scale)
        });
        let before = text(&solid);
        match try_fillet_solid_edges_with_radii(&solid, &selection, TOL * scale) {
            Ok(result) => {
                let volume = if pocket { BLOCK - volume } else { volume } * scale.powi(3);
                let [a, b] = &result.generated_faces[..] else {
                    panic!("two rounds expected")
                };
                assert_any_density(&result.solid, &shared(a, b)[0], volume, TOL * scale);
            }
            Err(error) => {
                assert_eq!(error.code, Code::UnsupportedGeometry, "{}", error.stage);
                refused += 1;
            }
        }
        assert_eq!(before, text(&solid), "input changed");
    }
    assert!((1..40).contains(&refused), "{refused}");
}

#[test]
fn rounds_applied_in_turn_crease_at_any_density() {
    let tol = 1e-5;
    let place = placement(3, 1., 2.);
    for (degrees, radii) in [
        (60., [1.5, 0.6]),
        (120., [0.7, 1.8]),
        (150., [1.2, 0.5]),
        // Radii this close cannot be selected together, but can follow each other.
        (60., [1., 1.00005]),
        (150., [1.5, 1.50002]),
    ] {
        let frustum = Frustum::new(&corner(degrees), &[0.2, 0., 0., -0.1], 6.);
        let volume = frustum.volume(&[radii[0], 0., 0., radii[1]]);
        let solid = builder::transformed(&frustum.solid(false), place);
        let first = select(&solid, frustum.rim(false, 0), place);
        let solid = try_fillet_solid_edges(&solid, &[first], radii[0], tol)
            .unwrap()
            .solid;
        let [p, q] = frustum.rim(false, 3).map(|p| place.transform_point(p));
        let on_rim = |v: &Vertex| (v.point() - p).cross((q - p).normalize()).so_small();
        let second = solid
            .edge_iter()
            .find(|e| on_rim(e.front()) && on_rim(e.back()))
            .unwrap();
        let result = try_fillet_solid_edges(&solid, &[second.id()], radii[1], tol).unwrap();
        let [round] = &result.generated_faces[..] else {
            panic!("one round expected")
        };
        let crease = result
            .solid
            .face_iter()
            .filter(|f| f.id() != round.id() && cylinder(f).is_some())
            .find_map(|f| shared(round, f).pop())
            .unwrap();
        assert_any_density(&result.solid, &crease, volume, 1e-3);
        for curve in [crease.curve(), crease.curve().inverse()] {
            for refinement in [1., 64., 1024., 16384.] {
                curve.parameter_division(curve.range_tuple(), tol / refinement);
            }
        }
    }
}

#[test]
fn rounds_of_equal_depth_share_the_end_of_their_crease() {
    // A slope of 3/4 ends a round of radius r at depth 0.4 r, so 2.5 matches a radius of 1
    // on a vertical wall. Nearly equal depths leave a short edge or none.
    let shifts = [0., 1e-9, -1e-7, 1e-6, -1e-5, 1e-4, -1e-3, 1e-2];
    for (outline, shift) in [&SQUARE, &SKEW, &OBTUSE]
        .into_iter()
        .flat_map(|outline| shifts.map(|shift| (outline, shift)))
    {
        let radii = [2.5 + shift, 0., 0., 1.];
        let frustum = Frustum::new(outline, &[0.75, 0., 0., 0.], 6.);
        let volume = frustum.volume(&radii);
        for pocket in [false, true] {
            let solid = frustum.solid(pocket);
            let selection = [0, 3].map(|wall| {
                let rim = frustum.rim(pocket, wall);
                (select(&solid, rim, Matrix4::identity()), radii[wall])
            });
            let result = round(&solid, &selection, TOL);
            let volume = if pocket { BLOCK - volume } else { volume };
            common::assert_solid(&result.solid, volume, &[0], TOL);
            assert_crease(&result, [1., radii[0]]);
        }
    }
}

#[test]
fn a_rim_of_different_radii_creases_at_every_corner() {
    let triangle = [[0., 0.], [20., 0.], [6., 16.]];
    let hexagon = [
        [0., 0.],
        [12., -2.],
        [20., 6.],
        [16., 17.],
        [4., 18.],
        [-5., 9.],
    ];
    for (outline, slopes, radii) in [
        (
            &SQUARE[..],
            &[0.1, -0.2, 0.3, 0.][..],
            &[1., 1.5, 2., 2.5][..],
        ),
        (&SKEW[..], &[0.1, -0.2, 0.3, 0.], &[1., 1.5, 2., 2.5]),
        (&OBTUSE[..], &[0., 0.4, 0., -0.3], &[2., 0.5, 1.5, 1.]),
        (&triangle[..], &[0., 0.2, -0.1], &[0.5, 1., 1.5]),
        (
            &hexagon[..],
            &[0.2, 0., 0.4, -0.2, 0., 0.1],
            &[1., 2., 0.5, 1.5, 0.8, 1.8],
        ),
    ] {
        let frustum = Frustum::new(outline, slopes, 6.);
        let volume = frustum.volume(radii);
        let mut expected = radii.to_vec();
        expected.sort_by(f64::total_cmp);
        for pocket in [false, true] {
            let solid = frustum.solid(pocket);
            let selection: Vec<_> = (0..radii.len())
                .map(|wall| {
                    let rim = frustum.rim(pocket, wall);
                    (select(&solid, rim, Matrix4::identity()), radii[wall])
                })
                .collect();
            let result = round(&solid, &selection, TOL);
            let volume = if pocket { BLOCK - volume } else { volume };
            common::assert_solid(&result.solid, volume, &[0], TOL);
            common::blend::assert_step(&result.solid, volume, TOL);
            let measured: Vec<_> = result.generated_faces.iter().map(cylinder).collect();
            assert_eq!(measured.len(), radii.len());
            for (cylinder, expected) in measured.iter().zip(&expected) {
                assert!((cylinder.unwrap().2 - expected).abs() < 1e-6);
            }
        }
    }
}

#[test]
fn a_round_whose_ends_cross_between_its_contacts_is_rejected() {
    // Both contacts of the round on wall 0 keep some length, so every planar face stays simple,
    // but the crease and the leaning wall cross between them.
    let pinched = |length: f64, far: [f64; 2], last: [f64; 2]| {
        [[0., 0.], [length, 0.], [length + far[0], far[1]], last]
    };
    for (far, last, slopes) in [
        ([10., 10.], [-6., 16.], [0.5, 1.25, 0., -0.2]),
        ([8., 6.], [0., 16.], [0.5, 0.5, 0., -0.2]),
    ] {
        let radii = [2., 0., 0., 1.5];
        for (length, fits) in [(0.3, false), (0.6, true)] {
            let frustum = Frustum::new(&pinched(length, far, last), &slopes, 6.);
            let end = frustum.depth(0, radii[0]);
            let side = |depth: f64| frustum.side(0, &frustum.section(&radii, depth));
            let least = (0..=100)
                .map(|i| side(end * (i as f64 / 100.).powi(2)))
                .fold(f64::MAX, f64::min);
            assert!(side(0.) > 0.04 && side(end) > 0.04, "contacts have length");
            assert_eq!(least > 0.05, fits);
            assert_eq!(least < -0.05, !fits);
            let volume = frustum.volume(&radii);
            for pocket in [false, true] {
                let solid = frustum.solid(pocket);
                let selection = [0, 3].map(|wall| {
                    let rim = frustum.rim(pocket, wall);
                    (select(&solid, rim, Matrix4::identity()), radii[wall])
                });
                if fits {
                    let result = round(&solid, &selection, TOL);
                    let volume = if pocket { BLOCK - volume } else { volume };
                    common::assert_solid(&result.solid, volume, &[0], TOL);
                    assert_crease(&result, [1.5, 2.]);
                } else {
                    assert_rejected(&solid, &selection, Code::OutsideNeighbour);
                }
            }
        }
    }
}

/// The section between two rounds of different radii starts where both are tangent to the top.
/// Far from the origin it may have no point at some parameter that a fine tolerance samples.
#[test]
fn a_round_whose_end_cannot_be_sampled_reports_a_diagnostic() {
    // The sweep matters: another construction of the same block rounds differently.
    let v = [[0., 0.], [20., 0.], [20., 20.], [0., 20.]]
        .map(|[x, y]| builder::vertex(Point3::new(x, y, 0.)));
    let wire: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let base = builder::try_attach_plane(&[wire]).unwrap();
    let block: Solid = builder::tsweep(&base, 10. * Vector3::unit_z());
    let place = Matrix4::from_translation(Vector3::new(10000., 0., 0.))
        * Matrix4::from_angle_x(Deg(75.))
        * Matrix4::from_angle_y(Deg(30.));
    let solid = builder::transformed(&block, place);
    let selection = [
        ([[20., 20., 0.], [20., 20., 10.]], 3.),
        ([[20., 20., 10.], [0., 20., 10.]], 0.5),
        ([[20., 0., 10.], [20., 20., 10.]], 1.5),
        ([[0., 20., 10.], [0., 0., 10.]], 4.),
    ]
    .map(|(ends, radius)| (select(&solid, ends.map(Point3::from), place), radius));
    let before = text(&solid);
    for tol in [0.0005, 0.001, 0.002, 0.01] {
        let result = try_fillet_solid_edges_with_radii(&solid, &selection, tol);
        assert_eq!(before, text(&solid), "input changed");
        match result {
            Ok(result) => {
                common::assert_topology(&result.solid, &[0]);
                assert!(result.solid.is_geometric_consistent());
            }
            // Roundoff decides which tolerances fail.
            Err(error) => {
                assert_eq!(error.code, Code::ProjectionFailed, "{error}");
                assert_eq!(error.operation, "fillet_solid_edges");
                assert_eq!(error.stage, "sample_boundary");
            }
        }
    }
}

#[test]
fn oblique_edges_without_a_crease_leave_the_input_unchanged() {
    let frustum = Frustum::new(&SKEW, &[0.2, 0., 0., -0.1], 6.);
    let notched = Frustum::new(&NOTCHED, &[0.; 6], 6.);
    for pocket in [false, true] {
        let solid = frustum.solid(pocket);
        let edges =
            [0, 3].map(|wall| select(&solid, frustum.rim(pocket, wall), Matrix4::identity()));
        for (radii, code) in [
            // The contact on the top would leave it.
            ([2., 25.], Code::OutsideNeighbour),
            // The round would be deeper than its wall.
            ([9., 1.], Code::OutsideNeighbour),
            // The difference is below the construction clearance.
            ([1., 1. + 4. * TOL], Code::UnsupportedGeometry),
        ] {
            let selection = [(edges[0], radii[0]), (edges[1], radii[1])];
            assert_rejected(&solid, &selection, code);
        }
        // Edges of opposite senses do not crease at any angle.
        let solid = notched.solid(pocket);
        let corner = |depth| notched.place(pocket, Point2::origin(), depth);
        let inner = select(&solid, [corner(0.), corner(6.)], Matrix4::identity());
        let rim = select(&solid, notched.rim(pocket, 0), Matrix4::identity());
        for radii in [[2., 1.], [1., 2.]] {
            let selection = [(inner, radii[0]), (rim, radii[1])];
            assert_rejected(&solid, &selection, Code::UnsupportedTopology);
        }
    }
}

/// The edge between the last wall and the first, rounded with radius `pivot`, which is
/// negative where the walls turn inward.
struct Pivot<'a> {
    frustum: &'a Frustum,
    radius: f64,
}

const TURNS: usize = 120;

impl Pivot<'_> {
    /// Where the axis crosses the plane at `depth`.
    fn axis(&self, depth: f64) -> Point2 {
        let [last, first] = [self.frustum.walls.len() - 1, 0].map(|i| {
            let (normal, offset, slope) = self.frustum.walls[i];
            (
                normal,
                offset + slope * depth - self.radius * slope.hypot(1.),
            )
        });
        meet(last, first)
    }

    /// The ball of `radius` that touches the top, a wall, and the pivot's seam on that wall:
    /// its contacts on the top and on the wall, as section points with their depths.
    fn contacts(&self, wall: usize, radius: f64) -> [(Point2, f64); 2] {
        let (normal, _, slope) = self.frustum.walls[wall];
        let k = slope.hypot(1.);
        let rest = self.radius - radius;
        let center = self.axis(radius + rest * slope / k) + normal * (rest / k);
        [
            (center, 0.),
            (center + normal * (radius / k), radius * (1. - slope / k)),
        ]
    }

    /// Tangent lines of the section left by a ball of `radius` rolling around the pivot. The
    /// ball touches the top until its contact leaves it for the pivot itself.
    fn tangents(&self, radius: f64, depth: f64) -> impl Iterator<Item = (Vector2, f64)> + '_ {
        let walls = &self.frustum.walls;
        let (from, to) = (walls[walls.len() - 1].0, walls[0].0);
        let start = from.y.atan2(from.x);
        let turn = from.perp_dot(to).atan2(from.dot(to));
        let lean = self.axis(1.) - self.axis(0.);
        (0..=TURNS).map(move |j| {
            let (y, x) = (start + turn * j as f64 / TURNS as f64).sin_cos();
            let e = Vector2::new(x, y);
            let slope = lean.dot(e);
            let k = slope.hypot(1.);
            let at = |depth: f64| self.axis(depth).to_vec().dot(e);
            let offset = if depth >= radius * (1. - slope / k) {
                at(depth) + self.radius * k
            } else {
                at(radius) + (self.radius - radius) * k + (depth * (2. * radius - depth)).sqrt()
            };
            (e, offset)
        })
    }

    /// Volume with one ball radius along the first and last walls and around the pivot.
    fn volume(&self, radius: f64) -> f64 {
        let last = self.frustum.walls.len() - 1;
        integrate(self.frustum.height, 3000, |depth| {
            let mut ring = self.frustum.ring(|i| {
                let radius = if i == 0 || i == last { radius } else { 0. };
                self.frustum.rounded(i, radius, depth)
            });
            let lines: Vec<_> = self.tangents(radius, depth).collect();
            ring.splice(..1, lines.windows(2).map(|w| meet(w[0], w[1])));
            area(&ring)
        })
    }
}

/// A solid with its pivot and the two top edges beside it, at their radii.
fn pivot_corner(
    frustum: &Frustum,
    pocket: bool,
    [pivot, first, last]: [f64; 3],
) -> (Solid, Vec<(EdgeID, f64)>) {
    let solid = frustum.solid(pocket);
    let n = frustum.walls.len();
    let corner = |depth: f64| {
        let ring = frustum.ring(|i| frustum.walls[i].1 + frustum.walls[i].2 * depth);
        frustum.place(pocket, ring[0], depth)
    };
    let edges = [
        ([corner(0.), corner(frustum.height)], pivot),
        (frustum.rim(pocket, 0), first),
        (frustum.rim(pocket, n - 1), last),
    ];
    let selection = edges
        .into_iter()
        .map(|(ends, radius)| (select(&solid, ends, Matrix4::identity()), radius))
        .collect();
    (solid, selection)
}

#[test]
fn a_leaning_pivot_carries_both_requested_radii_around_the_corner() {
    for (outline, slopes, radii) in [
        (&SQUARE[..], [0., 0.4], [3., 1., 2.]),
        (&SQUARE[..], [0.3, 0.3], [3., 1., 2.]),
        (&SQUARE[..], [-0.3, 0.5], [3., 1., 2.]),
        (&SKEW[..], [0., 0.4], [3., 1., 2.]),
        (&SKEW[..], [0.3, 0.3], [3., 2., 1.]),
        (&OBTUSE[..], [-0.3, 0.], [3., 1., 2.]),
        (&OBTUSE[..], [0.3, 0.3], [3., 1., 2.]),
        (&SQUARE[..], [-0.3, 0.], [3., 1., 1.]),
        (&OBTUSE[..], [0.2, 0.4], [3., 1., 1.]),
        (&NOTCHED[..], [-0.3, 0.], [3., 1., 1.]),
        (&NOTCHED[..], [0.3, 0.1], [1., 2., 2.]),
        (&NOTCHED[..], [-0.2, 0.3], [2., 1., 1.5]),
    ] {
        let last = outline.len() - 1;
        let mut all = vec![0.; outline.len()];
        (all[0], all[last]) = (slopes[0], slopes[1]);
        let frustum = Frustum::new(outline, &all, 6.);
        let inward = outline.len() == NOTCHED.len();
        let pivot = Pivot {
            frustum: &frustum,
            radius: if inward { -radii[0] } else { radii[0] },
        };
        let sides = [radii[1], radii[2]];
        let (small, large) = (sides[0].min(sides[1]), sides[0].max(sides[1]));
        let [least, most] = [large, small].map(|radius| pivot.volume(radius));
        for pocket in [false, true] {
            let name = format!("{outline:?} {slopes:?} {radii:?} {pocket}");
            let (solid, selection) = pivot_corner(&frustum, pocket, radii);
            let result = round(&solid, &selection, TOL);
            assert_eq!(result.generated_faces.len(), 4, "{name}");
            common::assert_topology(&result.solid, &[0]);
            common::assert_mesh_closed(&result.solid, TOL);
            let volume = result.solid.triangulation(TOL / 4.).to_polygon().volume();
            let kept = if pocket { BLOCK - volume } else { volume };
            if small == large {
                assert!((kept - most).abs() < 0.02, "{name}: {kept} {most}");
            } else {
                assert!(least < kept && kept < most, "{name}: {kept}");
            }
            common::blend::assert_step(&result.solid, volume, TOL);

            let mut expected = radii;
            expected.sort_by(f64::total_cmp);
            let (rounds, patch) = result.generated_faces.split_at(3);
            for (round, radius) in rounds.iter().zip(expected) {
                assert!((cylinder(round).unwrap().2 - radius).abs() < 1e-6, "{name}");
            }
            for (wall, radius) in [(0, radii[1]), (last, radii[2])] {
                for (p, depth) in pivot.contacts(wall, radius) {
                    let p = frustum.place(pocket, p, depth);
                    let distance = patch[0]
                        .vertex_iter()
                        .map(|v| v.point().distance(p))
                        .fold(f64::MAX, f64::min);
                    assert!(distance < 1e-5, "{name}: contact off by {distance}");
                }
            }
            for round in rounds {
                let seams = shared(round, &patch[0]);
                assert_eq!(seams.len(), 1, "{name}");
                for p in samples(&seams[0]) {
                    let [n, m] = [round, &patch[0]].map(|face| {
                        let surface = face.oriented_surface();
                        let (u, v) = surface.search_nearest_parameter(p, None, 100).unwrap();
                        assert!(surface.subs(u, v).distance(p) < 1e-4, "{name}");
                        surface.normal(u, v).normalize()
                    });
                    let angle = n.cross(m).magnitude().atan2(n.dot(m));
                    assert!(angle < 1e-3, "{name}: crease of {angle}");
                }
            }
        }
    }
}

#[test]
fn a_patch_that_would_fold_around_a_tight_arc_is_rejected() {
    // The arc bends almost as tightly as the larger of the two smaller rounds, or that round
    // keeps its radius over so much of the arc that the rest is too short to change it.
    for (outline, slopes, radii) in [
        (&SKEW, [-0.3, 0.], [2., 1., 3.]),
        (&SQUARE, [-0.3, 0.5], [2., 1., 3.]),
        (&OBTUSE, [-0.3, 0.5], [2., 1., 3.]),
        (&SQUARE, [-0.3, 0.5], [3., 2., 1.]),
    ] {
        let frustum = Frustum::new(outline, &[slopes[0], 0., 0., slopes[1]], 6.);
        let (solid, selection) = pivot_corner(&frustum, false, radii);
        let before = text(&solid);
        let error = try_fillet_solid_edges_with_radii(&solid, &selection, TOL).unwrap_err();
        assert_eq!(error.code, Code::BlendConstructionFailed);
        assert_eq!(before, text(&solid));
    }
}
