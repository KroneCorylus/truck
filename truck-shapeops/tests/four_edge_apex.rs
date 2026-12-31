//! Convex corners where four rounds of different radii meet, as in OCCT
//! `blend/tolblend_simple/A2`. Contacts, round axes, the common ball and volumes all come from
//! the planes of the input.

mod common;
use std::collections::HashMap;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

const TOL: f64 = 0.001;
const SQUARE: [[f64; 2]; 4] = [[-25., -25.], [25., -25.], [25., 25.], [-25., 25.]];
const SKEWED: [[f64; 2]; 4] = [[-25., -20.], [22., -27.], [28., 18.], [-15., 25.]];
/// Shape of A2.
const A2: Pyramid = Pyramid(SQUARE, [0., 0., 35.]);
const STEEP: Pyramid = Pyramid(SQUARE, [0., 0., 100.]);
const FLAT: Pyramid = Pyramid(SQUARE, [0., 0., 16.]);
const LEANING: Pyramid = Pyramid(SKEWED, [3., -2., 30.]);

/// Needles with radii up to eight times apart. The curvature of their patches changes within a
/// small part of the corner, and their parameters are skewed.
const NEEDLES: [(Pyramid, [f64; 4]); 7] = [
    (
        Pyramid(
            [[-38., -23.], [19., -20.], [31., 4.], [-48., 41.]],
            [-11., -12., 391.],
        ),
        [0.25, 0.86, 0.25, 0.44],
    ),
    (
        Pyramid(
            [[-41., -3.], [4., -48.], [45., 19.], [-13., 16.]],
            [-21., -20., 265.],
        ),
        [0.06, 0.23, 0.12, 0.45],
    ),
    (
        Pyramid(
            [[-22., -34.], [46., -48.], [20., 35.], [-20., 41.]],
            [7., 16., 337.],
        ),
        [0.94, 0.39, 0.19, 0.3],
    ),
    (
        Pyramid(
            [[-24., -11.], [14., -15.], [37., 45.], [-13., 32.]],
            [6., -5., 228.],
        ),
        [0.1, 0.17, 0.08, 0.28],
    ),
    (
        Pyramid(
            [[-28., -25.], [45., -46.], [22., 15.], [-25., 27.]],
            [8., -9., 273.],
        ),
        [1.27, 0.7, 0.39, 0.75],
    ),
    (
        Pyramid(
            [[-38., -5.], [28., -9.], [41., 33.], [-25., 33.]],
            [-17., 11., 277.],
        ),
        [0.4, 0.45, 0.63, 0.48],
    ),
    (
        Pyramid(
            [[-18., -15.], [11., -21.], [7., 4.], [-35., 5.]],
            [-3., 8., 269.],
        ),
        [0.12, 0.25, 0.52, 0.15],
    ),
];
/// Ordinary corners whose patches fold right behind their seams or have skewed parameters.
const IRREGULAR: [(Pyramid, [f64; 4]); 4] = [
    (
        Pyramid(
            [[-20., -32.], [36., -15.], [14., 14.], [-24., 36.]],
            [-4., -9., 53.],
        ),
        [1.04, 1.36, 1.83, 1.99],
    ),
    (
        Pyramid(
            [[-30., -16.], [21., -29.], [19., 36.], [-17., 15.]],
            [-10., -6., 70.],
        ),
        [4., 1.93, 1.71, 2.13],
    ),
    (
        Pyramid(
            [[-21., -33.], [37., -25.], [21., 32.], [-22., 29.]],
            [9., -1., 16.],
        ),
        [1.25, 3.95, 2.37, 1.03],
    ),
    (
        Pyramid(
            [[-26., -20.], [29., -30.], [15., 31.], [-28., 17.]],
            [-2., 10., 106.],
        ),
        [2.2, 3.84, 1.27, 1.97],
    ),
];

/// Counterclockwise base in the plane `z = 0`, and apex.
#[derive(Clone, Copy, Debug)]
struct Pyramid([[f64; 2]; 4], [f64; 3]);

impl Pyramid {
    fn solid(self) -> (Solid, [EdgeID; 4]) {
        let points = self.0.map(|[x, y]| Point3::new(x, y, 0.));
        let v = builder::vertices(points.into_iter().chain([self.1.into()]));
        let mut edges = HashMap::new();
        let faces = [
            vec![0, 1, 4],
            vec![1, 2, 4],
            vec![2, 3, 4],
            vec![3, 0, 4],
            vec![3, 2, 1, 0],
        ];
        let shell = faces
            .iter()
            .map(|face| {
                let wire: Wire = (0..face.len())
                    .map(|i| {
                        let (a, b) = (face[i], face[(i + 1) % face.len()]);
                        let edge = edges
                            .entry((a.min(b), a.max(b)))
                            .or_insert_with(|| builder::line(&v[a.min(b)], &v[a.max(b)]));
                        if a < b {
                            edge.clone()
                        } else {
                            edge.inverse()
                        }
                    })
                    .collect();
                builder::try_attach_plane(&[wire]).unwrap()
            })
            .collect();
        let ridges = [0, 1, 2, 3].map(|i| edges[&(i, 4)].id());
        (Solid::new(vec![shell]), ridges)
    }

    fn apex(self) -> Point3 { self.1.into() }

    /// Unit vectors from the apex along the ridges.
    fn ridges(self) -> [Vector3; 4] {
        self.0
            .map(|[x, y]| (Point3::new(x, y, 0.) - self.apex()).normalize())
    }

    /// Outward normals of the faces, face `i` joining ridges `i` and `i + 1`.
    fn normals(self) -> [Vector3; 4] {
        let ridges = self.ridges();
        std::array::from_fn(|i| ridges[i].cross(ridges[(i + 1) % 4]).normalize())
    }

    fn rounds(self, radii: [f64; 4]) -> [Round; 4] {
        let normals = self.normals();
        std::array::from_fn(|i| {
            let (n, m) = (normals[(i + 3) % 4], normals[i]);
            Round {
                normals: [n, m],
                radius: radii[i],
                axis: self.apex() - (n + m) * (radii[i] / (1. + n.dot(m))),
            }
        })
    }

    /// Where both rounds beside each face touch it: at a known distance from both ridges.
    fn contacts(self, radii: [f64; 4]) -> [Point3; 4] {
        let (ridges, normals, rounds) = (self.ridges(), self.normals(), self.rounds(radii));
        std::array::from_fn(|i| {
            let j = (i + 1) % 4;
            let line = |k: usize| rounds[k].axis + normals[i] * radii[k];
            let across = normals[i].cross(ridges[j]);
            let along = (line(j) - line(i)).dot(across) / ridges[i].dot(across);
            line(i) + ridges[i] * along
        })
    }

    fn volume(self) -> f64 {
        let area = (0..4).map(|i| {
            let ([a, b], [c, d]) = (self.0[i], self.0[(i + 1) % 4]);
            (a * d - b * c) / 2.
        });
        area.sum::<f64>() * self.1[2] / 3.
    }
}

/// A cylinder rolling along one ridge.
struct Round {
    normals: [Vector3; 2],
    radius: f64,
    axis: Point3,
}

impl Round {
    fn direction(&self) -> Vector3 { self.normals[0].cross(self.normals[1]).normalize() }

    /// How far a point sticks out of the wedge of two faces rounded by this cylinder.
    fn excess(&self, point: Point3) -> f64 {
        let ([n, m], direction) = (self.normals, self.direction());
        let offset = point - self.axis;
        let offset = offset - direction * offset.dot(direction);
        let between = n.cross(offset).dot(n.cross(m)) > 0. && offset.cross(m).dot(n.cross(m)) > 0.;
        let distance = if between {
            offset.magnitude()
        } else {
            offset.dot(n).max(offset.dot(m))
        };
        distance - self.radius
    }
}

fn text(solid: &Solid) -> String { serde_json::to_string(&solid.compress()).unwrap() }

fn fillet(solid: &Solid, ridges: [EdgeID; 4], radii: [f64; 4]) -> BlendResult {
    let selection: Vec<_> = ridges.into_iter().zip(radii).collect();
    let before = text(solid);
    let result = try_fillet_solid_edges_with_radii(solid, &selection, TOL).unwrap();
    assert_eq!(before, text(solid), "input changed");
    let reversed: Vec<_> = selection.into_iter().rev().collect();
    let other = try_fillet_solid_edges_with_radii(solid, &reversed, TOL).unwrap();
    assert_eq!(text(&result.solid), text(&other.solid), "selection order");

    assert!(result.solid.is_geometric_consistent());
    assert_eq!(result.generated_faces.len(), 5);
    common::assert_counts(&result.solid, 12, 20, 10);
    common::assert_topology(&result.solid, &[0]);
    common::assert_mesh_closed(&result.solid, TOL);
    result
}

/// A grid of points and outward normals on the patch closing the corner.
fn samples(result: &BlendResult) -> Vec<(Point3, Vector3)> {
    let surface = result.generated_faces.last().unwrap().oriented_surface();
    assert!(surface.elementary().is_none());
    let (Some((u0, u1)), Some((v0, v1))) = surface.try_range_tuple() else {
        panic!("unbounded patch")
    };
    let at = |a: f64, b: f64, i: i32| a + (b - a) * f64::from(i) / 40.;
    (0..=40)
        .flat_map(|i| (0..=40).map(move |j| (i, j)))
        .map(|(i, j)| {
            let (u, v) = (at(u0, u1, i), at(v0, v1, j));
            (surface.subs(u, v), surface.normal(u, v))
        })
        .collect()
}

/// Exact volume when all ridges are rounded at one radius and a ball touches all four faces.
fn equal_volume(pyramid: Pyramid, radius: f64) -> f64 {
    let rounds = pyramid.rounds([radius; 4]);
    let center = common_center(pyramid, radius);
    let mut volume = pyramid.volume();
    let mut turns = -std::f64::consts::TAU;
    for (i, round) in rounds.iter().enumerate() {
        let [n, m] = round.normals;
        let (ridge, half) = (pyramid.ridges()[i], n.angle(m).0 / 2.);
        // Section between the sharp wedge and the arc, and its centroid's distance from the axis.
        let area = radius * radius * (half.tan() - half);
        let moment =
            radius.powi(3) * (half.tan() * (half.cos() + 1. / half.cos()) - 2. * half.sin()) / 3.;
        let centroid = center + (n + m).normalize() * (moment / area);
        volume -= area * centroid.z / -ridge.z;
        // Beside the ball the sharp corner splits into pyramids over the faces.
        let setback = (center - pyramid.apex()).dot(ridge);
        volume -= setback * radius * radius * half.tan() / 3.;
        let previous = rounds[(i + 3) % 4].normals[0];
        turns += n.cross(previous).angle(n.cross(m)).0;
    }
    volume + turns * radius.powi(3) / 3.
}

/// Center of the ball touching the four faces of a pyramid that has one.
fn common_center(pyramid: Pyramid, radius: f64) -> Point3 {
    let [n, m, k, l] = pyramid.normals();
    let inverse = Matrix3::from_cols(n, m, k).transpose().invert().unwrap();
    let center = pyramid.apex() - inverse * Vector3::new(radius, radius, radius);
    assert!(((pyramid.apex() - center).dot(l) - radius).abs() < 1e-12);
    center
}

#[test]
fn nearly_equal_radii_give_nearly_the_ball_corner() {
    for pyramid in [A2, STEEP, FLAT] {
        let (solid, ridges) = pyramid.solid();
        let center = common_center(pyramid, 2.);
        for odd in 0..4 {
            let mut radii = [2.; 4];
            radii[odd] += 1e-4;
            let result = fillet(&solid, ridges, radii);
            for (point, _) in samples(&result) {
                let gap = point.distance(center) - 2.;
                assert!(gap.abs() < 1e-3, "{pyramid:?} {odd}: {gap} at {point:?}");
            }
            if odd == 0 {
                let volume = equal_volume(pyramid, 2.);
                common::assert_solid(&result.solid, volume, &[0], TOL);
                common::blend::assert_step(&result.solid, volume, TOL);
            }
        }
    }
}

/// Checks a corner against its planes and cylinders.
fn check_corner(pyramid: Pyramid, radii: [f64; 4]) {
    let name = format!("{pyramid:?} {radii:?}");
    let (solid, ridges) = pyramid.solid();
    let result = fillet(&solid, ridges, radii);
    let samples = samples(&result);
    let rounds = pyramid.rounds(radii);
    for (point, normal) in &samples {
        for round in &rounds {
            let excess = round.excess(*point);
            assert!(excess < 1e-6, "{name}: {excess} outside a round");
        }
        for (other, _) in &samples {
            let height = (other - point).dot(*normal);
            assert!(
                height < 1e-6,
                "{name}: dent, {height} above a tangent plane"
            );
        }
    }

    let patch = result.generated_faces.last().unwrap();
    for contact in pyramid.contacts(radii) {
        let gap = |v: Vertex| v.point().distance(contact);
        assert!(
            patch.vertex_iter().any(|v| gap(v) < 1e-6),
            "{name}: {contact:?}"
        );
    }
    // Every seam lies on its cylinder and the patch is tangent to it there.
    let surface = patch.oriented_surface();
    // The surface may fold outside of the patch, where a search without a hint can end.
    let seams: Vec<(f64, f64)> = (0..=400)
        .map(|i| f64::from(i) / 400.)
        .flat_map(|t| [(t, 0.), (t, 1.), (0., t), (1., t)])
        .collect();
    let closest = |point: Point3| {
        let distance = |&(u, v): &(f64, f64)| surface.subs(u, v).distance(point);
        (seams.iter().copied()).min_by(|a, b| distance(a).total_cmp(&distance(b)))
    };
    for edge in patch.edge_iter() {
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        let round = rounds
            .iter()
            .find(|round| {
                let ends = [edge.front(), edge.back()].map(|v| v.point());
                round.normals.iter().all(|n| {
                    ends.iter()
                        .any(|p| (p - pyramid.apex()).dot(*n).abs() < 1e-6)
                })
            })
            .unwrap();
        for i in 0..=32 {
            let point = curve.subs(a + (b - a) * f64::from(i) / 32.);
            let offset = point - round.axis;
            let radial = offset - round.direction() * offset.dot(round.direction());
            assert!(
                (radial.magnitude() - round.radius).abs() < 1e-6,
                "{name}: seam"
            );
            let (u, v) = surface
                .search_nearest_parameter(point, closest(point), 100)
                .unwrap();
            assert!(
                surface.subs(u, v).distance(point) < 1e-6,
                "{name}: patch edge"
            );
            let angle = surface.normal(u, v).angle(radial).0;
            assert!(angle < 1e-3, "{name}: {angle} between patch and round");
        }
    }
    // The spans of the patch meet without a crease.
    let Surface::NurbsSurface(spline) = &surface else {
        panic!("{name}: patch is not a spline")
    };
    let inner = |knots: &KnotVec| -> Vec<f64> {
        let (knots, _) = knots.to_single_multi();
        knots[1..knots.len() - 1].to_vec()
    };
    let crease = |a: (f64, f64), b: (f64, f64)| {
        let angle = spline.normal(a.0, a.1).angle(spline.normal(b.0, b.1)).0;
        assert!(angle < 1e-3, "{name}: {angle} between spans at {b:?}");
    };
    for i in 0..=60 {
        let s = f64::from(i) / 60.;
        for t in inner(spline.uknot_vec()) {
            crease((t - 1e-9, s), (t, s));
        }
        for t in inner(spline.vknot_vec()) {
            crease((s, t - 1e-9), (s, t));
        }
    }
    let volume = result.solid.triangulation(TOL).to_polygon().volume();
    assert!(volume < pyramid.volume());
    common::blend::assert_step(&result.solid, volume, TOL);
}

#[test]
fn corner_is_convex_and_stays_inside_every_round() {
    for (pyramid, radii) in [
        (A2, [1.5, 2.5, 2., 1.]),
        (A2, [3., 1., 1., 1.]),
        (A2, [1., 3., 3., 3.]),
        (STEEP, [1., 1., 3., 1.]),
        (STEEP, [1., 2., 1., 2.]),
        (FLAT, [1., 3., 1., 1.]),
        (LEANING, [1.5, 2.5, 2., 1.]),
        (LEANING, [1., 1., 3., 3.]),
    ] {
        check_corner(pyramid, radii);
    }
}

#[test]
fn narrow_corners_with_very_different_radii_are_closed() {
    for (pyramid, radii) in NEEDLES {
        check_corner(pyramid, radii);
    }
}

/// The control points of these seams leave the corner, the seams themselves do not.
#[test]
fn seams_are_not_judged_by_their_control_points() {
    for (pyramid, radii) in [
        (
            Pyramid(
                [[-420., -370.], [210., -480.], [200., 170.], [-250., 310.]],
                [-65., -51., 25.],
            ),
            [3.5, 0.89, 1.1, 2.5],
        ),
        (
            Pyramid(
                [[-49., -23.], [7.4, -34.], [15., 23.], [-3.9, 36.]],
                [-3.1, 22., 7.7],
            ),
            [0.095, 0.44, 0.69, 0.59],
        ),
    ] {
        check_corner(pyramid, radii);
    }
}

/// Radii are kept from dropping to zero only where the solver measures them.
#[test]
fn radii_dipping_between_the_stations_leave_no_dent() {
    for (pyramid, radii) in [
        (
            Pyramid(
                [[-11., -3.5], [26., -10.], [44., 7.4], [-16., 42.]],
                [8.6, -8.6, 300.],
            ),
            [0.13, 0.21, 0.054, 0.074],
        ),
        (
            Pyramid(
                [
                    [-47.62, -26.38],
                    [7.638, -24.32],
                    [17.31, 6.922],
                    [-23.33, 3.872],
                ],
                [18.54, 8.64, 362.3],
            ),
            [0.132, 0.212, 0.0736, 0.534],
        ),
    ] {
        check_corner(pyramid, radii);
    }
}

#[test]
fn corners_mesh_without_runaway_refinement() {
    for (pyramid, radii) in IRREGULAR.into_iter().chain(NEEDLES) {
        let (solid, ridges) = pyramid.solid();
        let result = fillet(&solid, ridges, radii);
        for tol in [0.05, 0.02] {
            common::assert_mesh_closed(&result.solid, tol);
            let count = result
                .solid
                .triangulation(tol)
                .to_polygon()
                .faces()
                .triangle_iter()
                .count();
            // Refining the whole solid to get rid of one folded triangle takes far more.
            assert!(
                count < 5000,
                "{pyramid:?} {radii:?} {tol}: {count} triangles"
            );
        }
    }
}

#[test]
fn corner_follows_its_solid() {
    let (solid, ridges) = LEANING.solid();
    let radii = [1.5, 2.5, 2., 1.];
    let expected = samples(&fillet(&solid, ridges, radii));
    for scale in [0.1, 1., 10.] {
        let place = Matrix4::from_translation(Vector3::new(20., -30., 5.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
            * Matrix4::from_scale(scale);
        let moved = builder::transformed(&solid, place);
        let ids: Vec<_> = solid.edge_iter().map(|e| e.id()).collect();
        let moved_ids: Vec<_> = moved.edge_iter().map(|e| e.id()).collect();
        let ridges = ridges.map(|id| moved_ids[ids.iter().position(|&i| i == id).unwrap()]);
        let result = fillet(&moved, ridges, radii.map(|r| r * scale));
        for ((p, _), (q, _)) in expected.iter().zip(samples(&result)) {
            let gap = place.transform_point(*p).distance(q);
            assert!(gap < 1e-6 * scale.max(1.), "scale {scale}: {gap}");
        }
    }
}

#[test]
fn round_reaching_past_the_opposite_contact_is_rejected() {
    for pyramid in [A2, STEEP, FLAT, LEANING] {
        for large in 0..4 {
            let mut radii = [1.; 4];
            radii[large] = 6.;
            // The two faces away from the large round touch the others outside of it.
            let round = &pyramid.rounds(radii)[large];
            let contacts = pyramid.contacts(radii);
            let excess = (0..4)
                .map(|i| round.excess(contacts[i]))
                .fold(f64::MIN, f64::max);
            assert!(excess > 0.01, "{pyramid:?} {large} is possible: {excess}");

            let (solid, ridges) = pyramid.solid();
            let before = text(&solid);
            let mut selection: Vec<_> = ridges.into_iter().zip(radii).collect();
            for _ in 0..2 {
                let error = try_fillet_solid_edges_with_radii(&solid, &selection, TOL)
                    .err()
                    .unwrap_or_else(|| panic!("{pyramid:?} {large} accepted"));
                assert_eq!(error.code, Code::OutsideNeighbour, "{pyramid:?} {large}");
                assert_eq!(before, text(&solid), "input changed");
                selection.reverse();
            }
        }
    }
}
