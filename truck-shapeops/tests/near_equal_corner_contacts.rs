//! Rims whose corner radii nearly equal the fillet radius.
//!
//! The cap contact of such a corner is an arc of the radius difference: a real edge, a point
//! below the kernel tolerance, or a fold. Expected shapes come from the profile coordinates
//! alone. The removed material follows from the inner parallel curves of a tangent convex
//! profile, `A(d) = A - P d + π d²`, integrated over the height of the round. Folded corners
//! keep more, as their parallel curves end where the sides cross.
mod common;
use std::f64::consts::PI;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{
    fillet_solid_edges, try_fillet_solid_along_wire, try_fillet_solid_edges, BlendResult,
};

/// Corner arcs `(start, middle, end)` in counterclockwise order, joined by straight sides.
type Profile = [[Point3; 3]; 3];

struct Oracle {
    corners: Vec<(Point3, f64)>,
    /// Start, end and outward normal of the side leaving each corner.
    sides: Vec<(Point3, Point3, Vector3)>,
}

impl Oracle {
    fn new(profile: &Profile) -> Self {
        let corners = profile
            .iter()
            .map(|&[a, b, c]| {
                let (u, v) = (b - a, c - a);
                let twice = 2. * (u.x * v.y - u.y * v.x);
                let (uu, vv) = (u.magnitude2(), v.magnitude2());
                let to_center = Vector3::new(
                    (v.y * uu - u.y * vv) / twice,
                    (u.x * vv - v.x * uu) / twice,
                    0.,
                );
                (a + to_center, to_center.magnitude())
            })
            .collect();
        let sides = (0..3)
            .map(|i| {
                let (a, b) = (profile[i][2], profile[(i + 1) % 3][0]);
                (a, b, (b - a).cross(Vector3::unit_z()).normalize())
            })
            .collect();
        Self { corners, sides }
    }

    fn normals(&self, i: usize) -> [Vector3; 2] { [self.sides[(i + 2) % 3].2, self.sides[i].2] }

    fn area_and_perimeter(&self) -> (f64, f64) {
        let (mut area, mut perimeter) = (0., 0.);
        for (i, &(a, b, _)) in self.sides.iter().enumerate() {
            let (center, r) = self.corners[i];
            let previous = self.sides[(i + 2) % 3].1;
            let angle = (previous - center).angle(a - center).0;
            let cross = |p: Point3, q: Point3| (p.x * q.y - p.y * q.x) / 2.;
            area += cross(a, b) + cross(previous, a) + r * r * (angle - angle.sin()) / 2.;
            perimeter += a.distance(b) + r * angle;
        }
        (area, perimeter)
    }

    /// The turn and radius of every corner that the ball leaves before it reaches the wall.
    fn folds(&self, radius: f64) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.corners
            .iter()
            .enumerate()
            .filter_map(move |(i, &(_, r))| {
                let [n0, n1] = self.normals(i);
                let turn = n0.angle(n1).0;
                let gap = (radius - r) * (1. / (turn / 2.).cos() - 1.);
                (gap > TOLERANCE).then_some((turn, r))
            })
    }

    fn cap_area(&self, radius: f64) -> f64 {
        let (area, perimeter) = self.area_and_perimeter();
        let folds = self.folds(radius);
        let kept = folds.map(|(turn, r)| ((turn / 2.).tan() - turn / 2.) * (radius - r).powi(2));
        area - perimeter * radius + PI * radius * radius + kept.sum::<f64>()
    }

    fn volume(&self, height: f64, radius: f64, rims: f64) -> f64 {
        let (area, perimeter) = self.area_and_perimeter();
        let removed =
            perimeter * radius.powi(2) * (1. - PI / 4.) - PI * radius.powi(3) * (5. / 3. - PI / 2.);
        let folds = self.folds(radius);
        let kept = folds.map(|(turn, r)| common::blend::kept_by_fold(turn, r, radius));
        area * height - rims * (removed - kept.sum::<f64>())
    }

    /// Distance in plan from `p` to the closest centre of a ball touching the profile.
    fn distance_to_centers(&self, p: Point3, radius: f64) -> f64 {
        let end = |corner: usize, side: usize| {
            let (center, r) = self.corners[corner];
            if r > radius {
                return center + self.sides[side].2 * (r - radius);
            }
            // The ball meets the next side before reaching this corner.
            let [a, b] = [(corner + 2) % 3, corner].map(|i| {
                let (p, _, n) = self.sides[i];
                (n, p.to_vec().dot(n) - radius)
            });
            let determinant = a.0.x * b.0.y - a.0.y * b.0.x;
            Point3::new(
                (a.1 * b.0.y - b.1 * a.0.y) / determinant,
                (a.0.x * b.1 - b.0.x * a.1) / determinant,
                0.,
            )
        };
        (0..3)
            .flat_map(|i| {
                let (a, b) = (end(i, i), end((i + 1) % 3, i));
                let t = ((p - a).dot(b - a) / (b - a).magnitude2()).clamp(0., 1.);
                let (center, r) = self.corners[i];
                let [n0, n1] = self.normals(i);
                let q = p - center;
                let turns = n0.cross(q).z >= 0. && q.cross(n1).z >= 0.;
                let folds = self.folds(radius).any(|(_, folded)| folded == r);
                // From a folded corner to the crossing, each side has its own ball where it is the
                // closer one.
                let before_crossing = {
                    let up = Vector3::unit_z();
                    let depths = [n0, n1].map(|n| r - q.dot(n));
                    let near = usize::from(depths[1] < depths[0]);
                    let along = q.dot([n0.cross(up), up.cross(n1)][near]);
                    let reach = (radius - r) * (n0.angle(n1) / 2.).tan();
                    (folds && 0. <= along && along <= reach).then(|| (depths[near] - radius).abs())
                };
                [
                    Some(p.distance(a + (b - a) * t)),
                    (turns && (folds || r > radius)).then(|| (q.magnitude() - (r - radius)).abs()),
                    before_crossing,
                ]
            })
            .flatten()
            .fold(f64::INFINITY, f64::min)
    }
}

fn prism(profile: &Profile, height: f64) -> Solid {
    let ends = profile.map(|[a, _, b]| (builder::vertex(a), builder::vertex(b)));
    let wire: Wire = (0..3)
        .flat_map(|i| {
            [
                builder::circle_arc(&ends[i].0, &ends[i].1, profile[i][1]),
                builder::line(&ends[i].1, &ends[(i + 1) % 3].0),
            ]
        })
        .collect();
    let face: Face = builder::try_attach_plane(vec![wire]).unwrap();
    builder::tsweep(&face, Vector3::unit_z() * height)
}

/// A triangle whose corners carry exactly tangent arcs.
fn rounded_triangle(radii: [f64; 3], scale: f64) -> Profile {
    let points = [(0., 0.), (60., 0.), (15., 50.)].map(|(x, y)| Point3::new(x, y, 0.) * scale);
    std::array::from_fn(|i| {
        let p = points[i];
        let [a, b] = [2, 1].map(|j| (points[(i + j) % 3] - p).normalize());
        let half = a.angle(b).0 / 2.;
        let inward = (a + b).normalize();
        let reach = radii[i] / half.tan();
        let middle = p + inward * (radii[i] / half.sin() - radii[i]);
        [p + a * reach, middle, p + b * reach]
    })
}

/// The profile of OCCT's `bugs/modalg_4/bug828`. Its radii are 9.99999965, 10.00000080 and
/// 9.99999994, and its sides miss tangency by up to 2e-7 radians.
fn bug828() -> Profile {
    [
        [
            (-27.598139, -7.0408573),
            (-28.483755, -17.487625),
            (-19.555504, -22.983587),
        ],
        [
            (12.125083, -22.983587),
            (21.1572, -17.27554),
            (19.878168, -6.6677585),
        ],
        [
            (3.265825, 13.724955),
            (-4.7233953, 17.406338),
            (-12.529893, 13.351856),
        ],
    ]
    .map(|arc| arc.map(|(x, y)| Point3::new(x, y, 0.)))
}

fn rim(solid: &Solid, z: f64) -> Wire {
    solid
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - z).abs() < 1e-8))
        .unwrap()
        .boundaries()[0]
        .clone()
}

/// Area enclosed by the boundary of a horizontal face, integrated along its exact curves.
fn planar_area(face: &Face) -> f64 {
    let origin = face.boundaries()[0].front_vertex().unwrap().point();
    face.boundaries()
        .iter()
        .flatten()
        .map(|edge| {
            let curve = edge.oriented_curve();
            let (a, b) = curve.range_tuple();
            let h = (b - a) / 64.;
            let value = |i: i32| {
                let t = a + h * i as f64;
                (curve.subs(t) - origin).cross(curve.der(t)).z / 2.
            };
            let inner: f64 = (1..64)
                .map(|i| value(i) * if i % 2 == 0 { 2. } else { 4. })
                .sum();
            h * (value(0) + value(64) + inner) / 3.
        })
        .sum::<f64>()
        .abs()
}

#[cfg(feature = "step-test")]
fn read_step(text: &str) -> Solid {
    let table = truck_stepio::r#in::Table::from_step(text).unwrap();
    let entity = table.manifold_solid_brep.values().next().unwrap();
    let (solid, skipped) = table.to_compressed_solid(entity).unwrap();
    assert!(skipped.is_empty(), "{skipped:?}");
    let solid = solid.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Solid::extract(solid.unwrap()).unwrap()
}

/// Checks material, topology, STEP and that every round follows the ball of exactly `radius`.
/// Fitted rounds may use their fitting tolerance `fit`; analytic ones must meet `TOLERANCE`.
fn check(
    result: &BlendResult,
    profile: &Profile,
    height: f64,
    radius: f64,
    rims: &[f64],
    fit: f64,
) {
    let oracle = Oracle::new(profile);
    let solid = &result.solid;
    let tol = radius * 2e-4;
    let fitted = |f: &Face| matches!(f.surface(), Surface::Fillet(_));
    let accuracy = match result.generated_faces.iter().any(fitted) {
        true => fit.max(TOLERANCE),
        false => TOLERANCE,
    };
    let volume = oracle.volume(height, radius, rims.len() as f64);
    assert!(solid.is_geometric_consistent());
    assert_eq!(result.generated_faces.len(), 6 * rims.len());
    assert_eq!(solid.face_iter().count(), 8 + 6 * rims.len());
    common::assert_solid(solid, volume, &[0], tol);
    common::blend::assert_step(solid, volume, tol);
    for &z in rims {
        let cap = solid
            .face_iter()
            .find(|f| f.vertex_iter().all(|v| (v.point().z - z).abs() < 1e-8))
            .unwrap();
        let error = planar_area(cap) - oracle.cap_area(radius);
        assert!(
            error.abs() < oracle.area_and_perimeter().1 * accuracy,
            "cap area error {error}"
        );
    }
    let rounds: Shell = result.generated_faces.clone().into();
    for mesh in rounds.triangulation(tol).face_iter().map(|f| f.surface()) {
        for &p in mesh.unwrap().positions() {
            let level = if p.z > height / 2. {
                height - radius
            } else {
                radius
            };
            let plan = oracle.distance_to_centers(Point3::new(p.x, p.y, 0.), radius);
            let error = plan.hypot(p.z - level) - radius;
            assert!(error.abs() < accuracy, "{p:?} is {error} off the ball");
        }
    }
}

fn check_captured(solid: &Solid) {
    let before = serde_json::to_string(&solid.compress()).unwrap();
    let edges: Vec<_> = [0., 111.]
        .iter()
        .flat_map(|&z| rim(solid, z))
        .map(|e| e.id())
        .collect();
    assert_eq!(edges.len(), 12);
    let result = try_fillet_solid_edges(solid, &edges, 10., 5e-5).unwrap();
    check(&result, &bug828(), 111., 10., &[0., 111.], 5e-5);
    assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
}

#[test]
fn both_rims_of_the_occt_prism_follow_the_requested_ball() {
    check_captured(&prism(&bug828(), 111.));
}

#[cfg(feature = "step-test")]
#[test]
fn both_rims_of_the_captured_step_input_follow_the_requested_ball() {
    let text = include_str!("fixtures/near-equal-corner-contacts/bug828.input.p21");
    check_captured(&read_step(text));
}

#[test]
fn the_wire_seam_direction_and_placement_do_not_matter() {
    let solid = prism(&bug828(), 111.);
    let wire = rim(&solid, 111.);
    for offset in 0..wire.len() {
        let selected: Wire = (0..wire.len())
            .map(|i| wire[(i + offset) % wire.len()].clone())
            .collect();
        for selected in [selected.clone(), selected.inverse()] {
            let result = try_fillet_solid_along_wire(&solid, &selected, 10., 5e-5).unwrap();
            check(&result, &bug828(), 111., 10., &[111.], 5e-5);
        }
    }
    let placement = Matrix4::from_translation(Vector3::new(7., -11., 17.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    let placed = builder::transformed(&solid, placement);
    let index = solid
        .face_iter()
        .position(|f| f.vertex_iter().all(|v| (v.point().z - 111.).abs() < 1e-8))
        .unwrap();
    let wire = placed.boundaries()[0][index].boundaries()[0].clone();
    let result = try_fillet_solid_along_wire(&placed, &wire, 10., 5e-5).unwrap();
    let volume = Oracle::new(&bug828()).volume(111., 10., 1.);
    common::assert_solid(&result.solid, volume, &[0], 0.002);
    common::blend::assert_step(&result.solid, volume, 0.002);
}

/// Larger corners used to fail up to a difference near 1e-2, some only after exhausting memory.
#[test]
fn corners_slightly_larger_than_the_fillet_keep_their_exact_contact() {
    // On a regression the cheap failure precedes the ones that exhaust memory.
    for difference in [1e-3, 1e-2, 1e-5, 2e-6, 5e-7, 6e-8, 1e-9, 0.] {
        for (scale, tol, nears) in [(1., 5e-5, 1..=2), (0.1, 1e-3, 3..=3), (10., 1e-6, 3..=3)] {
            for near in nears {
                let radii = std::array::from_fn(|i| {
                    if i < near {
                        10. * scale + difference
                    } else {
                        12. * scale
                    }
                });
                let profile = rounded_triangle(radii, scale);
                let height = 40. * scale;
                let solid = prism(&profile, height);
                let wire = rim(&solid, height);
                let result = try_fillet_solid_along_wire(&solid, &wire, 10. * scale, tol)
                    .unwrap_or_else(|e| panic!("{difference:e} {scale} {near}: {e}"));
                check(&result, &profile, height, 10. * scale, &[height], tol);
            }
        }
    }
}

#[test]
fn slightly_smaller_corners_collapse_until_the_ball_leaves_the_wall() {
    // At this corner the ball ends 0.68 times the radius difference away from the wall. Beyond
    // `TOLERANCE` the sphere splits into a wedge of a torus and a crease between both sides.
    for (difference, collapsed) in [
        (1e-9, true),
        (1e-7, true),
        (5e-7, true),
        (1.4e-6, true),
        (1.6e-6, false),
        (1e-4, false),
        (1., false),
    ] {
        let half = Vector3::new(15., 50., 0.).angle(Vector3::unit_x()).0 / 2.;
        let gap = difference * (1. / half.sin() - 1.);
        let profile = rounded_triangle([10. - difference, 12., 12.], 1.);
        let solid = prism(&profile, 40.);
        let wire = rim(&solid, 40.);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        let result = try_fillet_solid_along_wire(&solid, &wire, 10., 5e-5)
            .unwrap_or_else(|e| panic!("{difference:e}: {e}"));
        assert_eq!(gap <= TOLERANCE, collapsed, "gap {gap:e}");
        let corners: Vec<_> = (result.generated_faces.iter())
            .filter(|face| face.boundaries()[0].len() == 3)
            .map(|face| face.oriented_surface().elementary().unwrap())
            .collect();
        let [(corner, true)] = corners[..] else {
            panic!("{difference:e}: {corners:?}");
        };
        assert_eq!(matches!(corner, Elementary::Sphere { .. }), collapsed);
        assert_eq!(matches!(corner, Elementary::Torus { .. }), !collapsed);
        check(&result, &profile, 40., 10., &[40.], 5e-5);
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}

#[test]
fn an_open_rim_crosses_a_near_equal_corner() {
    let cube = common::modeling::cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let upright = common::blend::edge_through(&cube.boundaries()[0], Point3::new(0., 0., 5.));
    for difference in [-1e-6, -3e-7, 3e-7, 2e-6, 1e-4] {
        let first: f64 = 1. + difference;
        let solid = fillet_solid_edges(&cube, &[upright.id()], first, 1e-3)
            .unwrap()
            .solid;
        let top = rim(&solid, 10.);
        let chain = |e: &Edge| {
            let c = e.oriented_curve();
            let (a, b) = c.range_tuple();
            let p = c.subs((a + b) / 2.);
            p.x < 9. && p.y < 9.
        };
        let start = (0..top.len())
            .find(|&i| chain(&top[i]) && !chain(&top[(i + top.len() - 1) % top.len()]))
            .unwrap();
        let wire: Wire = (0..3)
            .map(|i| top[(start + i) % top.len()].clone())
            .collect();
        assert!(wire.iter().all(chain));
        let result = try_fillet_solid_along_wire(&solid, &wire, 1., 1e-3)
            .unwrap_or_else(|e| panic!("{difference:e}: {e}"));
        // The quarter turn removes the same section as a straight run, less r³/6 per radian.
        let length = 2. * (10. - first) + PI / 2. * first;
        let expected = 1000.
            - first * first * (1. - PI / 4.) * 10.
            - (length * (1. - PI / 4.) - PI / 2. * (5. / 6. - PI / 4.));
        common::assert_solid(&result.solid, expected, &[0], 1e-3);
        common::blend::assert_step(&result.solid, expected, 1e-3);
    }
}
