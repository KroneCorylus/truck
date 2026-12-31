//! Rims with corner arcs tighter than the fillet.
//!
//! The ball turns such a corner before it reaches the arc. The rounds of both walls meet in a
//! crease, and the arc keeps a wedge of the round around its axis. Every expected shape comes
//! from the profile alone: at each height the round leaves an inner parallel curve of the
//! profile, whose corners are sharp once the parallel distance exceeds the corner radius.
mod common;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, PI};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{try_fillet_solid_along_wire, try_fillet_solid_edges, BlendResult};

const TOL: f64 = 1e-3;

/// A corner point of a counterclockwise polygon and the radius that rounds it.
type Corner = ((f64, f64), f64);

struct Profile {
    /// Corner, radius, turn from the side before to the side after (negative where concave).
    corners: Vec<(Point3, f64, f64)>,
    pieces: usize,
}

impl Profile {
    fn new(corners: &[Corner], pieces: usize) -> Self {
        let points: Vec<_> = (corners.iter())
            .map(|&((x, y), _)| Point3::new(x, y, 0.))
            .collect();
        let n = points.len();
        let corners = (0..n).map(|i| {
            let before = points[i] - points[(i + n - 1) % n];
            let after = points[(i + 1) % n] - points[i];
            let turn = before.cross(after).z.atan2(before.dot(after));
            (points[i], corners[i].1, turn)
        });
        Self {
            corners: corners.collect(),
            pieces,
        }
    }

    fn side(&self, i: usize) -> Vector3 {
        let n = self.corners.len();
        (self.corners[(i + 1) % n].0 - self.corners[i].0).normalize()
    }

    fn inward(&self, i: usize) -> Vector3 { Vector3::unit_z().cross(self.side(i)) }

    /// Centre of the arc at corner `i`, and its points from the side before to the side after.
    fn arc(&self, i: usize) -> (Point3, Vec<Point3>) {
        let (p, r, turn) = self.corners[i];
        let before = (i + self.corners.len() - 1) % self.corners.len();
        let start = p - self.side(before) * r * (turn.abs() / 2.).tan();
        let center = start + self.inward(before) * r * turn.signum();
        let points = (0..=2 * self.pieces).map(|k| {
            let angle = Rad(turn * k as f64 / (2 * self.pieces) as f64);
            center + Matrix3::from_angle_z(angle) * (start - center)
        });
        (center, points.collect())
    }

    fn prism(&self, height: f64) -> Solid {
        let n = self.corners.len();
        let arcs: Vec<_> = (0..n).map(|i| self.arc(i).1).collect();
        let vertices: Vec<Vec<_>> = (arcs.iter())
            .map(|arc| {
                arc.iter()
                    .step_by(2)
                    .copied()
                    .map(builder::vertex)
                    .collect()
            })
            .collect();
        let wire: Wire = (0..n)
            .flat_map(|i| {
                let turn = (0..self.pieces).map(|k| {
                    let [a, b] = [&vertices[i][k], &vertices[i][k + 1]];
                    builder::circle_arc(a, b, arcs[i][2 * k + 1])
                });
                let side = builder::line(vertices[i].last().unwrap(), &vertices[(i + 1) % n][0]);
                turn.chain([side]).collect::<Vec<_>>()
            })
            .collect();
        let face: Face = builder::try_attach_plane(vec![wire]).unwrap();
        builder::tsweep(&face, Vector3::unit_z() * height)
    }

    /// Area inside the parallel curve at the distance `d` within the profile.
    fn area(&self, d: f64) -> f64 {
        let n = self.corners.len();
        let moved: Vec<_> = (0..n)
            .map(|i| {
                let (p, _, turn) = self.corners[i];
                let before = self.side((i + n - 1) % n);
                let inward = self.inward((i + n - 1) % n);
                p + (inward - before * (turn / 2.).tan()) * d
            })
            .collect();
        let polygon: f64 = (0..n)
            .map(|i| moved[i].to_vec().cross(moved[(i + 1) % n].to_vec()).z / 2.)
            .sum();
        let corners = self.corners.iter().map(|&(_, r, turn)| {
            let r = (r - d * turn.signum()).max(0.);
            turn.signum() * ((turn / 2.).tan().abs() - turn.abs() / 2.) * r * r
        });
        polygon - corners.sum::<f64>()
    }

    /// Volume of the prism with `rims` rounded rims, by Simpson's rule over the angle of the
    /// round between the radii where a corner sharpens.
    fn volume(&self, height: f64, radius: f64, rims: usize) -> f64 {
        let angle = |d: f64| (1. - d / radius).acos();
        let mut stations: Vec<_> = (self.corners.iter())
            .filter(|(_, r, turn)| *turn > 0. && *r < radius)
            .map(|&(_, r, _)| angle(r))
            .chain([0., FRAC_PI_2])
            .collect();
        stations.sort_by(f64::total_cmp);
        let lost = |t: f64| (self.area(0.) - self.area(radius * (1. - t.cos()))) * t.cos();
        let removed: f64 = (stations.windows(2))
            .map(|w| {
                let h = (w[1] - w[0]) / 400.;
                let inner = (1..400).map(|i| lost(w[0] + h * i as f64) * (2 + i % 2 * 2) as f64);
                h / 3. * (lost(w[0]) + lost(w[1]) + inner.sum::<f64>())
            })
            .sum();
        self.area(0.) * height - rims as f64 * radius * removed
    }

    /// The distance to the nearest wall in front of `p`, in plan.
    fn depth(&self, p: Point3) -> f64 {
        let (n, p) = (self.corners.len(), Point3::new(p.x, p.y, 0.));
        let ahead = |t: f64| t >= -1e-9;
        let sides = (0..n).filter_map(|i| {
            let (a, b) = (self.arc(i).1[2 * self.pieces], self.arc((i + 1) % n).1[0]);
            let between = ahead((p - a).dot(self.side(i))) && ahead((b - p).dot(self.side(i)));
            between.then(|| (p - a).dot(self.inward(i)))
        });
        let arcs = (0..n).filter_map(|i| {
            let (center, arc) = self.arc(i);
            let (_, r, turn) = self.corners[i];
            let [a, b] = [arc[0], arc[2 * self.pieces]].map(|end| (end - center) * turn.signum());
            let q = p - center;
            let between = ahead(a.cross(q).z) && ahead(q.cross(b).z);
            between.then(|| (r - q.magnitude()) * turn.signum())
        });
        sides
            .chain(arcs)
            .filter(|&d| ahead(d))
            .fold(f64::INFINITY, f64::min)
    }
}

fn rim(solid: &Solid, z: f64) -> Wire {
    let level = |f: &&Face| f.vertex_iter().all(|v| (v.point().z - z).abs() < 1e-8);
    let cap = solid.face_iter().find(level).unwrap();
    cap.boundaries()[0].clone()
}

fn assert_history(input: &Solid, result: &BlendResult) {
    let faces: HashSet<_> = result.solid.face_iter().map(|f| f.id()).collect();
    let kept = input.face_iter().map(|old| {
        let replaced = result.modified_faces.iter().find(|(id, _)| *id == old.id());
        replaced.map_or(old.id(), |(_, new)| new.id())
    });
    let generated = result.generated_faces.iter().map(|f| f.id());
    let accounted: Vec<_> = kept.chain(generated).collect();
    assert_eq!(accounted.len(), faces.len());
    assert_eq!(accounted.into_iter().collect::<HashSet<_>>(), faces);
}

/// Checks material, history, STEP and that every point of a round lies on the ball of `radius`
/// that rolls along the nearest wall, inside no other wall's round.
fn check(input: &Solid, result: &BlendResult, profile: &Profile, height: f64, radius: f64) {
    let rims = result.generated_faces.len() / (profile.corners.len() * (profile.pieces + 1));
    let volume = profile.volume(height, radius, rims);
    assert!(result.solid.is_geometric_consistent());
    assert_history(input, result);
    common::assert_solid(&result.solid, volume, &[0], TOL);
    common::blend::assert_step(&result.solid, volume, TOL);
    let rounds: Shell = result.generated_faces.clone().into();
    for face in rounds.triangulation(TOL).face_iter() {
        let mut mesh = face.surface().unwrap();
        mesh.remove_unused_attrs();
        for &p in mesh.positions() {
            let level = p.z.max(height - p.z) - (height - radius);
            let ball = (radius - profile.depth(p)).hypot(level) - radius;
            assert!(ball.abs() < TOLERANCE, "{p:?} is {ball:e} off the ball");
        }
    }
}

/// The rounds that end in the apex of a fold: parts of a torus with a tube of `radius`.
fn wedges(result: &BlendResult, radius: f64) -> usize {
    let wedge = |face: &&Face| match face.oriented_surface().elementary() {
        Some((Elementary::Torus { minor, .. }, true)) => {
            assert!((minor - radius).abs() < TOLERANCE);
            face.boundaries()[0].len() == 3
        }
        _ => false,
    };
    result.generated_faces.iter().filter(wedge).count()
}

const PLATE: [Corner; 4] = [
    ((0., 0.), 3.),
    ((60., 0.), 5.),
    ((60., 40.), 12.),
    ((0., 40.), 8.),
];
const TRIANGLE: [Corner; 3] = [((0., 0.), 2.), ((60., 0.), 4.), ((15., 50.), 3.)];
const ELBOW: [Corner; 6] = [
    ((0., 0.), 3.),
    ((60., 0.), 4.),
    ((60., 25.), 12.),
    ((25., 25.), 5.),
    ((25., 60.), 3.),
    ((0., 60.), 8.),
];

#[test]
fn tight_corners_of_a_rim_fold_into_creases() {
    for (corners, folds) in [(&PLATE[..], 2), (&TRIANGLE, 3), (&ELBOW, 3)] {
        for pieces in [1, 2] {
            let profile = Profile::new(corners, pieces);
            let solid = profile.prism(20.);
            let before = serde_json::to_string(&solid.compress()).unwrap();
            for wire in [rim(&solid, 20.), rim(&solid, 20.).inverse()] {
                let result = try_fillet_solid_along_wire(&solid, &wire, 8., TOL).unwrap();
                assert_eq!(wedges(&result, 8.), folds * pieces);
                check(&solid, &result, &profile, 20., 8.);
            }
            assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
        }
    }
}

#[test]
fn both_rims_fold_in_one_operation() {
    let profile = Profile::new(&PLATE, 1);
    let solid = profile.prism(20.);
    let edges: Vec<_> = [0., 20.]
        .iter()
        .flat_map(|&z| rim(&solid, z))
        .map(|e| e.id())
        .collect();
    let result = try_fillet_solid_edges(&solid, &edges, 8., TOL).unwrap();
    assert_eq!(wedges(&result, 8.), 4);
    check(&solid, &result, &profile, 20., 8.);
}

/// The wedge narrows with the difference of the radii and widens to half the ball at a corner
/// that is almost sharp.
#[test]
fn folds_hold_from_nearly_equal_radii_to_nearly_sharp_corners() {
    for difference in [4., 7.9, 7.999, 0.1, 1e-2, 1e-3, 1e-4, 1e-5, 2.5e-6] {
        let corners = TRIANGLE.map(|(p, _)| (p, 8. - difference));
        let profile = Profile::new(&corners, 1);
        let solid = profile.prism(20.);
        let result = try_fillet_solid_along_wire(&solid, &rim(&solid, 20.), 8., TOL)
            .unwrap_or_else(|e| panic!("{difference:e}: {e}"));
        assert_eq!(wedges(&result, 8.), 3, "{difference:e}");
        check(&solid, &result, &profile, 20., 8.);
    }
}

/// Checks that the one crease over the axis of every arc is on the balls of both walls.
fn assert_creases(result: &BlendResult, profile: &Profile, height: f64, radius: f64, limit: f64) {
    let n = profile.corners.len();
    for (i, &(corner, r, turn)) in profile.corners.iter().enumerate() {
        let (axis, _) = profile.arc(i);
        let reach = 1.01 * (radius - r) / (turn / 2.).cos();
        let near =
            |p: Point3| (p.x - axis.x).hypot(p.y - axis.y) < reach && p.z > height - radius / 2.;
        let creases: HashMap<_, _> = (result.solid.edge_iter())
            .filter(|e| near(e.front().point()) && near(e.back().point()))
            .map(|e| (e.id(), e.curve()))
            .collect();
        assert_eq!(creases.len(), 1);
        let walls = [(i + n - 1) % n, i].map(|side| profile.inward(side));
        for curve in creases.values() {
            let (a, b) = curve.range_tuple();
            for k in 0..=32 {
                let p = curve.subs(a + (b - a) * k as f64 / 32.);
                for inward in walls {
                    let depth = (p - corner).dot(inward);
                    let error = (radius - depth).hypot(p.z - height + radius) - radius;
                    assert!(error.abs() < limit, "{p:?} is {error:e} off the ball");
                }
            }
        }
    }
}

/// A crease spans about the relative difference of the radii as an angle. STEP cannot tell the
/// smallest ones from a whole ellipse. Their chord is as close as `TOLERANCE` only while the
/// radius is not too large.
#[test]
fn creases_are_on_both_balls_in_models_of_any_size() {
    let needle = [((0., 0.), 0.), ((128., -24.), 0.), ((128., 24.), 0.)];
    let prism = |corners: &[Corner], radius: f64, ratio: f64| {
        let scale = radius / 8.;
        let corners: Vec<_> = (corners.iter())
            .map(|&((x, y), _)| ((x * scale, y * scale), radius * (1. - ratio)))
            .collect();
        let profile = Profile::new(&corners, 1);
        (profile.prism(20. * scale), profile, scale)
    };
    for corners in [&PLATE[..], &TRIANGLE, &needle] {
        for radius in [8., 1e5, 1e6] {
            for ratio in [1.9e-6, 2.1e-6, 5e-6, 9.9e-6, 1.01e-5] {
                let (solid, profile, scale) = prism(corners, radius, ratio);
                let (height, tol) = (20. * scale, TOL * radius);
                let result = try_fillet_solid_along_wire(&solid, &rim(&solid, height), radius, tol)
                    .unwrap_or_else(|e| panic!("{ratio:e} of {radius:e}: {e}"));
                assert!(result.solid.is_geometric_consistent());
                let limit = if ratio < 2e-6 {
                    TOLERANCE
                } else {
                    1e-13 * radius
                };
                assert_creases(&result, &profile, height, radius, limit);
                let volume = profile.volume(height, radius, 1);
                common::assert_solid(&result.solid, volume, &[0], tol);
                // Writing takes seconds in large models, and only the angle decides how a crease
                // is read.
                if radius == 8. || (radius, ratio) == (1e5, 2.1e-6) {
                    common::blend::assert_step(&result.solid, volume, tol);
                }
            }
        }
        // The chord of this crease is 4.5e-6 off.
        let (solid, _, scale) = prism(corners, 1e7, 1.9e-6);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        let wire = rim(&solid, 20. * scale);
        let error = try_fillet_solid_along_wire(&solid, &wire, 1e7, TOL * 1e7).err();
        assert_eq!(error.unwrap().code, Code::BlendConstructionFailed);
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}

/// OCCT's `blend/simple/X1`: a block with one rounded corner and a boss, filleted along the two
/// sides of its cap that this corner joins.
#[test]
fn an_open_rim_folds_at_its_corner() {
    let block = common::modeling::cuboid(Point3::new(-50., -50., 0.), Point3::new(50., 50., 100.));
    let upright = common::blend::edge_through(&block.boundaries()[0], Point3::new(-50., 50., 50.));
    let rounded = try_fillet_solid_edges(&block, &[upright.id()], 10., TOL).unwrap();
    let side = |p: Point3| (p.x + 50.).abs() < 1e-8 || (p.y - 50.).abs() < 1e-8;
    let corner = |p: Point3| p.x < -40. && p.y > 40.;
    let top = rim(&rounded.solid, 100.);
    let picked = |e: &Edge| {
        let curve = e.oriented_curve();
        let (a, b) = curve.range_tuple();
        let p = curve.subs((a + b) / 2.);
        side(p) || corner(p)
    };
    let start = (0..top.len())
        .find(|&i| picked(&top[i]) && !picked(&top[(i + top.len() - 1) % top.len()]))
        .unwrap();
    let wire: Wire = (0..3)
        .map(|i| top[(start + i) % top.len()].clone())
        .collect();
    assert!(wire.iter().all(picked));
    let axis = Point3::new(-40., 40., 0.);
    let placement = Matrix4::from_translation(Vector3::new(700., -300., 90.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    // Material above the inset at which the round is `d` deep: two strips, their common corner
    // and what the arc leaves of it.
    let inset = |d: f64| 200. * d - d * d + (PI / 4. - 1.) * (100. - (10. - d).max(0.).powi(2));
    let steps = 4000;
    let removed: f64 = [(0., 5_f64), (5., 15.)]
        .map(|(a, b)| {
            // Over the distance from the contact line, `s = 15 sin t`.
            let [a, b] = [a, b].map(|s: f64| (s / 15.).asin());
            let h = (b - a) / steps as f64;
            let at = |i: usize| {
                let t = a + h * i as f64;
                inset(15. - 15. * t.sin()) * 15. * t.sin()
            };
            let inner: f64 = (1..steps).map(|i| at(i) * (2 + i % 2 * 2) as f64).sum();
            h / 3. * (at(0) + at(steps) + inner)
        })
        .iter()
        .sum();
    let volume = 1e6 - (1. - PI / 4.) * 100. * 100. - removed;
    for placement in [Matrix4::identity(), placement] {
        let solid = builder::transformed(&rounded.solid, placement);
        let edges: Vec<_> = solid.edge_iter().collect();
        let ids: Vec<_> = rounded.solid.edge_iter().map(|e| e.id()).collect();
        let wire: Wire = wire
            .iter()
            .map(|e| {
                let edge = &edges[ids.iter().position(|id| *id == e.id()).unwrap()];
                let start = placement.transform_point(e.front().point());
                match edge.front().point().distance(start) < 1e-9 {
                    true => edge.clone(),
                    false => edge.inverse(),
                }
            })
            .collect();
        for wire in [wire.clone(), wire.inverse()] {
            let result = try_fillet_solid_along_wire(&solid, &wire, 15., TOL).unwrap();
            assert_history(&solid, &result);
            assert_eq!((result.generated_faces.len(), wedges(&result, 15.)), (3, 1));
            common::assert_solid(&result.solid, volume, &[0], TOL);
            common::blend::assert_step(&result.solid, volume, TOL);
            // The crease runs halfway between the walls, from the axis of the arc to the cap.
            let local = placement.invert().unwrap();
            let vertices: Vec<_> = (result.solid.vertex_iter())
                .map(|v| local.transform_point(v.point()))
                .collect();
            let apex = Point3::new(axis.x, axis.y, 85. + 200_f64.sqrt());
            for point in [apex, Point3::new(-35., 35., 100.)] {
                assert!(
                    vertices.iter().any(|p| p.distance(point) < 1e-8),
                    "{point:?}"
                );
            }
        }
    }
}

#[test]
fn folds_without_room_are_rejected() {
    let cases: [(&str, &[Corner], f64, f64); 4] = [
        // The creases at both ends of a side would cross.
        (
            "short side",
            &[
                ((0., 0.), 3.),
                ((15., 0.), 3.),
                ((15., 60.), 3.),
                ((0., 60.), 3.),
            ],
            8.,
            20.,
        ),
        // The round is taller than the wall.
        ("low wall", &PLATE, 8., 7.),
        // The first corner leaves no straight side towards the second one.
        (
            "no side",
            &[
                ((0., 0.), 3.),
                ((17.5, 0.), 14.),
                ((17.5, 60.), 3.),
                ((0., 60.), 3.),
            ],
            8.,
            20.,
        ),
        // The ball is as wide as the plate.
        (
            "narrow plate",
            &[
                ((0., 0.), 3.),
                ((60., 0.), 3.),
                ((60., 16.), 3.),
                ((0., 16.), 3.),
            ],
            8.,
            20.,
        ),
    ];
    for (name, corners, radius, height) in cases {
        let solid = Profile::new(corners, 1).prism(height);
        let before = serde_json::to_string(&solid.compress()).unwrap();
        let error = try_fillet_solid_along_wire(&solid, &rim(&solid, height), radius, TOL)
            .err()
            .unwrap_or_else(|| panic!("{name} was built"));
        assert!(
            [Code::BlendConstructionFailed, Code::OutsideNeighbour].contains(&error.code),
            "{name}: {error}"
        );
        assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
    }
}
