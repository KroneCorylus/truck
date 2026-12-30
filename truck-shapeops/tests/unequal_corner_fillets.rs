//! Junctions between fillets of different radii: rolling corners, creases and tangent patches.
//! Volumes come from section integrals written here, not from the kernel or another modeler.

mod common;
use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

const TOL: f64 = 0.001;

/// Outward faces, each a list of vertex loops with the outer loop first.
fn polyhedron(points: &[[f64; 3]], faces: &[Vec<usize>]) -> Solid {
    let vertices = builder::vertices(points.iter().map(|&p| Point3::from(p)));
    let mut edges = HashMap::new();
    let shell = faces
        .iter()
        .map(|face| {
            let wire: Wire = (0..face.len())
                .map(|i| {
                    let (a, b) = (face[i], face[(i + 1) % face.len()]);
                    let edge = edges
                        .entry((a.min(b), a.max(b)))
                        .or_insert_with(|| builder::line(&vertices[a.min(b)], &vertices[a.max(b)]));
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
    Solid::new(vec![shell])
}

/// Extrudes a counterclockwise outline from `z = low` to `z = high`.
fn prism(outline: &[[f64; 2]], low: f64, high: f64) -> Solid {
    let n = outline.len();
    let points: Vec<_> = [low, high]
        .into_iter()
        .flat_map(|z| outline.iter().map(move |p| [p[0], p[1], z]))
        .collect();
    let mut faces = vec![(0..n).rev().collect::<Vec<_>>(), (n..2 * n).collect()];
    faces.extend((0..n).map(|i| vec![i, (i + 1) % n, n + (i + 1) % n, n + i]));
    polyhedron(&points, &faces)
}

type Selection = Vec<([f64; 3], [f64; 3], f64)>;

fn select(solid: &Solid, wanted: &Selection, place: Matrix4, scale: f64) -> Vec<(EdgeID, f64)> {
    wanted
        .iter()
        .map(|&(p, q, r)| {
            let [p, q] = [p, q].map(|p| place.transform_point(Point3::from(p)));
            let edge = solid
                .edge_iter()
                .find(|e| {
                    let (a, b) = (e.front().point(), e.back().point());
                    (a.near(&p) && b.near(&q)) || (a.near(&q) && b.near(&p))
                })
                .unwrap();
            (edge.id(), r * scale)
        })
        .collect()
}

fn text(solid: &Solid) -> String { serde_json::to_string(&solid.compress()).unwrap() }

/// Applies the fillet in several selection orders and checks everything that does not depend
/// on the particular corner: input, history, topology, geometry, and order independence.
fn fillet(solid: &Solid, selection: &[(EdgeID, f64)], generated: usize) -> BlendResult {
    let before = text(solid);
    let mut orders = vec![selection.to_vec()];
    orders.push(selection.iter().rev().copied().collect());
    let mut rotated = selection.to_vec();
    rotated.rotate_left(1);
    orders.push(rotated);
    let mut results = orders
        .iter()
        .map(|order| try_fillet_solid_edges_with_radii(solid, order, TOL).unwrap())
        .collect::<Vec<_>>();
    assert_eq!(before, text(solid), "input changed");
    let result = results.remove(0);
    for other in &results {
        assert_eq!(text(&result.solid), text(&other.solid), "order dependence");
    }
    assert!(result.solid.is_geometric_consistent());
    assert_eq!(result.generated_faces.len(), generated);
    let old: Vec<_> = solid.face_iter().map(|f| f.id()).collect();
    let new: Vec<_> = result.solid.face_iter().map(|f| f.id()).collect();
    assert_eq!(new.len(), old.len() + generated);
    let changed: Vec<_> = old
        .iter()
        .zip(&new)
        .filter(|(a, b)| a != b)
        .map(|(a, b)| (*a, *b))
        .collect();
    let modified: Vec<_> = result
        .modified_faces
        .iter()
        .map(|(a, b)| (*a, b.id()))
        .collect();
    assert_eq!(modified, changed);
    let added: Vec<_> = result.generated_faces.iter().map(|f| f.id()).collect();
    assert_eq!(added, new[old.len()..]);
    result
}

/// The largest normal angle across each edge shared by two generated faces.
fn joins(result: &BlendResult) -> Vec<f64> {
    let faces = &result.generated_faces;
    let mut angles = Vec::new();
    for (i, face) in faces.iter().enumerate() {
        for edge in face.edge_iter() {
            for other in &faces[i + 1..] {
                if !other.edge_iter().any(|e| e.id() == edge.id()) {
                    continue;
                }
                let curve = edge.curve();
                let (a, b) = curve.range_tuple();
                let angle = (0..=32)
                    .map(|k| {
                        let p = curve.subs(a + (b - a) * k as f64 / 32.);
                        let [n, m] = [face, other].map(|f| {
                            let surface = f.oriented_surface();
                            let (u, v) = surface.search_nearest_parameter(p, None, 100).unwrap();
                            assert!(surface.subs(u, v).distance(p) < 1e-5);
                            surface.normal(u, v).normalize()
                        });
                        n.cross(m).magnitude().atan2(n.dot(m))
                    })
                    .fold(0., f64::max);
                angles.push(angle);
            }
        }
    }
    angles
}

fn domain(surface: &Surface) -> ((f64, f64), (f64, f64)) {
    let (u, v) = surface.try_range_tuple();
    (u.unwrap(), v.unwrap())
}

fn cylinder_radii(result: &BlendResult) -> Vec<f64> {
    let mut radii: Vec<_> = result
        .generated_faces
        .iter()
        .filter_map(|f| match f.oriented_surface().elementary()?.0 {
            Elementary::Cylinder { radius, .. } => Some(radius),
            _ => None,
        })
        .collect();
    radii.sort_by(f64::total_cmp);
    radii
}

fn integrate(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let n = 2000;
    let h = (b - a) / n as f64;
    let sum: f64 = (0..=n)
        .map(|i| {
            let weight = match i {
                0 => 1.,
                _ if i == n => 1.,
                _ if i % 2 == 1 => 4.,
                _ => 2.,
            };
            weight * f(a + h * i as f64)
        })
        .sum();
    sum * h / 3.
}

/// Section area outside a unit quarter round, and its first moment from the wall.
const AREA: f64 = 1. - FRAC_PI_4;
const MOMENT: f64 = 5. / 6. - FRAC_PI_4;

/// Material between a sharp and a rounded rim around a quarter cylinder of radius `pivot`.
/// Every radial half-plane sees a right angle rounded by a true circle, so Pappus applies.
/// `side` is -1 when the rounded material lies inside the cylinder and 1 outside it.
fn rolling_corner(pivot: f64, [from, to]: [f64; 2], side: f64) -> f64 {
    integrate(
        |angle| {
            let s = angle / FRAC_PI_2;
            let r = from + (to - from) * s * s * (3. - 2. * s);
            pivot * AREA * r * r + side * MOMENT * r.powi(3)
        },
        0.,
        FRAC_PI_2,
    )
}

#[test]
fn convex_corner_rolls_the_smaller_rounds_over_the_largest() {
    let size = [10., 9., 8.];
    let input = common::modeling::cuboid(Point3::origin(), Point3::from(size));
    for (radii, scale, moved) in [
        ([1., 2., 3.], 1., false),
        ([3., 1., 2.], 1., true),
        ([2., 2., 4.], 0.1, true),
        ([3., 1., 1.], 1., false),
    ] {
        let place = if moved {
            Matrix4::from_translation(Vector3::new(2., -3., 5.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                * Matrix4::from_scale(scale)
        } else {
            Matrix4::from_scale(scale)
        };
        let solid = builder::transformed(&input, place);
        let axes: Selection = (0..3)
            .map(|k| {
                let mut end = [0.; 3];
                end[k] = size[k];
                ([0.; 3], end, radii[k])
            })
            .collect();
        let result = fillet(&solid, &select(&solid, &axes, place, scale), 4);
        let pivot = (0..3)
            .max_by(|&a, &b| radii[a].total_cmp(&radii[b]))
            .unwrap();
        let (large, others) = (radii[pivot], [(pivot + 1) % 3, (pivot + 2) % 3]);
        let mut volume = size.iter().product::<f64>() - AREA * large * large * size[pivot];
        for k in others {
            volume -= AREA * radii[k] * radii[k] * (size[k] - large);
        }
        volume -= rolling_corner(large, others.map(|k| radii[k]), -1.);
        common::assert_solid(&result.solid, volume * scale.powi(3), &[0], TOL * scale);
        common::blend::assert_step(&result.solid, volume * scale.powi(3), TOL * scale);

        let mut expected = radii.map(|r| r * scale);
        expected.sort_by(f64::total_cmp);
        let measured = cylinder_radii(&result);
        assert_eq!(measured.len(), 3);
        for (a, b) in measured.iter().zip(expected) {
            assert!((a - b).abs() < 1e-6, "{measured:?}");
        }
        let joins = joins(&result);
        assert_eq!(joins.len(), 3);
        assert!(joins.iter().all(|&angle| angle < 1e-3), "{joins:?}");
        // Both rounds reach the corner patch exactly where the largest round begins.
        for k in others {
            let mut contact = Point3::origin();
            contact[k] = large;
            contact[pivot] = 0.;
            let third = 3 - k - pivot;
            contact[third] = radii[k];
            let contact = place.transform_point(contact);
            assert!(
                result
                    .solid
                    .vertex_iter()
                    .any(|v| v.point().distance(contact) < 1e-6),
                "missing contact {contact:?}"
            );
        }
    }
}

#[test]
fn plate_corner_matches_the_exact_torus() {
    // OCCT blend/simple/A4: a radius 10 upright and two radius 5 rims on a 10 thick plate.
    let solid = common::modeling::cuboid(Point3::origin(), Point3::new(100., 100., 10.));
    let selection = select(
        &solid,
        &vec![
            ([100., 0., 0.], [100., 0., 10.], 10.),
            ([100., 0., 10.], [100., 100., 10.], 5.),
            ([0., 0., 10.], [100., 0., 10.], 5.),
        ],
        Matrix4::identity(),
        1.,
    );
    let result = fillet(&solid, &selection, 4);
    let volume = 100_000. - AREA * (1000. + 2. * 25. * 90.) - rolling_corner(10., [5., 5.], -1.);
    common::assert_solid(&result.solid, volume, &[0], TOL);
    let corner = result
        .generated_faces
        .iter()
        .find(|f| f.oriented_surface().elementary().is_none())
        .unwrap()
        .oriented_surface();
    let ((u0, u1), (v0, v1)) = domain(&corner);
    for i in 0..=16 {
        for j in 0..=16 {
            let p = corner.subs(
                u0 + (u1 - u0) * i as f64 / 16.,
                v0 + (v1 - v0) * j as f64 / 16.,
            );
            let ring = (p.x - 90.).hypot(p.y - 10.) - 5.;
            assert!((ring.hypot(p.z - 5.) - 5.).abs() < 1e-4, "{p:?}");
        }
    }
}

#[test]
fn pocket_corners_mix_senses_and_ease_between_radii() {
    // The corner arrangement of OCCT blend/complex/D2: every edge of an open pocket.
    let (x, y, z) = ([6., 20.], [6., 14.], [4., 10.]);
    let mut points = Vec::new();
    for h in [0., 10.] {
        points.extend([[0., 0., h], [20., 0., h], [20., 20., h], [0., 20., h]]);
    }
    for h in z {
        points.extend([
            [x[0], y[0], h],
            [x[1], y[0], h],
            [x[1], y[1], h],
            [x[0], y[1], h],
        ]);
    }
    let solid = polyhedron(
        &points,
        &[
            vec![3, 2, 1, 0],
            vec![0, 1, 5, 4],
            vec![2, 3, 7, 6],
            vec![3, 0, 4, 7],
            vec![4, 5, 13, 12, 15, 14, 6, 7],
            vec![1, 2, 6, 14, 10, 9, 13, 5],
            vec![8, 9, 10, 11],
            vec![8, 12, 13, 9],
            vec![11, 10, 14, 15],
            vec![8, 11, 15, 12],
        ],
    );
    let (large, small) = (1., 0.5);
    let mut wanted: Selection = Vec::new();
    for h in z {
        for w in y {
            wanted.push(([x[0], w, h], [x[1], w, h], large));
        }
        wanted.push(([x[0], y[0], h], [x[0], y[1], h], small));
    }
    for w in y {
        wanted.push(([x[0], w, z[0]], [x[0], w, z[1]], small));
    }
    let result = fillet(
        &solid,
        &select(&solid, &wanted, Matrix4::identity(), 1.),
        12,
    );
    let (l, s) = (AREA * large * large, AREA * small * small);
    let floor = 2. * l * 14.
        + s * (8. - 2. * large)
        + 2. * s * (6. - large)
        + 2. * rolling_corner(large, [small, small], -1.);
    let rim = 2. * l * (14. - small)
        + s * (8. - 2. * small)
        + 2. * rolling_corner(small, [large, small], 1.);
    let volume = 4000. - 14. * 8. * 6. + floor - rim;
    common::assert_solid(&result.solid, volume, &[0], TOL);
    common::blend::assert_step(&result.solid, volume, TOL);
    let joins = joins(&result);
    assert_eq!(joins.len(), 12);
    assert!(joins.iter().all(|&angle| angle < 1e-3), "{joins:?}");
}

#[test]
fn two_edge_crease_ignores_the_angle_of_the_third_wall() {
    // The corner of OCCT feat/featlf/E2: the unselected top edge follows a slanted wall.
    let (large, small) = (0.3, 0.1);
    let solid = prism(&[[0., 0.], [1., 0.], [1.35, 4.], [0., 4.]], 0., 1.);
    let selection = select(
        &solid,
        &vec![
            ([1.35, 4., 0.], [1.35, 4., 1.], large),
            ([0., 4., 1.], [1.35, 4., 1.], small),
        ],
        Matrix4::identity(),
        1.,
    );
    let result = fillet(&solid, &selection, 2);
    let half = Vector2::new(4., -0.35).angle(Vector2::new(0., 1.)).0.abs() / 2.;
    let contact = 1.35 - large * half.tan();
    // Slices at depth s behind the shared wall: the small round's gap times the slice length.
    let strip = integrate(
        |t| {
            let s = small * t * t;
            let gap = small - (2. * small * s - s * s).sqrt();
            gap * (contact + (2. * large * s - s * s).sqrt()) * 2. * small * t
        },
        0.,
        1.,
    );
    let volume = 4. * (1. + 1.35) / 2. - large * large * (half.tan() - half) - strip;
    common::assert_solid(&result.solid, volume, &[0], TOL / 4.);
    common::blend::assert_step(&result.solid, volume, TOL);
    let mut radii = cylinder_radii(&result);
    radii.iter_mut().for_each(|r| *r = (*r * 1e6).round() / 1e6);
    assert_eq!(radii, [small, large]);

    let seam: Vec<_> = result.generated_faces[0]
        .edge_iter()
        .filter(|e| {
            result.generated_faces[1]
                .edge_iter()
                .any(|f| f.id() == e.id())
        })
        .collect();
    let [seam] = seam.as_slice() else {
        panic!("one crease expected")
    };
    let curve = seam.curve();
    let (a, b) = curve.range_tuple();
    for i in 0..=256 {
        let p = curve.subs(a + (b - a) * i as f64 / 256.);
        assert!(((p.x - contact).hypot(p.y - 3.7) - large).abs() < 1e-7);
        assert!(((p.y - 3.9).hypot(p.z - 0.9) - small).abs() < 1e-7);
    }
}

/// Volume of the mesh below `y = height`, from the flux of `(0, y - height, 0)`.
fn volume_below(solid: &Solid, height: f64) -> f64 {
    let mesh = solid.triangulation(TOL).to_polygon();
    let mut volume = 0.;
    for triangle in mesh.faces().triangle_iter() {
        let corners = triangle.map(|v| mesh.positions()[v.pos]);
        let mut kept = Vec::new();
        for i in 0..3 {
            let (p, q) = (corners[i], corners[(i + 1) % 3]);
            if p.y <= height {
                kept.push(p);
            }
            if (p.y - height) * (q.y - height) < 0. {
                kept.push(p + (q - p) * ((height - p.y) / (q.y - p.y)));
            }
        }
        for i in 2..kept.len() {
            let (p, q, r) = (kept[0], kept[i - 1], kept[i]);
            let mean = (p.y + q.y + r.y) / 3. - height;
            volume += mean * (q - p).cross(r - p).y / 2.;
        }
    }
    volume
}

const APEX: [f64; 3] = [25., 35., 25.];
const BASE: [[f64; 3]; 4] = [[0., 0., 0.], [50., 0., 0.], [50., 0., 50.], [0., 0., 50.]];

/// OCCT blend/tolblend_simple/A2: a square pyramid with its apex at `y = 35`.
fn pyramid() -> Solid {
    let points = [BASE[0], BASE[1], BASE[2], BASE[3], APEX];
    let faces = (0..4)
        .map(|i| vec![(i + 1) % 4, i, 4])
        .chain([vec![0, 1, 2, 3]])
        .collect::<Vec<_>>();
    polyhedron(&points, &faces)
}

#[test]
fn four_ridges_of_different_radii_share_a_tangent_patch() {
    let solid = pyramid();
    let radii = [1.5, 2.5, 2., 1.];
    let wanted = (0..4).map(|i| (BASE[i], APEX, radii[i])).collect();
    let result = fillet(&solid, &select(&solid, &wanted, Matrix4::identity(), 1.), 5);
    common::assert_topology(&result.solid, &[0]);
    common::assert_mesh_closed(&result.solid, TOL);
    let joins = joins(&result);
    assert_eq!(joins.len(), 4);
    assert!(joins.iter().all(|&angle| angle < 1e-3), "{joins:?}");

    let apex = Point3::from(APEX);
    let ridges = BASE.map(|p| (Point3::from(p) - apex).normalize());
    let normals: Vec<_> = (0..4)
        .map(|i| ridges[(i + 1) % 4].cross(ridges[i]).normalize())
        .collect();
    let inside = |p: Point3| {
        normals
            .iter()
            .map(|n| {
                let outward = if n.y < 0. { -*n } else { *n };
                (p - apex).dot(outward)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    };
    // Below the patch each ridge loses a prism of constant section.
    let height = 30.;
    let half = (0..4).map(|i| normals[i].angle(normals[(i + 3) % 4]).0 / 2.);
    let ridge_loss: f64 = half
        .clone()
        .zip(radii)
        .zip(ridges)
        .map(|((half, r), ridge)| r * r * (half.tan() - half) * height / ridge.y.abs())
        .sum();
    let sharp = |y: f64| 2500. / 3. * 35. * (1. - (1. - y / 35.).powi(3));
    let below = volume_below(&result.solid, height);
    assert!(
        (below - (sharp(height) - ridge_loss)).abs() < TOL * 600.,
        "{below} {}",
        sharp(height) - ridge_loss
    );

    // Contacts: on face i, one vertex sits at the prescribed setback from both ridges.
    let patch = result.generated_faces.last().unwrap();
    assert!(patch.oriented_surface().elementary().is_none());
    let corners: Vec<_> = patch.vertex_iter().map(|v| v.point()).collect();
    assert_eq!(corners.len(), 4);
    let setbacks: Vec<_> = half.zip(radii).map(|(half, r)| r * half.tan()).collect();
    let distance = |p: Point3, i: usize| (p - apex).cross(ridges[i]).magnitude();
    for i in 0..4 {
        let j = (i + 1) % 4;
        assert!(corners.iter().any(|&p| {
            (p - apex).dot(normals[i]).abs() < 1e-6
                && (distance(p, i) - setbacks[i]).abs() < 1e-6
                && (distance(p, j) - setbacks[j]).abs() < 1e-6
        }));
    }

    // The patch removes material everywhere, no more than the largest round's own corner.
    let equal = |r: f64| {
        let edges: Vec<_> = select(
            &solid,
            &BASE.iter().map(|&p| (p, APEX, r)).collect(),
            Matrix4::identity(),
            1.,
        )
        .into_iter()
        .map(|(id, _)| id)
        .collect();
        let rounded = try_fillet_solid_edges(&solid, &edges, r, TOL).unwrap();
        rounded.solid.triangulation(TOL).to_polygon().volume()
            - volume_below(&rounded.solid, height)
    };
    let above = result.solid.triangulation(TOL).to_polygon().volume() - below;
    let (least, most) = (equal(2.5), equal(1.));
    assert!(least < above && above < most, "{least} {above} {most}");
    let surface = patch.oriented_surface();
    let ((u0, u1), (v0, v1)) = domain(&surface);
    let center = apex - Vector3::unit_y() * 10.;
    for i in 0..=24 {
        for j in 0..=24 {
            let (u, v) = (
                u0 + (u1 - u0) * i as f64 / 24.,
                v0 + (v1 - v0) * j as f64 / 24.,
            );
            let p = surface.subs(u, v);
            assert!(inside(p) < 1e-6, "outside the sharp solid: {p:?}");
            let normal = surface.normal(u, v);
            assert!(normal.dot(p - center) > 0., "folded patch at {p:?}");
        }
    }
}

#[test]
fn unsupported_and_oversized_junctions_leave_the_input_unchanged() {
    let cube = common::modeling::cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let plate = common::modeling::cuboid(Point3::origin(), Point3::new(10., 10., 4.));
    let axis = |k: usize, r: f64| {
        let mut end = [0.; 3];
        end[k] = 10.;
        ([0.; 3], end, r)
    };
    let step = prism(
        &[
            [0., 0.],
            [10., 0.],
            [10., 4.],
            [4., 4.],
            [4., 10.],
            [0., 10.],
        ],
        0.,
        10.,
    );
    let pentagon: Vec<_> = (0..5)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / 5.;
            [10. * angle.cos(), 10. * angle.sin(), 0.]
        })
        .chain([[0., 0., 12.]])
        .collect();
    let mut faces: Vec<_> = (0..5).map(|i| vec![i, (i + 1) % 5, 5]).collect();
    faces.push((0..5).rev().collect());
    let five = polyhedron(&pentagon, &faces);
    let cases: Vec<(&str, &Solid, Selection, Option<Code>)> = vec![
        (
            "largest leaves the box",
            &cube,
            vec![axis(0, 1.), axis(1, 2.), axis(2, 11.)],
            None,
        ),
        (
            "smaller round is higher than the plate",
            &plate,
            vec![axis(0, 5.), axis(1, 1.), ([0.; 3], [0., 0., 4.], 6.)],
            None,
        ),
        (
            "tied largest radii leave no edge to roll around",
            &cube,
            vec![axis(0, 3.), axis(1, 3.), axis(2, 1.)],
            Some(Code::UnsupportedTopology),
        ),
        (
            "a concave and a convex edge would need a round fading to zero",
            &step,
            vec![
                ([4., 4., 0.], [4., 4., 10.], 2.),
                ([4., 4., 10.], [4., 10., 10.], 1.),
            ],
            Some(Code::UnsupportedTopology),
        ),
        (
            "five ridges",
            &five,
            (0..5)
                .map(|i| (pentagon[i], pentagon[5], 0.2 + 0.1 * i as f64))
                .collect(),
            Some(Code::UnsupportedTopology),
        ),
    ];
    for (name, solid, wanted, code) in cases {
        let before = text(solid);
        let selection = select(solid, &wanted, Matrix4::identity(), 1.);
        for order in [
            selection.clone(),
            selection.iter().rev().copied().collect::<Vec<_>>(),
        ] {
            let error = try_fillet_solid_edges_with_radii(solid, &order, TOL)
                .err()
                .unwrap_or_else(|| panic!("{name} was accepted"));
            if let Some(code) = code {
                assert_eq!(error.code, code, "{name}");
            }
            assert_eq!(before, text(solid), "{name}");
        }
    }
    let mut seen = HashSet::new();
    let all: Vec<_> = cube
        .edge_iter()
        .filter(|e| seen.insert(e.id()))
        .map(|e| (e.id(), 1.))
        .collect();
    let mut invalid = all.clone();
    invalid[4].1 = f64::NAN;
    let error = try_fillet_solid_edges_with_radii(&cube, &invalid, TOL).unwrap_err();
    assert_eq!(error.code, Code::InvalidParameter);
    assert_eq!(error.context.selection_index, Some(4));
}
