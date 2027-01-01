//! Chamfers along the foot of a wall that end at the corner of a block. The floor surrounds the
//! corner, so the bevel ends on the continuation of the other wall.

use std::f64::consts::PI;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_topology::shell::ShellCondition;

const TOL: f64 = 1e-3;
const LENGTH: f64 = 2.;
const HEIGHT: f64 = 1.5;

/// The floor `z = 0` around a block with the walls `x = 0` and `y = slope * x + bend * x²`, which
/// meet at the origin.
#[derive(Clone, Copy, Debug)]
struct Corner {
    slope: f64,
    bend: f64,
}

const CORNERS: [Corner; 5] = [
    Corner {
        slope: 0.,
        bend: 0.,
    },
    Corner {
        slope: 0.5,
        bend: 0.,
    },
    Corner {
        slope: -0.5,
        bend: 0.,
    },
    Corner {
        slope: 0.2,
        bend: 0.3,
    },
    Corner {
        slope: -0.1,
        bend: -0.4,
    },
];

fn integrate(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 10_000;
    let step = (b - a) / N as f64;
    (0..N).map(|i| f(a + (i as f64 + 0.5) * step)).sum::<f64>() * step
}

impl Corner {
    fn wall(&self, x: f64) -> f64 { self.slope * x + self.bend * x * x }

    /// The floor, the straight wall and the other one, and the foot of the straight wall towards
    /// the corner.
    fn build(&self) -> (Shell, Wire) {
        let v = |x: f64, y: f64, z: f64| builder::vertex(Point3::new(x, y, z));
        let far = self.wall(-LENGTH);
        let feet = [v(0., -LENGTH, 0.), v(0., 0., 0.), v(-LENGTH, far, 0.)];
        let tops = [
            v(0., -LENGTH, HEIGHT),
            v(0., 0., HEIGHT),
            v(-LENGTH, far, HEIGHT),
        ];
        let outside = [
            v(-LENGTH, LENGTH, 0.),
            v(LENGTH, LENGTH, 0.),
            v(LENGTH, -LENGTH, 0.),
        ];
        // The middle pole lies where the tangents at both ends cross.
        let curve = |z: f64| {
            let middle = -self.slope * LENGTH / 2.;
            let points = [(0., 0.), (-LENGTH / 2., middle), (-LENGTH, far)];
            let points = points.map(|(x, y)| Point3::new(x, y, z));
            BSplineCurve::new(KnotVec::bezier_knot(2), points.to_vec())
        };
        let foot = builder::line(&feet[0], &feet[1]);
        let bent = Edge::new(&feet[1], &feet[2], Curve::BSplineCurve(curve(0.)));
        let bent_top = Edge::new(&tops[1], &tops[2], Curve::BSplineCurve(curve(HEIGHT)));
        let edge = builder::line(&feet[1], &tops[1]);
        let floor = wire![
            bent.inverse(),
            foot.inverse(),
            builder::line(&feet[0], &outside[2]),
            builder::line(&outside[2], &outside[1]),
            builder::line(&outside[1], &outside[0]),
            builder::line(&outside[0], &feet[2]),
        ];
        let straight = wire![
            foot.clone(),
            edge.clone(),
            builder::line(&tops[1], &tops[0]),
            builder::line(&tops[0], &feet[0]),
        ];
        let other = wire![
            bent,
            builder::line(&feet[2], &tops[2]),
            bent_top.inverse(),
            edge.inverse(),
        ];
        let surface = BSplineSurface::homotopy(curve(0.), curve(HEIGHT));
        let shell: Shell = vec![
            builder::try_attach_plane(&[floor]).unwrap(),
            builder::try_attach_plane(&[straight]).unwrap(),
            Face::new(vec![other], Surface::BSplineSurface(surface)),
        ]
        .into();
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        (shell, wire![foot])
    }

    /// The areas of the faces and of the bevel with these lengths on the floor and the wall.
    fn areas(&self, [on_floor, on_wall]: [f64; 2]) -> [f64; 4] {
        let strip = |x: f64| LENGTH + self.wall(x);
        let slope = |x: f64| (1. + (self.slope + 2. * self.bend * x).powi(2)).sqrt();
        let block = -integrate(-LENGTH, 0., |x| LENGTH + self.wall(x));
        let covered = integrate(0., on_floor, strip);
        [
            4. * LENGTH * LENGTH + block - covered,
            LENGTH * (HEIGHT - on_wall),
            HEIGHT * integrate(-LENGTH, 0., slope)
                + integrate(0., on_floor, |x| slope(x) * on_wall * (1. - x / on_floor)),
            on_floor.hypot(on_wall) / on_floor * covered,
        ]
    }
}

fn face_areas(shell: &Shell) -> Vec<f64> {
    let meshes = shell.triangulation(1e-4);
    let area = |face: &truck_topology::Face<_, _, Option<PolygonMesh>>| {
        let mesh = face.surface().expect("a mesh of every face");
        let areas = mesh.faces().triangle_iter().map(|triangle| {
            let [a, b, c] = triangle.map(|v| mesh.positions()[v.pos]);
            (b - a).cross(c - a).magnitude() / 2.
        });
        areas.sum()
    };
    meshes.iter().map(area).collect()
}

fn variants(shell: &Shell, wire: &Wire) -> Vec<(Shell, Wire)> {
    let inverse: Shell = shell.face_iter().map(Face::inverse).collect();
    let shells = [shell.clone(), inverse];
    let wires = [wire.clone(), wire.inverse()];
    let pairs = shells
        .iter()
        .flat_map(|s| wires.iter().map(move |w| (s.clone(), w.clone())));
    pairs.collect()
}

#[test]
fn bevels_end_on_the_continued_wall() {
    for corner in CORNERS {
        let (shell, wire) = corner.build();
        for (i, (shell, wire)) in variants(&shell, &wire).into_iter().enumerate() {
            for lengths in [[0.3, 0.3], [0.5, 0.2], [0.2, 0.6]] {
                let name = format!("{corner:?} {i} {lengths:?}");
                // The first length lies on the face that runs along the wire.
                let along = shell[0]
                    .edge_iter()
                    .any(|e| e.id() == wire[0].id() && e.front() == wire[0].front());
                let [a, b] = if along {
                    lengths
                } else {
                    [lengths[1], lengths[0]]
                };
                let size = ChamferSize::Chords(a, b);
                let blended = try_chamfer_shell_along_wire(&shell, &wire, size, TOL)
                    .unwrap_or_else(|e| panic!("{name}: {e}"));
                assert_eq!(blended.len(), 4, "{name}");
                assert_eq!(blended.shell_condition(), ShellCondition::Oriented);
                assert!(blended.is_geometric_consistent(), "{name}");
                assert_eq!(blended.extract_boundaries().len(), 1, "{name}");
                let areas = face_areas(&blended);
                for (area, expected) in areas.iter().zip(corner.areas(lengths)) {
                    assert!(
                        (area - expected).abs() < 1e-3,
                        "{name}: {area}, not {expected}"
                    );
                }
                // The corner stays, and the bevel reaches the floor on the continued wall.
                let end = Point3::new(lengths[0], corner.wall(lengths[0]), 0.);
                for point in [Point3::origin(), end] {
                    let mut vertices = blended.vertex_iter();
                    assert!(vertices.any(|v| v.point().distance(point) < 1e-5), "{name}");
                }
            }
        }
    }
}

#[test]
fn bevels_wider_than_the_floor_are_refused() {
    let (shell, wire) = CORNERS[3].build();
    for (shell, wire) in variants(&shell, &wire) {
        let size = ChamferSize::Chords(LENGTH + 0.5, LENGTH + 0.5);
        let error = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap_err();
        assert_eq!(error.code, Code::BlendConstructionFailed);
    }
}

/// An angle on either side gives the same bevel as the lengths that belong to it.
#[test]
fn angles_reach_the_continued_wall() {
    let corner = CORNERS[3];
    let (shell, wire) = corner.build();
    for (reference, angle) in [(0, PI / 6.), (1, PI / 3.)] {
        let size = ChamferSize::Angle {
            reference: shell[reference].id(),
            distance: 0.3,
            angle: Rad(angle),
        };
        let blended = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
        let other = 0.3 * angle.tan();
        let lengths = if reference == 0 {
            [0.3, other]
        } else {
            [other, 0.3]
        };
        for (area, expected) in face_areas(&blended).iter().zip(corner.areas(lengths)) {
            assert!((area - expected).abs() < 1e-3, "{area}, not {expected}");
        }
    }
}
