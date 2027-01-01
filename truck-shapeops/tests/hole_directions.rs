//! Blends of plates with holes that run the right or the wrong way round. A plate whose hole runs
//! the same way round as its outer loop has inverted hole walls, so its topology is valid.

use std::f64::consts::{PI, TAU};
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

const TOL: f64 = 1e-3;
const SIZE: f64 = 0.4;
const RADIUS: f64 = 2.;

type Rectangle = [(f64, f64); 2];

/// A flat or cylindrical face swept by one along x. Both ends have the holes.
struct Plate {
    /// The angle of the seam of the cylinder, or `None` for a flat plate.
    seam: Option<f64>,
    outer: Rectangle,
    holes: Vec<Rectangle>,
}

fn flat(holes: &[Rectangle]) -> Plate {
    Plate {
        seam: None,
        outer: [(0., 0.), (4., 3.)],
        holes: holes.to_vec(),
    }
}

/// The holes lie at both sides of the angle 0.
fn curved(seam: f64) -> Plate {
    Plate {
        seam: Some(seam),
        outer: [(-0.7, 0.), (0.7, 3.)],
        holes: vec![
            [(-0.2, 1.), (0.1, 2.)],
            [(0.2, 1.), (0.4, 2.)],
            [(-0.5, 1.5), (-0.3, 2.)],
        ],
    }
}

impl Plate {
    fn point(&self, u: f64, v: f64) -> Point3 {
        match self.seam {
            Some(_) => Point3::new(RADIUS * u.cos(), RADIUS * u.sin(), v),
            None => Point3::new(0., u, v),
        }
    }

    fn surface(&self) -> Surface {
        let Some(seam) = self.seam else {
            let [origin, u, v] = [(0., 0.), (1., 0.), (0., 1.)].map(|(u, v)| self.point(u, v));
            return Plane::new(origin, u, v).into();
        };
        let circle = Processor::new(TrimmedCurve::new(UnitCircle::new(), (0., TAU)));
        let turned = Matrix4::from_scale(RADIUS) * Matrix4::from_angle_z(Rad(seam));
        let circle = Curve::Conic(circle.transformed(turned));
        ExtrudedCurve::by_extrusion(circle, 3. * Vector3::unit_z()).into()
    }

    /// The loop around a rectangle, counterclockwise seen from the end of the sweep.
    fn around(&self, [(u0, v0), (u1, v1)]: Rectangle) -> Wire {
        let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
        let vertices = corners.map(|(u, v)| builder::vertex(self.point(u, v)));
        let edge = |i: usize| {
            let (a, b) = (&vertices[i], &vertices[(i + 1) % 4]);
            match self.seam {
                Some(_) if i.is_multiple_of(2) => {
                    builder::circle_arc(a, b, self.point((u0 + u1) / 2., corners[i].1))
                }
                _ => builder::line(a, b),
            }
        };
        (0..4).map(edge).collect()
    }

    /// The plate, with the loops around the holes in `wrong` turned, and its edge along the sweep
    /// at the first corner.
    fn build(&self, wrong: &[usize]) -> (Solid, Edge) {
        let holes = self.holes.iter().enumerate().map(|(i, &hole)| {
            let hole = self.around(hole);
            match wrong.contains(&i) {
                true => hole,
                false => hole.inverse(),
            }
        });
        let outer = self.around(self.outer);
        let corner = outer.front_vertex().unwrap().point();
        let wires = std::iter::once(outer).chain(holes).collect();
        let solid: Solid = builder::tsweep(&Face::new(wires, self.surface()), Vector3::unit_x());
        let ends = [corner, corner + Vector3::unit_x()];
        let is_selected = |edge: &Edge| {
            let [front, back] = [edge.front(), edge.back()].map(|v| v.point());
            front.near(&ends[0]) && back.near(&ends[1])
        };
        let edge = solid.edge_iter().find(is_selected).unwrap();
        (solid, edge)
    }

    /// The area of a rectangle seen along the sweep, which is also the volume behind it.
    fn volume(&self, [(u0, v0), (u1, v1)]: Rectangle) -> f64 {
        let width = match self.seam {
            Some(_) => RADIUS * (u1.sin() - u0.sin()),
            None => u1 - u0,
        };
        width * (v1 - v0)
    }

    /// The sides of the plate and the end of the sweep, without the walls of the holes.
    fn open(&self, solid: &Solid, edge: &Edge) -> Shell {
        let boundary = &solid.boundaries()[0];
        let end = boundary.iter().find(|face| {
            face.vertex_iter().any(|v| &v == edge.back())
                && face.edge_iter().all(|e| e.id() != edge.id())
        });
        let outer = end.unwrap().boundaries()[0].clone();
        let is_side = |face: &&Face| {
            face.boundaries().len() == 1
                && face
                    .vertex_iter()
                    .any(|v| outer.vertex_iter().any(|w| v == w))
        };
        boundary
            .iter()
            .filter(is_side)
            .chain(end)
            .cloned()
            .collect()
    }
}

type Blended<T> = std::result::Result<T, Diagnostic>;

/// Every blend of `edge`, with the cross section it removes from a square corner.
fn solid_blends(
    solid: &Solid,
    edge: &Edge,
    size: f64,
    tol: f64,
) -> Vec<(&'static str, f64, Blended<BlendResult>)> {
    let (id, wire) = (edge.id(), wire![edge.clone()]);
    let [round, bevel] = [1. - PI / 4., 0.5].map(|part| part * size * size);
    let uneven = [size, size / 2.];
    let mut faces = solid.boundaries()[0].iter();
    let side = faces.find(|face| face.edge_iter().any(|e| e.id() == id));
    let (side, angle) = (side.unwrap().id(), Rad(PI / 4.));
    let miter = try_chamfer_solid_edges_with_distances(solid, &[(id, uneven)], &[], tol);
    vec![
        (
            "fillet",
            round,
            try_fillet_solid_edges(solid, &[id], size, tol),
        ),
        (
            "radii",
            round,
            try_fillet_solid_edges_with_radii(solid, &[(id, size)], tol),
        ),
        (
            "fillet wire",
            round,
            try_fillet_solid_along_wire(solid, &wire, size, tol),
        ),
        (
            "chamfer",
            bevel,
            try_chamfer_solid_edges(solid, &[id], size, tol),
        ),
        ("distances", bevel / 2., miter),
        (
            "single",
            bevel / 2.,
            try_chamfer_solid_edge(solid, id, uneven[0], uneven[1], tol),
        ),
        (
            "chamfer wire",
            bevel,
            try_chamfer_solid_along_wire(solid, &wire, size, size, tol),
        ),
        (
            "chord",
            bevel,
            try_chamfer_solid_along_wire_chord(solid, &wire, size, size, tol),
        ),
        (
            "angle",
            bevel,
            try_chamfer_solid_along_wire_angle(solid, &wire, side, size, angle, tol),
        ),
    ]
}

fn shell_blends(
    shell: &Shell,
    edge: &Edge,
    size: f64,
    tol: f64,
) -> [(&'static str, Blended<Shell>); 2] {
    let wire = wire![edge.clone()];
    let chords = ChamferSize::Chords(size, size);
    [
        (
            "fillet",
            try_fillet_shell_along_wire(shell, &wire, size, tol),
        ),
        (
            "chamfer",
            try_chamfer_shell_along_wire(shell, &wire, chords, tol),
        ),
    ]
}

fn volume(solid: &Solid) -> f64 {
    let mut mesh = solid.triangulation(TOL).to_polygon();
    mesh.put_together_same_attrs(TOLERANCE);
    mesh.volume()
}

fn plates() -> Vec<Plate> {
    let [first, second] = [[(1., 1.), (2., 2.)], [(2.5, 1.), (3., 2.5)]];
    let mut plates = vec![flat(&[first]), flat(&[first, second])];
    // The seam lies away from the face, in it, on a hole and through a hole.
    plates.extend([PI, 0.15, 0.1, 0.].map(curved));
    plates
}

#[test]
fn healthy_holes_survive_every_blend() {
    for (i, plate) in plates().iter().enumerate() {
        let (solid, edge) = plate.build(&[]);
        let holes: f64 = plate.holes.iter().map(|&hole| plate.volume(hole)).sum();
        let expected = plate.volume(plate.outer) - holes;
        let original = volume(&solid);
        assert!((original - expected).abs() < 2e-3, "{i}: {original}");
        for (name, removed, result) in solid_blends(&solid, &edge, SIZE, TOL) {
            // The others do not blend this edge with curved ends, with or without holes.
            let supported = ["fillet wire", "chamfer", "distances"];
            if plate.seam.is_some() && !supported.contains(&name) {
                continue;
            }
            let blended = result.unwrap_or_else(|e| panic!("{i} {name}: {e}"));
            let volume = volume(&blended.solid);
            let error = volume - (expected - removed);
            assert!(error.abs() < 2e-3, "{i} {name}: {volume} off by {error}");
        }
        let shell = plate.open(&solid, &edge);
        let inverse: Shell = shell.face_iter().map(Face::inverse).collect();
        for shell in [shell, inverse] {
            for (name, result) in shell_blends(&shell, &edge, SIZE, TOL) {
                let blended = result.unwrap_or_else(|e| panic!("{i} {name}: {e}"));
                let holed = |shell: &Shell| shell.iter().map(|f| f.boundaries().len()).max();
                assert_eq!(holed(&blended), holed(&shell), "{i} {name}");
            }
        }
    }
}

#[test]
fn holes_along_the_outer_loop_are_refused() {
    for (i, plate) in plates().iter().enumerate() {
        for wrong in 0..plate.holes.len() {
            let (solid, edge) = plate.build(&[wrong]);
            assert!(Solid::try_new(solid.boundaries().clone()).is_ok());
            for (name, _, result) in solid_blends(&solid, &edge, SIZE, TOL) {
                let error = result.err().unwrap_or_else(|| panic!("{i} {name} passed"));
                assert_refused(&error, &solid.boundaries()[0]);
                assert_eq!(error.context.shell_index, Some(0), "{i} {name}");
            }
            let shell = plate.open(&solid, &edge);
            let inverse: Shell = shell.face_iter().map(Face::inverse).collect();
            for shell in [shell, inverse] {
                for (name, result) in shell_blends(&shell, &edge, SIZE, TOL) {
                    let error = result.err().unwrap_or_else(|| panic!("{i} {name} passed"));
                    assert_refused(&error, &shell);
                }
            }
        }
    }
}

#[track_caller]
fn assert_refused(error: &Diagnostic, shell: &Shell) {
    assert_eq!(error.code, Code::InvalidInputTopology, "{error}");
    assert_eq!(error.stage, "validate_trims", "{error}");
    let face = &shell[error.context.face_index.expect("the index of the face")];
    assert!(face.boundaries().len() > 1);
}

/// A blend keeps the shells it does not touch, so their holes have to be right too.
#[test]
fn holes_of_other_shells_are_checked() {
    let block = Plate {
        seam: None,
        outer: [(-5., -5.), (9., 8.)],
        holes: Vec::new(),
    };
    let thick = |plate: &Plate, wrong: &[usize], scale: f64| {
        let (solid, _) = plate.build(wrong);
        let center = Point3::new(0.5, 0., 0.);
        builder::scaled(&solid, center, Vector3::new(scale, 1., 1.))
    };
    let hole = [(1., 1.), (2., 2.)];
    let solid = |wrong: &[usize]| {
        let mut void = thick(&flat(&[hole]), wrong, 1.);
        void.not();
        let outer = thick(&block, &[], 9.).into_boundaries();
        Solid::new(outer.into_iter().chain(void.into_boundaries()).collect())
    };
    let corner = |solid: &Solid| {
        let middle = Point3::new(0.5, -5., -5.);
        let mut edges = solid.edge_iter();
        let edge = edges.find(|e| e.front().point().midpoint(e.back().point()).near(&middle));
        edge.unwrap()
    };
    let healthy = solid(&[]);
    for (name, removed, result) in solid_blends(&healthy, &corner(&healthy), SIZE, TOL) {
        let blended = result.unwrap_or_else(|e| panic!("{name}: {e}"));
        let error = volume(&healthy) - volume(&blended.solid) - 9. * removed;
        assert!(error.abs() < 2e-2, "{name} off by {error}");
    }
    let wrong = solid(&[0]);
    for (name, _, result) in solid_blends(&wrong, &corner(&wrong), SIZE, TOL) {
        let error = result.err().unwrap_or_else(|| panic!("{name} passed"));
        assert_refused(&error, &wrong.boundaries()[1]);
        assert_eq!(error.context.shell_index, Some(1), "{name}");
    }
}

/// The smallest tolerance of a mesh is 1e-6, but blends accept every positive one.
#[test]
fn tolerances_below_those_of_a_mesh() {
    let holes = [[(1., 1.), (2., 2.)], [(2.5, 1.), (3., 2.5)]];
    for tol in [1e-7, 1e-9] {
        let (solid, edge) = flat(&holes).build(&[]);
        for (name, _, result) in solid_blends(&solid, &edge, SIZE, tol) {
            assert!(result.is_ok(), "{name}: {:?}", result.err());
        }
        let (solid, edge) = flat(&holes).build(&[1]);
        for (_, _, result) in solid_blends(&solid, &edge, SIZE, tol) {
            assert_refused(&result.err().unwrap(), &solid.boundaries()[0]);
        }
    }
}
