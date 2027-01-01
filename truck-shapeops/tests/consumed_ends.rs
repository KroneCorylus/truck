//! Chamfers of open shells that start on the free boundary and end where a contact passes the edge
//! next to the wire, so that the bevel continues across the faces behind it.

use std::collections::HashMap;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_topology::shell::ShellCondition;

const TOL: f64 = 0.001;
const WIDTH: f64 = 4.;
const HEIGHT: f64 = 2.;
/// How far the bevel that is already there reaches from the corner.
const CUT: f64 = 0.5;

/// The top `z = 0`, the front `y = 0` and the side `x = bulge * z²` of a block, and the bevel
/// `x + y = CUT` between the last two. The other faces are missing.
#[derive(Clone, Copy, Debug)]
struct Corner {
    bulge: f64,
    /// The side ends at this `y`, and the top at `WIDTH`.
    depth: f64,
    /// Whether the top and the front are divided at `x = WIDTH / 2`.
    split: bool,
    /// Whether the curved edge between side and bevel has a first span of rounding size, as some
    /// STEP files do. Its second derivative there is noise.
    short_span: bool,
}

const FLAT: Corner = Corner {
    bulge: 0.,
    depth: WIDTH,
    split: false,
    short_span: false,
};

/// The edges between two vertices, straight unless another one is added first.
#[derive(Default)]
struct Edges(HashMap<[VertexID; 2], Edge>);

impl Edges {
    fn add(&mut self, edge: Edge) -> Edge {
        let [front, back] = [edge.front().id(), edge.back().id()];
        self.0.insert([back, front], edge.inverse());
        self.0.insert([front, back], edge.clone());
        edge
    }
    fn get(&mut self, a: &Vertex, b: &Vertex) -> Edge {
        let known = self.0.get(&[a.id(), b.id()]).cloned();
        known.unwrap_or_else(|| self.add(builder::line(a, b)))
    }
    fn around(&mut self, corners: &[&Vertex]) -> Wire {
        let next = corners.iter().cycle().skip(1);
        let pairs = corners.iter().zip(next);
        pairs.map(|(a, b)| self.get(a, b)).collect()
    }
    fn plane(&mut self, corners: &[&Vertex]) -> Face {
        builder::try_attach_plane(&[self.around(corners)]).unwrap()
    }
}

impl Corner {
    /// The curve `(bulge * z², y(x), z)` down from the top.
    fn profile(&self, y: impl Fn(f64) -> f64) -> BSplineCurve<Point3> {
        let bottom = self.bulge * HEIGHT * HEIGHT;
        let points = [(0., 0.), (0., -HEIGHT / 2.), (bottom, -HEIGHT)];
        let points = points.map(|(x, z)| Point3::new(x, y(x), z));
        BSplineCurve::new(KnotVec::bezier_knot(2), points.to_vec())
    }

    /// The edge curve between side and old bevel.
    fn rail(&self) -> BSplineCurve<Point3> {
        const SPAN: f64 = 2e-13;
        let mut curve = self.profile(|x| CUT - x);
        if self.short_span {
            (0..2).for_each(|_| {
                curve.add_knot(SPAN);
            });
            curve.control_point_mut(1).z += f64::EPSILON;
            assert!(curve.der2(0.).magnitude() > 1e9);
        }
        curve
    }

    /// The shell, with the top first and the front next, and the edge between these two from the
    /// bevel to the free boundary.
    fn build(&self) -> (Shell, Wire) {
        let v = |x: f64, y: f64, z: f64| builder::vertex(Point3::new(x, y, z));
        let x = self.bulge * HEIGHT * HEIGHT;
        let [start, low_start] = [0., -HEIGHT].map(|z| v(CUT, 0., z));
        let [left, low_left] = [v(0., CUT, 0.), v(x, CUT - x, -HEIGHT)];
        let [back, low_back] = [v(0., self.depth, 0.), v(x, self.depth, -HEIGHT)];
        let [end, low_end] = [0., -HEIGHT].map(|z| v(WIDTH, 0., z));
        let [middle, low_middle] = [0., -HEIGHT].map(|z| v(WIDTH / 2., 0., z));
        let [far_middle, far_end] = [WIDTH / 2., WIDTH].map(|x| v(x, WIDTH, 0.));

        let mut edges = Edges::default();
        if self.bulge != 0. {
            let mut rail = |a, b, curve| edges.add(Edge::new(a, b, Curve::BSplineCurve(curve)));
            rail(&left, &low_left, self.rail());
            rail(&back, &low_back, self.profile(|_| self.depth));
        }
        let mut top = vec![&back, &left, &start];
        let far = v(0., WIDTH, 0.);
        if self.depth < WIDTH {
            top.insert(0, &far);
        }
        let side = BSplineSurface::homotopy(self.profile(|_| WIDTH), self.profile(|_| 0.));
        let side = Face::new(
            vec![edges.around(&[&low_back, &low_left, &left, &back])],
            Surface::BSplineSurface(side),
        );
        let bevel = edges.plane(&[&low_left, &low_start, &start, &left]);
        let (shell, wire) = if self.split {
            top.extend([&middle, &far_middle]);
            let faces = [
                edges.plane(&top),
                edges.plane(&[&low_start, &low_middle, &middle, &start]),
                edges.plane(&[&middle, &end, &far_end, &far_middle]),
                edges.plane(&[&low_middle, &low_end, &end, &middle]),
            ];
            let wire = vec![edges.get(&start, &middle), edges.get(&middle, &end)];
            (Shell::from(faces.to_vec()), wire)
        } else {
            top.extend([&end, &far_end]);
            let faces = [
                edges.plane(&top),
                edges.plane(&[&low_start, &low_end, &end, &start]),
            ];
            (faces.to_vec().into(), vec![edges.get(&start, &end)])
        };
        let shell: Shell = shell.into_iter().chain([side, bevel]).collect();
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        (shell, wire.into())
    }

    /// Where the chamfer with these setbacks on top and front cuts the edge between side and bevel,
    /// if it gets there.
    fn exit(&self, [d0, d1]: [f64; 2]) -> Option<Point3> {
        // (CUT - bulge * z²) / d0 - z / d1 = 1
        let (a, b, c) = (self.bulge * d1, d0, d1 * (d0 - CUT));
        let z = -2. * c / (b + (b * b - 4. * a * c).sqrt());
        let x = self.bulge * z * z;
        (d0 >= CUT).then(|| Point3::new(x, CUT - x, z))
    }

    /// The areas of top, front, side, old bevel and chamfer, integrated from the equations.
    fn areas(&self, [d0, d1]: [f64; 2]) -> [f64; 5] {
        let x = |z: f64| self.bulge * z * z;
        let side = |z: f64| {
            let stretch = (1. + (2. * self.bulge * z).powi(2)).sqrt();
            stretch * (self.depth - f64::max(CUT - x(z), d0 * (1. + z / d1)))
        };
        let bevel = |z: f64| f64::max(0., f64::min(CUT, CUT - d0 * (1. + z / d1)) - x(z));
        let chamfer = |y: f64| WIDTH - f64::max(x(d1 * (y / d0 - 1.)), CUT - y);
        [
            integrate(d0, WIDTH, |y| WIDTH - f64::max(0., CUT - y)),
            (WIDTH - CUT) * (HEIGHT - d1),
            integrate(-HEIGHT, 0., side),
            2_f64.sqrt() * integrate(-HEIGHT, 0., bevel),
            (1. + (d1 / d0).powi(2)).sqrt() * integrate(0., d0, chamfer),
        ]
    }
}

fn integrate(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 100_000;
    let step = (b - a) / N as f64;
    (0..N).map(|i| f(a + (i as f64 + 0.5) * step)).sum::<f64>() * step
}

fn area(faces: &[Face]) -> f64 {
    let mesh = Shell::from(faces.to_vec()).triangulation(1e-5).to_polygon();
    let triangles = mesh.faces().triangle_iter();
    let areas = triangles.map(|t| {
        let [a, b, c] = t.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    areas.sum()
}

fn samples(edge: &Edge) -> Vec<Point3> {
    let curve = edge.curve();
    let (a, b) = curve.range_tuple();
    let at = |i| curve.subs(a + (b - a) * i as f64 / 20.);
    (0..=20).map(at).collect()
}

fn assert_near(value: f64, expected: f64, tol: f64, context: &str) {
    let off = (value - expected).abs();
    assert!(off <= tol, "{context}: {value} is not {expected}");
}

fn snapshot(shell: &Shell) -> String { serde_json::to_string(&shell.compress()).unwrap() }

/// The corner as built, seen from the other side, and mirrored, each with both directions of the
/// wire and the distances in the order of its two sides.
fn variants(corner: &Corner, [d0, d1]: [f64; 2]) -> Vec<(Shell, Wire, Matrix4, ChamferSize)> {
    let (shell, wire) = corner.build();
    let flipped = Shell::from_iter(shell.iter().map(Face::inverse));
    let mirror = Matrix4::from_nonuniform_scale(-1., 1., 1.);
    let mirrored = builder::transformed(&shell, mirror);
    let selected = |edge: &Edge| {
        let ends = [edge.front(), edge.back()].map(|v| mirror.transform_point(v.point()));
        let found = |e: &Edge| [e.front().point(), e.back().point()] == ends;
        mirrored
            .edge_iter()
            .flat_map(|e| [e.inverse(), e])
            .find(found)
    };
    let image: Wire = wire.iter().map(|e| selected(e).unwrap()).collect();
    let same = Matrix4::identity();
    let [along, against] = [ChamferSize::Chords(d0, d1), ChamferSize::Chords(d1, d0)];
    vec![
        (shell.clone(), wire.clone(), same, along),
        (shell, wire.inverse(), same, against),
        (flipped.clone(), wire.clone(), same, against),
        (flipped, wire.inverse(), same, along),
        (mirrored.clone(), image.clone(), mirror, along),
        (mirrored, image.inverse(), mirror, against),
    ]
}

/// Asserts that `result` is the corner cut by the plane `y / d0 - z / d1 = 1`.
fn check(corner: &Corner, shell: &Shell, result: &Shell, place: Matrix4, setbacks: [f64; 2]) {
    let context = format!("{corner:?} {setbacks:?}");
    let [d0, d1] = setbacks;
    assert_eq!(result.shell_condition(), ShellCondition::Oriented);
    assert!(result.is_geometric_consistent());
    assert!(result.singular_vertices().is_empty());
    let boundary = result.extract_boundaries();
    assert_eq!(boundary.len(), 1);
    assert!(boundary[0].is_closed() && boundary[0].is_simple());

    let pieces = if corner.split { 2 } else { 1 };
    assert_eq!(result.len(), shell.len() + pieces);
    let chamfer = &result[shell.len()..];
    let old = |k: usize| result[2 * pieces + k].clone();
    let halves = |k: usize| (0..pieces).map(|i| result[2 * i + k].clone()).collect();
    let faces: [Vec<Face>; 5] = [
        halves(0),
        halves(1),
        vec![old(0)],
        vec![old(1)],
        chamfer.to_vec(),
    ];
    for (i, (faces, expected)) in faces.iter().zip(corner.areas(setbacks)).enumerate() {
        assert_near(area(faces), expected, 2e-4, &format!("{context}, face {i}"));
    }

    // The mirror is its own inverse.
    let home = |p: Point3| place.transform_point(p);
    let uses = |edge: &Edge| result.edge_iter().filter(|e| e.id() == edge.id()).count();
    let mut contacts = [0., 0.];
    for edge in chamfer.iter().flat_map(Face::edge_iter) {
        let points: Vec<_> = samples(&edge).into_iter().map(home).collect();
        for p in &points {
            assert_near(p.y / d0 - p.z / d1, 1., 1e-5, &context);
        }
        let chord = points[0].distance(points[20]);
        // A contact keeps its setback, so its other coordinate on the face is zero.
        if points.iter().all(|p| p.z.abs() < 1e-6) {
            contacts[0] += chord;
        } else if points.iter().all(|p| p.y.abs() < 1e-6) {
            contacts[1] += chord;
        } else if uses(&edge) == 1 {
            points
                .iter()
                .for_each(|p| assert_near(p.x, WIDTH, 1e-5, &context));
        }
    }
    assert_near(contacts[0], WIDTH - f64::max(0., CUT - d0), 1e-5, &context);
    assert_near(contacts[1], WIDTH - CUT, 1e-5, &context);

    // The bevel at the corner has one more edge if it also cuts the side.
    let exit = corner.exit(setbacks);
    let cuts_side = exit.is_some_and(|p| p.z < -TOLERANCE);
    let mut sides: Vec<_> = chamfer.iter().map(|f| f.edge_iter().count()).collect();
    sides.sort_unstable();
    assert_eq!(sides[pieces - 1], if cuts_side { 5 } else { 4 });
    assert!(sides[..pieces - 1].iter().all(|&n| n == 4));
    assert_eq!(old(0).id() != shell[2 * pieces].id(), cuts_side);
    if let Some(exit) = exit {
        let met = |v: Vertex| home(v.point()).distance(exit) < 1e-5;
        let holds_exit = |face: &Face| face.vertex_iter().any(met);
        assert!(holds_exit(&old(0)) && holds_exit(&old(1)), "{context}");
        assert!(chamfer.iter().any(holds_exit), "{context}");
    }
}

fn check_all(corner: Corner, setbacks: [f64; 2]) {
    for (shell, wire, place, size) in variants(&corner, setbacks) {
        let before = snapshot(&shell);
        let result = try_chamfer_shell_along_wire(&shell, &wire, size, TOL);
        let result = result.unwrap_or_else(|e| panic!("{corner:?} {setbacks:?}: {e}"));
        assert_eq!(before, snapshot(&shell));
        check(&corner, &shell, &result, place, setbacks);
    }
}

#[test]
fn a_bevel_continues_behind_a_consumed_edge() {
    for setbacks in [[0.8, 0.8], [0.9, 0.6], [0.7, 1.1]] {
        check_all(FLAT, setbacks);
    }
}

/// The edge between the side and the old bevel is a parabola here.
#[test]
fn a_bevel_leaves_across_a_curved_edge() {
    for bulge in [0.1, -0.1] {
        for setbacks in [[0.8, 0.8], [0.7, 1.1]] {
            check_all(Corner { bulge, ..FLAT }, setbacks);
        }
    }
}

#[test]
fn only_the_last_bevel_of_a_chain_continues() {
    for bulge in [0., 0.1] {
        let split = true;
        let corner = Corner {
            bulge,
            split,
            ..FLAT
        };
        check_all(corner, [0.8, 0.9]);
    }
}

/// The contact on the top runs through the vertex where side and old bevel meet it, or just past.
#[test]
fn a_contact_may_meet_the_far_corner() {
    for (bulge, short_span) in [(0., false), (0.1, false), (0.1, true)] {
        let corner = Corner {
            bulge,
            short_span,
            ..FLAT
        };
        check_all(corner, [CUT, 0.8]);
        check_all(corner, [CUT + 3e-5, 0.8]);
    }
}

#[test]
fn a_bevel_that_consumes_nothing_ends_in_one_face() {
    for bulge in [0., 0.1] {
        check_all(Corner { bulge, ..FLAT }, [0.3, 0.8]);
    }
}

#[test]
fn an_angle_reaches_behind_a_consumed_edge() {
    let corner = Corner { bulge: 0.1, ..FLAT };
    let (shell, wire) = corner.build();
    let (distance, angle) = (0.8, Rad(0.7));
    for (side, wire) in [(0, wire.clone()), (1, wire.clone()), (0, wire.inverse())] {
        let size = ChamferSize::Angle {
            reference: shell[side].id(),
            distance,
            angle,
        };
        let result = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
        let mut setbacks = [distance, distance * angle.0.tan()];
        setbacks.rotate_left(side);
        check(&corner, &shell, &result, Matrix4::identity(), setbacks);
    }
}

/// The bevel cuts the side along `y = 0.8 + z`.
#[test]
fn a_bevel_keeps_clear_of_holes_behind_a_consumed_edge() {
    const HALF: f64 = 0.04;
    let across = (Code::BlendConstructionFailed, "trim_end_faces");
    let buried = (Code::OutsideNeighbour, "validate_trims");
    for (y, z, refusal) in [
        (0.7, -0.1, Some(across)),
        (0.58, -0.06, Some(buried)),
        (1.5, -0.5, None),
    ] {
        let (mut shell, wire) = FLAT.build();
        let corners = [(-HALF, -HALF), (-HALF, HALF), (HALF, HALF), (HALF, -HALF)];
        let corners = corners.map(|(a, b)| builder::vertex(Point3::new(0., y + a, z + b)));
        let hole = Edges::default().around(&corners.each_ref());
        // The direction that leaves the hole open.
        let drilled = area(&[shell[2].clone()]) - 4. * HALF * HALF;
        let side = [hole.clone(), hole.inverse()].into_iter().find_map(|hole| {
            let mut side = shell[2].clone();
            side.try_add_boundary(hole).ok()?;
            ((area(&[side.clone()]) - drilled).abs() < 2e-4).then_some(side)
        });
        shell[2] = side.unwrap();
        let before = snapshot(&shell);
        for wire in [wire.clone(), wire.inverse()] {
            let size = ChamferSize::Chords(0.8, 0.8);
            let result = try_chamfer_shell_along_wire(&shell, &wire, size, TOL);
            assert_eq!(before, snapshot(&shell));
            if let Some(refusal) = refusal {
                let error = result.unwrap_err();
                assert_eq!((error.code, error.stage), refusal);
                continue;
            }
            let result = result.unwrap();
            assert!(result.is_geometric_consistent());
            assert_eq!(result.extract_boundaries().len(), 2);
            let kept = FLAT.areas([0.8, 0.8])[2] - 4. * HALF * HALF;
            assert_near(area(&[result[2].clone()]), kept, 2e-4, "side");
        }
    }
}

/// The bevel would have to leave the shell across the free boundary of the side.
#[test]
fn a_bevel_past_a_second_boundary_is_refused() {
    let corner = Corner { depth: 0.7, ..FLAT };
    check_all(corner, [0.6, 0.8]);
    for (shell, wire, _, size) in variants(&corner, [0.8, 0.8]) {
        let before = snapshot(&shell);
        let error = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap_err();
        assert_eq!(error.code, Code::BlendConstructionFailed);
        assert_eq!(error.stage, "trim_end_faces");
        assert_eq!(before, snapshot(&shell));
    }
}
