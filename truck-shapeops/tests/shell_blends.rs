//! Fillets and chamfers on shells with a free boundary.

use std::f64::consts::{FRAC_PI_2, PI, SQRT_2};
use truck_base::diagnostics::{Code, Diagnostic};
use truck_geotrait::algo;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_topology::shell::ShellCondition;

const TOL: f64 = 0.001;

fn polyline(points: &[Point3]) -> Wire {
    let vertices: Vec<_> = points.iter().map(|&p| builder::vertex(p)).collect();
    vertices
        .windows(2)
        .map(|v| builder::line(&v[0], &v[1]))
        .collect()
}

/// A sheet folded along a straight edge from the origin along `sweep`.
fn folded(legs: [Vector3; 2], sweep: Vector3) -> (Shell, Wire) {
    let o = Point3::origin();
    let profile = polyline(&[o + legs[0], o, o + legs[1]]);
    let shell = builder::tsweep(&profile, sweep);
    let fold = edge_between(&shell, o, o + sweep);
    (shell, vec![fold].into())
}

fn edge_between(shell: &Shell, a: Point3, b: Point3) -> Edge {
    let matches = |e: &Edge| e.front().point().near(&a) && e.back().point().near(&b);
    shell
        .edge_iter()
        .flat_map(|e| [e.inverse(), e])
        .find(matches)
        .unwrap()
}

fn length(edge: &Edge) -> f64 {
    let curve = edge.curve();
    algo::curve::try_parameter_division(&curve, curve.range_tuple(), 1e-8)
        .unwrap()
        .1
        .windows(2)
        .map(|p| p[0].distance(p[1]))
        .sum()
}

fn area(shell: &Shell, tol: f64) -> f64 {
    let mesh = shell.triangulation(tol).to_polygon();
    let triangles = mesh.faces().triangle_iter();
    let areas = triangles.map(|t| {
        let [a, b, c] = t.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    areas.sum()
}

fn boundary(shell: &Shell) -> Vec<Wire> { shell.extract_boundaries() }

/// Asserts what holds for every blend of a shell, and returns the new faces.
fn check(original: &Shell, blended: &Shell, wire: &Wire) -> Vec<Face> {
    assert_eq!(blended.shell_condition(), ShellCondition::Oriented);
    assert!(blended.is_geometric_consistent());
    assert!(blended.singular_vertices().is_empty());
    assert_eq!(boundary(blended).len(), boundary(original).len());
    assert!(boundary(blended)
        .iter()
        .all(|wire| wire.is_closed() && wire.is_simple()));
    assert!(blended
        .edge_iter()
        .all(|e| wire.iter().all(|w| w.id() != e.id())));
    let untouched = original.iter().filter(|face| {
        face.edge_iter()
            .all(|e| wire.iter().all(|w| w.id() != e.id()))
    });
    let kept = |face: &Face| blended.iter().any(|f| f.id() == face.id());
    assert!(untouched.into_iter().all(kept));
    blended.iter().skip(original.len()).cloned().collect()
}

/// The end edges of a blend on both sides of a fold, as they run on the free boundary.
fn free_ends(shell: &Shell, new: &Face) -> Vec<Edge> {
    let uses = |id| shell.edge_iter().filter(|e| e.id() == id).count();
    new.edge_iter().filter(|e| uses(e.id()) == 1).collect()
}

fn assert_near(value: f64, expected: f64, tol: f64) {
    assert!((value - expected).abs() <= tol, "{value} is not {expected}");
}

fn chords(d: f64) -> ChamferSize { ChamferSize::Chords(d, d) }

/// The directions in which `edge` and its neighbor on the boundary leave their common vertex.
fn tangents_at_ends(shell: &Shell, edge: &Edge) -> [[Vector3; 2]; 2] {
    let leaving = |edge: &Edge, vertex: &Vertex| {
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        match edge.front() == vertex {
            true => curve.der(a).normalize(),
            false => -curve.der(b).normalize(),
        }
    };
    [edge.front(), edge.back()].map(|vertex| {
        let neighbor = boundary(shell)
            .into_iter()
            .flatten()
            .find(|e| e.id() != edge.id() && (e.front() == vertex || e.back() == vertex))
            .unwrap();
        [leaving(edge, vertex), leaving(&neighbor, vertex)]
    })
}

#[test]
fn blends_end_on_the_boundary_of_a_fold() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let (shell, wire) = folded(legs, Vector3::new(0., 0., 5.));
    let before = serde_json::to_string(&shell.compress()).unwrap();
    for wire in [wire.clone(), wire.inverse()] {
        let chamfer = try_chamfer_shell_along_wire(&shell, &wire, chords(0.5), TOL).unwrap();
        let new = check(&shell, &chamfer, &wire);
        assert_eq!(new.len(), 1);
        assert_near(area(&chamfer, TOL), 35. - 5. + 2.5 * SQRT_2, 1e-6);
        let ends = free_ends(&chamfer, &new[0]);
        assert_eq!(ends.len(), 2);
        ends.iter()
            .for_each(|e| assert_near(length(e), 0.5 * SQRT_2, 1e-6));

        let round = try_fillet_shell_along_wire(&shell, &wire, 0.5, TOL).unwrap();
        let new = check(&shell, &round, &wire);
        assert_eq!(new.len(), 1);
        assert_near(area(&round, 1e-5), 35. - 5. + 2.5 * FRAC_PI_2, 1e-3);
        let ends = free_ends(&round, &new[0]);
        assert_eq!(ends.len(), 2);
        ends.iter()
            .for_each(|e| assert_near(length(e), 0.5 * FRAC_PI_2, 1e-5));
    }
    assert_eq!(before, serde_json::to_string(&shell.compress()).unwrap());
}

/// The boundary leaves the fold at a slant, so one contact passes the end of the edge.
#[test]
fn slanted_ends_stay_in_the_plane_of_the_boundary() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let sweep = Vector3::new(1.5, -1., 5.);
    let (shell, wire) = folded(legs, sweep);
    let along = sweep.normalize();
    let inward = legs.map(|leg| (leg - along * leg.dot(along)).normalize());
    let opening = inward[0].dot(inward[1]).acos();
    let full: f64 = legs.iter().map(|leg| leg.cross(sweep).magnitude()).sum();
    let (size, height) = (0.5, sweep.magnitude());
    let cases = [
        (
            try_chamfer_shell_along_wire(&shell, &wire, chords(size), TOL).unwrap(),
            full - 2. * size * height + 2. * size * (opening / 2.).sin() * height,
        ),
        (
            try_fillet_shell_along_wire(&shell, &wire, size, TOL).unwrap(),
            full - 2. * size / (opening / 2.).tan() * height + size * (PI - opening) * height,
        ),
    ];
    for (blended, expected) in cases {
        let new = check(&shell, &blended, &wire);
        assert_near(area(&blended, 1e-5), expected, 1e-3);
        let ends = free_ends(&blended, &new[0]);
        assert_eq!(ends.len(), 2);
        for end in &ends {
            let curve = end.curve();
            let (a, b) = curve.range_tuple();
            let heights = (0..=20).map(|i| curve.subs(a + (b - a) * i as f64 / 20.).z);
            let plane = if heights.clone().next().unwrap() < 1. {
                0.
            } else {
                sweep.z
            };
            heights.for_each(|z| assert_near(z, plane, 1e-5));
        }
    }
}

/// Two walls whose boundary at one end bends to opposite sides of the plane between them.
fn warped() -> (Shell, Wire) {
    let corners = [
        [
            Point3::new(0., 0., 0.),
            Point3::new(3., 0., 0.),
            Point3::new(0., 4., 0.),
        ],
        [
            Point3::new(0., 0., 5.),
            Point3::new(3., 0., 5.),
            Point3::new(0., 4., 5.),
        ],
    ]
    .map(|level| level.map(builder::vertex));
    let fold = builder::line(&corners[0][0], &corners[1][0]);
    let wall = |side: usize, middle: Point3| {
        let bottom = builder::bezier(&corners[0][0], &corners[0][side], vec![middle]);
        let right = builder::line(&corners[0][side], &corners[1][side]);
        let top = builder::line(&corners[1][side], &corners[1][0]);
        let boundary: Wire = vec![bottom, right, top, fold.inverse()].into();
        builder::try_attach_plane(&[boundary]).unwrap()
    };
    let walls = [
        wall(1, Point3::new(1., 0., 0.8)),
        wall(2, Point3::new(0., 1., -0.8)).inverse(),
    ];
    (walls.into_iter().collect(), vec![fold.clone()].into())
}

#[test]
fn an_end_out_of_plane_continues_the_boundary_smoothly() {
    let (shell, wire) = warped();
    for wire in [wire.clone(), wire.inverse()] {
        let round = try_fillet_shell_along_wire(&shell, &wire, 0.4, TOL).unwrap();
        let new = check(&shell, &round, &wire);
        let ends = free_ends(&round, &new[0]);
        let bent = ends.iter().find(|e| e.front().point().z < 1.).unwrap();
        for [end, neighbor] in tangents_at_ends(&round, bent) {
            assert!((end + neighbor).magnitude() < 1e-3, "{end:?} {neighbor:?}");
        }
        // The bevel is no tangent plane of the walls, so it only takes their directions in it.
        let chamfer = try_chamfer_shell_along_wire(&shell, &wire, chords(0.4), TOL).unwrap();
        let new = check(&shell, &chamfer, &wire);
        let ends = free_ends(&chamfer, &new[0]);
        let bent = ends.iter().find(|e| e.front().point().z < 1.).unwrap();
        let normal = Vector3::new(1., 1., 0.).normalize();
        for [end, neighbor] in tangents_at_ends(&chamfer, bent) {
            let neighbor = (neighbor - normal * neighbor.dot(normal)).normalize();
            assert!((end + neighbor).magnitude() < 1e-3, "{end:?} {neighbor:?}");
        }
    }
}

/// A floor whose free edges lean outward, the wall below its edge along `curve`, and that edge.
fn leaning(curve: &BSplineCurve<Point3>) -> (Shell, Wire) {
    let [a, b] = [curve.front(), curve.back()];
    let far = [Point3::new(-2., a.y, a.z), Point3::new(-2., b.y - 1.5, b.z)];
    let [a, b, d, c] = [a, b, far[0], far[1]].map(builder::vertex);
    let edge = Edge::new(&a, &b, curve.clone().into());
    let floor: Wire = vec![
        builder::line(&a, &d),
        builder::line(&d, &c),
        builder::line(&c, &b),
        edge.inverse(),
    ]
    .into();
    let shell: Shell = vec![
        builder::try_attach_plane(&[floor]).unwrap(),
        builder::tsweep(&edge, -2. * Vector3::unit_z()),
    ]
    .into();
    (shell, vec![edge].into())
}

/// Splitting the curve of the edge near its end does not move it, but rounding the poles of a short
/// span leaves it with large higher derivatives.
#[test]
fn a_last_span_of_rounding_size_does_not_bend_the_contacts() {
    let poles = [(0.57, -0.38), (0.61, -1.63), (0.42, -2.81), (0.35, -3.99)];
    let poles = poles.map(|(x, y)| Point3::new(x, y, 3.7));
    let curve = BSplineCurve::new(KnotVec::bezier_knot(3), poles.to_vec());
    let bevel = |span: Option<f64>| {
        let (shell, wire) = leaning(&curve);
        if let Some(span) = span {
            let mut curve = curve.clone();
            for _ in 0..3 {
                curve.add_knot(1. - span);
            }
            curve.control_point_mut(5).z += 4. * f64::EPSILON;
            wire[0].set_curve(curve.into());
        }
        let size = ChamferSize::Chords(0.3, 0.2);
        let result = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
        check(&shell, &result, &wire).remove(0)
    };
    let smooth = bevel(None);
    for span in [1e-2, 1e-4, 1.6e-6, 3e-7] {
        let split = bevel(Some(span));
        for (split, smooth) in split.edge_iter().zip(smooth.edge_iter()) {
            let (split, smooth) = (split.oriented_curve(), smooth.oriented_curve());
            let [(a, b), (c, d)] = [split.range_tuple(), smooth.range_tuple()];
            for i in 0..=16 {
                let w = i as f64 / 16.;
                let point = split.subs(a + (b - a) * w);
                let near = smooth.search_nearest_parameter(point, c + (d - c) * w, 100);
                let gap = near.map(|t| smooth.subs(t).distance(point));
                assert!(gap.is_some_and(|gap| gap < 1e-6), "{span:e}: {gap:?}");
            }
        }
    }
}

/// A ring with a cylinder on its inner edge, which is returned too.
fn rim() -> (Shell, Wire) {
    let points = [(3., 0.), (2., 0.), (2., 2.)].map(|(x, z)| Point3::new(x, 0., z));
    let axis = Vector3::unit_z();
    let shell = builder::rsweep(&polyline(&points), Point3::origin(), axis, Rad(7.), 3);
    let inner = |e: &Edge| {
        let ends = [e.front().point(), e.back().point()];
        let on_rim =
            |p: Point3| p.z.abs() < TOLERANCE && (p.to_vec().magnitude() - 2.).abs() < TOLERANCE;
        ends.into_iter().all(on_rim)
    };
    let mut edges = Vec::<Edge>::new();
    for edge in shell.edge_iter().filter(inner) {
        if edges.iter().all(|e| e.id() != edge.id()) {
            edges.push(edge);
        }
    }
    let mut rim: Wire = vec![edges.remove(0)].into();
    while !edges.is_empty() {
        let end = rim.back_vertex().unwrap().clone();
        let next = edges
            .iter()
            .position(|e| e.front() == &end || e.back() == &end);
        let edge = edges.remove(next.unwrap());
        rim.push_back(if edge.front() == &end {
            edge
        } else {
            edge.inverse()
        });
    }
    assert!(rim.is_closed());
    (shell, rim)
}

#[test]
fn a_closed_wire_leaves_the_boundary_alone() {
    let (shell, rim) = rim();
    let kept = PI * (9. - 2.5 * 2.5) + 2. * PI * 2. * 1.5;

    let chamfer = try_chamfer_shell_along_wire(&shell, &rim, chords(0.5), TOL).unwrap();
    let new = check(&shell, &chamfer, &rim);
    assert_eq!(new.len(), rim.len());
    assert!(new.iter().all(|face| free_ends(&chamfer, face).is_empty()));
    assert_near(area(&chamfer, 1e-5), kept + PI * 4.5 * 0.5 * SQRT_2, 1e-3);

    let round = try_fillet_shell_along_wire(&shell, &rim, 0.5, TOL).unwrap();
    check(&shell, &round, &rim);
    let torus = 2. * PI * 0.5 * (2.5 * FRAC_PI_2 - 0.5);
    assert_near(area(&round, 1e-5), kept + torus, 1e-3);
}

#[test]
fn an_angle_is_measured_on_the_side_of_its_reference() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let (shell, wire) = folded(legs, Vector3::new(0., 0., 5.));
    for (side, wire) in [(0, wire.clone()), (1, wire.clone()), (0, wire.inverse())] {
        let size = ChamferSize::Angle {
            reference: shell[side].id(),
            distance: 0.5,
            angle: Rad(PI / 6.),
        };
        let chamfer = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
        check(&shell, &chamfer, &wire);
        let areas = [0, 1].map(|i| area(&vec![chamfer[i].clone()].into(), TOL));
        let far = 0.5 * (PI / 6.).tan();
        assert_near(areas[side], [15., 20.][side] - 2.5, 1e-6);
        assert_near(areas[1 - side], [15., 20.][1 - side] - 5. * far, 1e-6);
    }
}

/// A cylinder of radius 2 on a plane, along one of its rulings.
#[test]
fn projected_lengths_are_no_chords_on_a_curved_face() {
    const RADIUS: f64 = 2.;
    let (o, up) = (Point3::origin(), 5. * Vector3::unit_z());
    let at = |turn: f64| Point3::new(RADIUS * turn.sin(), RADIUS * (1. - turn.cos()), 0.);
    let ends = [at(0.), at(FRAC_PI_2), Point3::new(-3., 1., 0.)].map(builder::vertex);
    let profile: Wire = vec![
        builder::line(&ends[2], &ends[0]),
        builder::circle_arc(&ends[0], &ends[1], at(PI / 4.)),
    ]
    .into();
    let shell = builder::tsweep(&profile, up);
    let wire: Wire = vec![edge_between(&shell, o, o + up)].into();
    let plane = (ends[2].point() - o).normalize();
    let (d0, d1) = (0.4, 0.9);
    let (arc, chord) = ((d1 / RADIUS).atan(), 2. * (d1 / (2. * RADIUS)).asin());
    for (turn, size) in [
        (arc, ChamferSize::Projected as fn(f64, f64) -> _),
        (chord, ChamferSize::Chords),
    ] {
        let contact = at(turn);
        let width = contact.distance(o + plane * d0);
        for (wire, size) in [(wire.clone(), size(d0, d1)), (wire.inverse(), size(d1, d0))] {
            let chamfer = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
            let new = check(&shell, &chamfer, &wire);
            assert_eq!(new.len(), 1);
            for end in free_ends(&chamfer, &new[0]) {
                assert_near(length(&end), width, 1e-6);
                let met = [end.front(), end.back()].map(|v| v.point());
                let met = met.map(|p| Point3::new(p.x, p.y, 0.).distance(contact));
                assert_near(met[0].min(met[1]), 0., 1e-6);
            }
        }
    }
}

/// A floor with a wall on its edge, which turns by `turn` halfway.
fn turning_wall(turn: f64) -> (Shell, Wire) {
    let corner = Point3::new(2., 0., 0.);
    let end = corner + 2. * Vector3::new(turn.cos(), turn.sin(), 0.);
    let path = polyline(&[Point3::origin(), corner, end]);
    let walls = builder::tsweep(&path, 2. * Vector3::unit_z());
    let back = [Point3::new(4., 3., 0.), Point3::new(0., 3., 0.)].map(builder::vertex);
    let mut floor = path.clone();
    floor.push_back(builder::line(path.back_vertex().unwrap(), &back[0]));
    floor.push_back(builder::line(&back[0], &back[1]));
    floor.push_back(builder::line(&back[1], path.front_vertex().unwrap()));
    let floor = builder::try_attach_plane(&[floor]).unwrap();
    let mut shell: Shell = walls;
    let runs_along = |face: &Face| face.edge_iter().any(|e| e == path[0]);
    let turned = shell.iter().any(runs_along) == runs_along(&floor);
    shell.push(if turned { floor.inverse() } else { floor });
    (shell, path)
}

#[test]
fn only_turns_below_the_tolerance_count_as_tangent() {
    let (shell, wire) = turning_wall(1e-5);
    let chamfer = try_chamfer_shell_along_wire(&shell, &wire, chords(0.5), TOL).unwrap();
    assert_eq!(check(&shell, &chamfer, &wire).len(), 2);
    assert_near(area(&chamfer, TOL), 20. - 4. + 2. * SQRT_2, 1e-4);

    for turn in [1e-3, 0.3, 1.2] {
        let (shell, wire) = turning_wall(turn);
        let error = try_chamfer_shell_along_wire(&shell, &wire, chords(0.5), TOL).unwrap_err();
        assert_eq!(error.code, Code::UnsupportedGeometry, "{error}");
        try_fillet_shell_along_wire(&shell, &wire, 0.5, TOL).unwrap_err();
    }
}

fn refuses(shell: &Shell, wire: &Wire, size: f64) -> [Code; 2] {
    [
        try_chamfer_shell_along_wire(shell, wire, chords(size), TOL)
            .unwrap_err()
            .code,
        try_fillet_shell_along_wire(shell, wire, size, TOL)
            .unwrap_err()
            .code,
    ]
}

#[test]
fn blends_stay_on_their_faces() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let (shell, wire) = folded(legs, Vector3::new(0., 0., 5.));
    refuses(&shell, &wire, 3.5);

    // A hole across the contact, and one between the contact and the fold.
    for hole in [(0.3, 0.7), (0.1, 0.2)] {
        let points = [(hole.0, 2.), (hole.0, 3.), (hole.1, 3.), (hole.1, 2.)];
        let vertices = points.map(|(x, z)| builder::vertex(Point3::new(x, 0., z)));
        let hole: Wire = (0..4)
            .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % 4]))
            .collect();
        // The outer loop goes up at x = 0, and so does this one at its smaller x.
        let mut wrong = shell.clone();
        wrong[0].try_add_boundary(hole.clone()).unwrap();
        assert_eq!(
            refuses(&wrong, &wire, 0.05),
            [Code::InvalidInputTopology; 2]
        );
        let mut shell = shell.clone();
        shell[0].try_add_boundary(hole.inverse()).unwrap();
        assert_eq!(refuses(&shell, &wire, 0.5), [Code::OutsideNeighbour; 2]);
    }
}

#[test]
fn blends_do_not_cut_into_other_faces() {
    let profile = [(3., 0.), (0., 0.), (0., 4.), (0.2, 4.), (0.2, 0.05)];
    let points = profile.map(|(x, y)| Point3::new(x, y, 0.));
    let shell = builder::tsweep(&polyline(&points), 5. * Vector3::unit_z());
    let fold = edge_between(&shell, points[1], points[1] + 5. * Vector3::unit_z());
    assert_eq!(
        refuses(&shell, &vec![fold.clone()].into(), 0.5),
        [Code::OutsideNeighbour; 2]
    );
    let clear = try_chamfer_shell_along_wire(&shell, &vec![fold.clone()].into(), chords(0.1), TOL);
    check(&shell, &clear.unwrap(), &vec![fold].into());
}

/// A wall stands on the boundary at one end of the fold, but only beside one of its faces.
#[test]
fn a_boundary_on_one_side_only_is_no_end() {
    let o = Point3::origin();
    let (up, out) = (Vector3::unit_z(), Vector3::new(0., 4., 0.));
    let mut shell = builder::tsweep(
        &polyline(&[o + 3. * Vector3::unit_x(), o, o + out]),
        5. * up,
    );
    let base = edge_between(&shell, o, o + out);
    let wall = builder::tsweep(&base, Vector3::new(-2., 0., 0.));
    let runs = |face: &Face| face.edge_iter().find(|e| e.id() == base.id()).unwrap();
    let mut same = shell
        .iter()
        .filter(|f| f.edge_iter().any(|e| e.id() == base.id()))
        .map(runs);
    let turned = same.next_back().unwrap() == runs(&wall);
    shell.push(if turned { wall.inverse() } else { wall });
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    let fold = edge_between(&shell, o, o + 5. * up);
    refuses(&shell, &vec![fold].into(), 0.5);
}

#[test]
fn malformed_input_is_refused() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let (shell, wire) = folded(legs, Vector3::new(0., 0., 5.));
    assert_eq!(
        refuses(&shell, &Wire::new(), 0.5),
        [Code::EmptySelection; 2]
    );
    let free = edge_between(&shell, Point3::origin(), Point3::origin() + legs[0]);
    refuses(&shell, &vec![free].into(), 0.5);
    let bad = try_chamfer_shell_along_wire(&shell, &wire, chords(0.5), 0.).unwrap_err();
    assert_eq!(bad.code, Code::InvalidTolerance);

    let flipped: Shell = vec![shell[0].clone(), shell[1].inverse()].into();
    assert_eq!(
        refuses(&flipped, &wire, 0.5),
        [Code::InvalidInputTopology; 2]
    );
    // Another sheet that touches this one in a single vertex.
    let corner = wire.front_vertex().unwrap();
    let points = [Point3::new(-2., 0., 0.), Point3::new(0., -2., 0.)].map(builder::vertex);
    let sheet: Wire = vec![
        builder::line(corner, &points[0]),
        builder::line(&points[0], &points[1]),
        builder::line(&points[1], corner),
    ]
    .into();
    let mut touching = shell.clone();
    touching.push(builder::try_attach_plane(&[sheet]).unwrap());
    assert_eq!(
        refuses(&touching, &wire, 0.5),
        [Code::InvalidInputTopology; 2]
    );
}

/// A cap `z = 1 - x² - y²` on a disk. Only its two rim edges meet at their ends.
fn cap() -> Shell {
    let square = |i: usize| [4., -4., 4.][i];
    let at = |i: usize| 2. * (i as f64 - 1.);
    let row = |i: usize| (0..3).map(move |j| Point3::new(at(i), at(j), 1. - square(i) - square(j)));
    let knots = KnotVec::bezier_knot(2);
    let points = (0..3).map(|i| row(i).collect()).collect();
    let dome = BSplineSurface::new((knots.clone(), knots), points);
    let ends = [1., -1.].map(|x| builder::vertex(Point3::new(x, 0., 0.)));
    let rim: Wire = vec![
        builder::circle_arc(&ends[0], &ends[1], Point3::new(0., 1., 0.)),
        builder::circle_arc(&ends[1], &ends[0], Point3::new(0., -1., 0.)),
    ]
    .into();
    let disk = builder::try_attach_plane(&[rim.inverse()]).unwrap();
    let shell: Shell = vec![Face::new(vec![rim], dome.into()), disk].into();
    assert_eq!(shell.shell_condition(), ShellCondition::Closed);
    assert!(shell.is_geometric_consistent());
    shell
}

#[test]
fn a_wire_that_stops_between_its_own_faces_is_refused() {
    let shell = cap();
    let wire: Wire = vec![shell[0].boundaries()[0][0].clone()].into();
    refuses(&shell, &wire, 0.1);
}

/// Gives a straight edge an intersection curve that has no point in `gap`, a part of its range
/// from 0 to 1, because its leader stands still there. Elsewhere it runs along the edge.
fn break_edge(edge: &Edge, gap: [f64; 2]) {
    const RAMP: f64 = 1. / 131072.;
    let (from, to) = (edge.absolute_front().point(), edge.absolute_back().point());
    let along = to - from;
    let stop = (gap[0] + gap[1]) / 2.;
    let in_gap = |t: f64| gap[0] <= t && t <= gap[1];
    let point = |t: f64| from + along * if in_gap(t) { stop } else { t };
    let mut cuts = vec![0., gap[0] - RAMP, gap[0], gap[1], gap[1] + RAMP, 1.];
    cuts.retain(|t| (0. ..=1.).contains(t));
    cuts.dedup();
    let mut poles = vec![point(0.)];
    for cut in cuts.windows(2) {
        let beside = cut.iter().any(|&t| in_gap(t));
        let middle = if beside { stop } else { (cut[0] + cut[1]) / 2. };
        poles.extend([from + along * middle, point(cut[1])]);
    }
    let inner = cuts[1..cuts.len() - 1].iter().flat_map(|&t| [t; 2]);
    let knots: Vec<_> = [0.; 3].into_iter().chain(inner).chain([1.; 3]).collect();
    let leader = BSplineCurve::new(KnotVec::from(knots), poles);
    let axis = [Vector3::unit_x(), Vector3::unit_y()][usize::from(along.y.abs() < 1e-9)];
    let across = along.cross(axis);
    let [first, second] =
        [across, along.cross(across)].map(|v| Plane::new(from, to, from + v).into());
    let curve: Curve = IntersectionCurve::new(first, second, leader).into();
    assert!(gap.iter().all(|&t| curve.try_subs(t).is_none()));
    assert!([0.3, 0.8]
        .iter()
        .all(|&t| in_gap(t) || curve.try_subs(t).is_some()));
    edge.set_curve(curve);
}

/// A fillet, a chamfer by chords and one by an angle, all of size 0.5. They leave `shell` alone.
fn blends(shell: &Shell, wire: &Wire) -> [std::result::Result<Shell, Diagnostic>; 3] {
    let snapshot = || serde_json::to_string(&shell.compress()).unwrap();
    let before = snapshot();
    let angle = ChamferSize::Angle {
        reference: shell[0].id(),
        distance: 0.5,
        angle: Rad(PI / 4.),
    };
    let results = [
        try_fillet_shell_along_wire(shell, wire, 0.5, TOL),
        try_chamfer_shell_along_wire(shell, wire, chords(0.5), TOL),
        try_chamfer_shell_along_wire(shell, wire, angle, TOL),
    ];
    assert_eq!(before, snapshot());
    let operations = ["fillet", "chamfer", "chamfer"].map(|s| format!("{s}_shell_along_wire"));
    for (result, operation) in results.iter().zip(operations) {
        assert!(result
            .as_ref()
            .err()
            .is_none_or(|e| e.operation == operation));
    }
    results
}

fn assert_unknown(shell: &Shell, wire: &Wire, selection: usize) {
    for result in blends(shell, wire) {
        let error = result.unwrap_err();
        assert_eq!(
            (error.code, error.stage),
            (Code::UnknownEdge, "validate_input")
        );
        assert_eq!(error.context.selection_index, Some(selection));
    }
}

fn assert_unsampled(result: &std::result::Result<Shell, Diagnostic>, face: Option<usize>) {
    let error = result.as_ref().unwrap_err();
    assert_eq!(
        (error.code, error.stage),
        (Code::ProjectionFailed, "sample_boundary")
    );
    assert_eq!(error.context.face_index, face);
    assert_eq!(error.context.selection_index, face.is_none().then_some(0));
}

/// A fold along two edges.
fn split_fold() -> (Shell, Wire) {
    let (o, up) = (Point3::origin(), Vector3::unit_z());
    let profile = [o + 3. * Vector3::unit_x(), o, o + 4. * Vector3::unit_y()];
    let mut shell = builder::tsweep(&polyline(&profile), 2. * up);
    let top: Wire = profile
        .windows(2)
        .map(|p| edge_between(&shell, p[0] + 2. * up, p[1] + 2. * up))
        .collect();
    shell.extend(builder::tsweep(&top, 3. * up));
    let fold = [(0., 2.), (2., 5.)].map(|(a, b)| edge_between(&shell, o + a * up, o + b * up));
    (shell, fold.to_vec().into())
}

#[test]
fn foreign_wires_are_refused_before_they_are_evaluated() {
    let (shell, own) = split_fold();
    assert!(blends(&shell, &own).iter().all(|result| result.is_ok()));
    for gap in [None, Some([0.; 2]), Some([0.25, 0.75]), Some([1.; 2])] {
        // The same edges of another shell, as an earlier or a later version of it has.
        let (_, stale) = split_fold();
        if let Some(gap) = gap {
            stale.iter().for_each(|edge| break_edge(edge, gap));
        }
        assert_unknown(&shell, &stale, 0);
        assert_unknown(&shell, &stale.inverse(), 0);
        // A foreign edge that continues an edge of the shell.
        let end = builder::vertex(own[1].back().point());
        let foreign = Edge::new(own[0].back(), &end, stale[1].curve());
        assert_unknown(&shell, &vec![own[0].clone(), foreign].into(), 1);
    }
}

#[test]
fn boundaries_without_a_point_are_diagnosed() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let (o, up) = (Point3::origin(), Vector3::new(0., 0., 5.));
    let broken = |a: Point3, b: Point3, gap: [f64; 2]| {
        let (shell, wire) = folded(legs, up);
        let edge = edge_between(&shell, a, b);
        break_edge(&edge, gap);
        let face = shell
            .iter()
            .position(|f| f.edge_iter().any(|e| e.id() == edge.id()));
        (shell, wire, face)
    };
    let free = [
        (o, o + legs[0]),
        (o + legs[0], o + legs[0] + up),
        (o + up, o + up + legs[1]),
    ];
    for (a, b) in free {
        let (shell, wire, face) = broken(a, b, [0.25, 0.75]);
        for wire in [wire.clone(), wire.inverse()] {
            for result in blends(&shell, &wire) {
                assert_unsampled(&result, face);
            }
        }
    }
    // The division of these straight edges skips a gap at one parameter. Only the chamfers look
    // for a point there, beside the fold.
    for (a, b, gap) in [
        (o, o + legs[0], 63. / 64.),
        (o + up, o + up + legs[1], 1. / 64.),
    ] {
        let (shell, wire, _) = broken(a, b, [gap; 2]);
        let [fillet, chamfers @ ..] = blends(&shell, &wire);
        assert!(fillet.is_ok());
        chamfers
            .iter()
            .for_each(|result| assert_unsampled(result, None));
        // No blend needs a point as far from the fold as this.
        let (shell, wire, _) = broken(a, b, [1. - gap; 2]);
        assert!(blends(&shell, &wire).iter().all(|result| result.is_ok()));
    }
}

#[test]
fn a_selected_edge_without_a_point_is_diagnosed() {
    let legs = [Vector3::new(3., 0., 0.), Vector3::new(0., 4., 0.)];
    let broken = |gap: [f64; 2]| {
        let (shell, wire) = folded(legs, Vector3::new(0., 0., 5.));
        break_edge(&wire[0], gap);
        blends(&shell, &wire)
    };
    for gap in [[0.5; 2], [0.45, 0.55], [0.25, 0.75]] {
        for result in broken(gap) {
            let error = result.unwrap_err();
            assert_eq!(
                (error.code, error.stage),
                (Code::ProjectionFailed, "sample_boundary")
            );
        }
    }
    // Chamfers sample their contacts in this gap, which the division skips.
    let [_, chamfers @ ..] = broken([0.2, 0.25]);
    for result in chamfers {
        let error = result.unwrap_err();
        assert_eq!(
            (error.code, error.stage),
            (Code::BlendConstructionFailed, "find_contact")
        );
    }
    for k in 1..19 {
        for error in broken([k, k + 1].map(|k| k as f64 / 20.))
            .into_iter()
            .filter_map(|r| r.err())
        {
            let expected = [Code::ProjectionFailed, Code::BlendConstructionFailed];
            assert!(expected.contains(&error.code), "{error}");
        }
    }
}
