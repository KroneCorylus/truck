//! Repair of STEP shells and solids whose faces touch without crossing.
//!
//! Such faces do not determine the edge between them, so the imported curve has to. The fixtures
//! are unmodified native OCCT captures of `chamfer/*/E6`, `chamfer/*/E9`, `blend/simple/R6` and
//! `blend/simple/V7`. `blend/simple/Q9` and `R5` are E6 and E9 at ten times the size.

use std::f64::consts::PI;
use truck_meshalgo::prelude::*;
use truck_modeling::{
    builder, BSplineCurve, BSplineSurface, Curve, Edge, EuclideanSpace, Face, KnotVec, Line,
    Matrix4, Rad, Shell, Solid, Surface, Wire,
};
use truck_stepio::{
    out::*,
    r#in::{repair::*, Table},
};
use truck_topology::{compress::*, shell::ShellCondition};

type Compressed = CompressedShell<Point3, Curve, Surface>;

const BUDGET: RepairBudget = RepairBudget {
    vertex: 1e-4,
    edge: 1e-4,
};
const OFFSET: Vector3 = Vector3::new(3e-5, -2e-5, 4e-5);

macro_rules! capture {
    ($name: literal) => {
        include_str!(concat!("fixtures/import-repair/shell-", $name, ".step"))
    };
}

fn modeling<C, S>(shell: &CompressedShell<Point3, C, S>) -> Compressed
where
    for<'a> Curve: TryFrom<&'a C>,
    for<'a> Surface: TryFrom<&'a S>, {
    shell
        .try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        )
        .unwrap()
}

fn repair(text: &str) -> Result<(Compressed, Vec<Repaired>), RepairError> {
    repair_within(text, BUDGET)
}

fn repair_within(
    text: &str,
    budget: RepairBudget,
) -> Result<(Compressed, Vec<Repaired>), RepairError> {
    let table = Table::from_step(text).unwrap();
    let model = table.shell_based_surface_model.values().next().unwrap();
    let (shells, repaired) = table.to_repaired_shells(model, budget)?;
    assert_eq!(shells.len(), 1);
    Ok((modeling(&shells[0]), repaired))
}

fn write(shell: &Compressed) -> String {
    let design = StepDesign::from_model(StepModel::from(shell));
    StepDisplay::new(Default::default(), design).to_string()
}

fn largest(repaired: &[Repaired], entity: &str) -> f64 {
    let moved = repaired.iter().filter(|r| r.entity == entity);
    moved.map(|r| r.displacement).fold(0., f64::max)
}

/// A floor `z = 0` that runs smoothly into a polynomial slope along `x = 0`, and the wall `y = 0`
/// below both. The slope touches the floor to the given order.
fn smooth_step(order: usize) -> Shell {
    let [a, o, b, c, d] = [(-1., 0.), (0., 0.), (1., 0.5), (1., -1.), (-1., -1.)]
        .map(|(x, z)| builder::vertex(Point3::new(x, 0., z)));
    let controls = (1..order).map(|i| Point3::new(i as f64 / order as f64, 0., 0.));
    let profile: Wire = [
        builder::line(&a, &o),
        builder::bezier(&o, &b, controls.collect()),
    ]
    .into();
    let mut shell = builder::tsweep(&profile, 2. * Vector3::unit_y());
    let mut outline = profile;
    outline.extend([
        builder::line(&b, &c),
        builder::line(&c, &d),
        builder::line(&d, &a),
    ]);
    let wall: Face = builder::try_attach_plane(&[outline]).unwrap();
    shell.push(wall);
    if shell.shell_condition() != ShellCondition::Oriented {
        let wall = shell.pop().unwrap();
        shell.push(wall.inverse());
    }
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    shell
}

fn placements() -> [Matrix4; 3] {
    [(1., 0., 0.), (0.1, 0.73, 1.), (10., 2.1, 1e3)].map(|(scale, angle, shift)| {
        Matrix4::from_translation(shift * Vector3::new(1., -2., 3.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(angle))
            * Matrix4::from_scale(scale)
    })
}

fn vertex_at(shell: &mut Compressed, point: Point3) -> &mut Point3 {
    let near = |p: &&mut Point3| p.distance(point) < 1e-5;
    shell.vertices.iter_mut().find(near).unwrap()
}

/// How far the nearest vertex is from `point`.
fn vertex_error(shell: &Compressed, point: Point3) -> f64 {
    let distances = shell.vertices.iter().map(|p| p.distance(point));
    distances.fold(f64::MAX, f64::min)
}

fn assert_consistent(shell: &Compressed) {
    for edge in &shell.edges {
        assert!(edge.curve.front().near(&shell.vertices[edge.vertices.0]));
        assert!(edge.curve.back().near(&shell.vertices[edge.vertices.1]));
    }
    for face in &shell.faces {
        for edge in face.boundaries.iter().flatten() {
            assert!(face.surface.include(&shell.edges[edge.index].curve));
        }
    }
}

fn assert_open(shell: &Compressed) -> Shell {
    assert_consistent(shell);
    let shell = Shell::extract(shell.clone()).unwrap();
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    assert_eq!(shell.extract_boundaries().len(), 1);
    shell
}

/// The contact and the wall determine a vertex that the three faces alone do not.
#[test]
fn a_vertex_between_touching_faces_is_found_on_their_contact() {
    for (order, placement) in [2, 3]
        .into_iter()
        .flat_map(|n| placements().map(|p| (n, p)))
    {
        let exact = builder::transformed(&smooth_step(order), placement);
        let y = placement.transform_vector(Vector3::unit_y()).normalize();
        for (corner, expected) in [
            (Point3::origin(), Vector3::zero()),
            // Nothing tells where the contact ends, so the vertex keeps its place along it.
            (Point3::new(0., 2., 0.), y * y.dot(OFFSET)),
        ] {
            let corner = placement.transform_point(corner);
            let mut loose = exact.compress();
            *vertex_at(&mut loose, corner) += OFFSET;
            let (shell, repaired) = repair(&write(&loose)).unwrap();
            let error = vertex_error(&shell, corner + expected);
            assert!(error < 1e-9, "{order} {corner:?}: {error:e}");
            let moved = largest(&repaired, "VERTEX_POINT");
            assert!((moved - OFFSET.distance(expected)).abs() < 1e-9);
            assert_open(&shell);
        }
    }
}

/// Four patches of one smooth surface leave their common vertex to the four curves between them,
/// which the rounding of a file keeps from meeting exactly.
#[test]
fn a_vertex_inside_a_smooth_surface_is_found_where_its_curves_meet() {
    let height = |x: f64, y: f64| 0.3 * x * x - 0.2 * x * y + 0.1 * y * y;
    let patch = |x: f64, y: f64, rise: f64| {
        // Bezier controls of the quadratic form over the unit square at (x, y).
        let blossom = |a: f64, b: f64, c: f64, d: f64| {
            0.3 * a * b - 0.05 * (a + b) * (c + d) + 0.1 * c * d + rise
        };
        let ends = |s: f64, i: usize| [(s, s), (s, s + 1.), (s + 1., s + 1.)][i];
        let controls = (0..3).map(|i| {
            let (a, b) = ends(x, i);
            let row = (0..3).map(|j| {
                let (c, d) = ends(y, j);
                Point3::new((a + b) / 2., (c + d) / 2., blossom(a, b, c, d))
            });
            row.collect()
        });
        let knots = KnotVec::bezier_knot(2);
        BSplineSurface::new((knots.clone(), knots), controls.collect())
    };
    let vertices: Vec<_> = (0..9)
        .map(|i| {
            let (x, y) = ((i % 3) as f64 - 1., (i / 3) as f64 - 1.);
            builder::vertex(Point3::new(x, y, height(x, y)))
        })
        .collect();
    for rise in [0., 4e-7] {
        let mut edges = std::collections::HashMap::new();
        let mut edge = |i: usize, j: usize, curve: BSplineCurve<Point3>| {
            let (a, b) = (i.min(j), i.max(j));
            let edge = edges.entry((a, b)).or_insert_with(|| {
                Edge::new(&vertices[a], &vertices[b], Curve::BSplineCurve(curve))
            });
            match i < j {
                true => edge.clone(),
                false => edge.inverse(),
            }
        };
        // Each curve comes from the first patch that it bounds, and the second patch is off.
        let shell: Shell = [(0, 0), (1, 0), (0, 1), (1, 1)]
            .into_iter()
            .map(|(i, j)| {
                let rise = if (i, j) == (1, 0) { rise } else { 0. };
                let surface = patch(i as f64 - 1., j as f64 - 1., rise);
                let corner = i + 3 * j;
                let wire = [
                    edge(corner, corner + 1, surface.row_curve(0)),
                    edge(corner + 1, corner + 4, surface.column_curve(2)),
                    edge(corner + 4, corner + 3, surface.row_curve(2)),
                    edge(corner + 3, corner, surface.column_curve(0)),
                ];
                Face::new(vec![wire.into()], Surface::BSplineSurface(surface))
            })
            .collect();
        let mut loose = shell.compress();
        assert_open(&loose);
        *vertex_at(&mut loose, Point3::origin()) += OFFSET;
        let (shell, _) = repair(&write(&loose)).unwrap();
        let error = vertex_error(&shell, Point3::origin());
        assert!(error < 1e-9 + rise, "{rise:e}: {error:e}");
        assert_open(&shell);
    }
}

/// A box with one rounded edge. The round touches both sides beside it.
#[test]
fn touching_faces_of_a_solid_are_repaired_at_a_third_face() {
    let profile = {
        let [a, b, c, d, e] = [(0., 0.), (2., 0.), (3., 1.), (3., 2.), (0., 2.)]
            .map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
        let (sin, cos) = (PI / 4.).sin_cos();
        let wire: Wire = [
            builder::line(&a, &b),
            builder::circle_arc(&b, &c, Point3::new(2. + sin, 1. - cos, 0.)),
            builder::line(&c, &d),
            builder::line(&d, &e),
            builder::line(&e, &a),
        ]
        .into();
        builder::try_attach_plane(&[wire]).unwrap()
    };
    let solid: Solid = builder::tsweep(&profile, 1.5 * Vector3::unit_z());
    for placement in placements() {
        let exact = builder::transformed(&solid, placement);
        for corner in [(2., 0., 0.), (3., 1., 0.), (2., 0., 1.5)].map(Point3::from) {
            let corner = placement.transform_point(corner);
            let mut loose = exact.compress();
            *vertex_at(&mut loose.boundaries[0], corner) += OFFSET;
            let model = StepDesign::from_model(StepModel::from(&loose));
            let text = StepDisplay::new(Default::default(), model).to_string();
            let table = Table::from_step(&text).unwrap();
            let holder = table.manifold_solid_brep.values().next().unwrap();
            let (solid, _) = table.to_repaired_solid(holder, BUDGET).unwrap();
            let shell = modeling(&solid.boundaries[0]);
            assert!(vertex_error(&shell, corner) < 1e-9);
            assert_consistent(&shell);
            let scale = placement[0].magnitude();
            let volume = (6. - (1. - PI / 4.)) * 1.5 * scale.powi(3);
            let mesh = Shell::extract(shell).unwrap();
            let mesh = mesh.triangulation(1e-3 * scale).to_polygon();
            assert!((mesh.volume().abs() / volume - 1.).abs() < 1e-3);
        }
    }
}

/// The seam of a cylinder is an edge between a face and itself.
#[test]
fn a_seam_vertex_of_a_shell_returns_to_its_seam() {
    let cylinder = include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../resources/step/occt-cylinder.step"
    ));
    let shell = cylinder.replace(
        "MANIFOLD_SOLID_BREP('',#16)",
        "SHELL_BASED_SURFACE_MODEL('',(#16))",
    );
    let (exact, repaired) = repair(&shell).unwrap();
    assert!(repaired.is_empty());
    assert_eq!(exact.vertices.len(), 2);
    for (point, id) in [((2., 0., 10.), 23), ((2., 0., 0.), 57)] {
        let point = Point3::from(point);
        let record = format!("#{id} = CARTESIAN_POINT('',(");
        let start = shell.find(&record).unwrap() + record.len();
        let end = start + shell[start..].find(')').unwrap();
        let moved = point + OFFSET;
        let moved = format!("{:.17E},{:.17E},{:.17E}", moved.x, moved.y, moved.z);
        let loose = format!("{}{moved}{}", &shell[..start], &shell[end..]);
        let (repaired, _) = repair(&loose).unwrap();
        assert!(vertex_error(&repaired, point) < 1e-9);
        assert_consistent(&repaired);
    }
}

/// Moves the model in a STEP file without changing anything else in it.
fn placed(text: &str, placement: Matrix4) -> String {
    const RECORD: &str = "CARTESIAN_POINT('',(";
    let mut parts = text.split(RECORD);
    let mut placed = parts.next().unwrap().to_string();
    for part in parts {
        let (list, rest) = part.split_once(')').unwrap();
        let numbers: Vec<f64> = list.split(',').map(|x| x.trim().parse().unwrap()).collect();
        placed += RECORD;
        placed += &match numbers[..] {
            [x, y, z] => {
                let p = placement.transform_point(Point3::new(x, y, z));
                format!("{:.17E},{:.17E},{:.17E}", p.x, p.y, p.z)
            }
            _ => list.to_string(),
        };
        placed += ")";
        placed += rest;
    }
    placed
}

fn segment_distance(p: Point3, a: Point3, b: Point3) -> f64 {
    let d = b - a;
    let t = (p - a).dot(d) / d.magnitude2();
    p.distance(a + d * t.clamp(0., 1.))
}

/// Projects by Gauss-Newton steps, apart from the searches that the repair uses.
fn surface_foot(surface: &Surface, p: Point3) -> Point3 {
    let (Some(u), Some(v)) = surface.try_range_tuple() else {
        panic!("the captures only have spline surfaces");
    };
    let at = |(a, b): (f64, f64), i: usize| a + (b - a) * i as f64 / 8.;
    let distance = |(u, v): (f64, f64)| surface.subs(u, v).distance(p);
    let starts = (0..81).map(|i| (at(u, i % 9), at(v, i / 9)));
    let start = starts.min_by(|a, b| distance(*a).total_cmp(&distance(*b)));
    let (mut u, mut v) = start.unwrap();
    for _ in 0..8 {
        let (du, dv, rest) = (
            surface.uder(u, v),
            surface.vder(u, v),
            p - surface.subs(u, v),
        );
        let (e, f, g) = (du.magnitude2(), du.dot(dv), dv.magnitude2());
        let (x, y, d) = (du.dot(rest), dv.dot(rest), e * g - f * f);
        u += (g * x - f * y) / d;
        v += (e * y - f * x) / d;
    }
    surface.subs(u, v)
}

/// Checks a repaired capture against the file and the area that OCCT measures on it.
fn assert_capture(text: &str, area: f64) -> Vec<Repaired> {
    let (shell, repaired) = repair(text).unwrap();
    let mut table = Table::from_step(text).unwrap();
    // The tolerant import keeps the vertices and curves of the file.
    table.edge_tolerance = Some(BUDGET.edge);
    let model = table.shell_based_surface_model.values().next().unwrap();
    let (imported, skipped) = table.to_compressed_shells(model).unwrap();
    assert!(skipped.is_empty());
    let imported = modeling(&imported[0]);
    for (p, q) in imported.vertices.iter().zip(&shell.vertices) {
        assert!(p.distance(*q) <= BUDGET.vertex);
    }
    assert_eq!(imported.edges.len(), shell.edges.len());
    for (old, new) in imported.edges.iter().zip(&shell.edges) {
        assert_eq!(old.vertices, new.vertices);
        let samples = |curve: &Curve, n: usize| -> Vec<Point3> {
            let (a, b) = curve.range_tuple();
            let t = |i| a + (b - a) * i as f64 / n as f64;
            (0..=n).map(|i| curve.subs(t(i))).collect()
        };
        let polyline = samples(&old.curve, 1000);
        for p in samples(&new.curve, 20) {
            let distance = polyline.windows(2).map(|s| segment_distance(p, s[0], s[1]));
            let distance = distance.fold(f64::MAX, f64::min);
            assert!(distance <= BUDGET.edge, "{distance:e}");
        }
        // Checked apart from the consistency of the kernel: every edge lies on its faces.
        let index = shell.edges.iter().position(|e| std::ptr::eq(e, new));
        for face in &shell.faces {
            if face
                .boundaries
                .iter()
                .flatten()
                .any(|e| Some(e.index) == index)
            {
                for p in samples(&new.curve, 20) {
                    assert!(surface_foot(&face.surface, p).near(&p));
                }
            }
        }
    }
    assert_eq!(imported.faces.len(), shell.faces.len());
    let mesh = assert_open(&shell)
        .triangulation(1e-4 * area.sqrt())
        .to_polygon();
    let triangles = mesh.faces().triangle_iter().map(|t| {
        let [a, b, c] = t.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    let measured: f64 = triangles.sum();
    assert!((measured / area - 1.).abs() < 1e-4, "{measured} {area}");
    repaired
}

/// Repairs a capture as it is, and placed at three scales, with no displacement above those given
/// for the vertices and edges of the original.
fn assert_repaired(text: &str, area: f64, scales: [f64; 3], needed: [f64; 2]) {
    repair(text).unwrap();
    // Much farther away, rounding keeps the searches on the smallest faces from converging.
    let turned = Matrix4::from_translation(Vector3::new(30., -20., 10.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for (scale, placement) in scales
        .into_iter()
        .zip([turned, turned, Matrix4::identity()])
    {
        let text = placed(text, placement * Matrix4::from_scale(scale));
        let repaired = assert_capture(&text, area * scale * scale);
        for (entity, needed) in ["VERTEX_POINT", "EDGE_CURVE"].into_iter().zip(needed) {
            let moved = largest(&repaired, entity);
            assert!(moved < needed * scale * 1.01, "{scale} {entity} {moved:e}");
        }
    }
}

#[test]
fn e6_is_repaired() {
    let scales = [0.2, 1., 3.];
    assert_repaired(
        capture!("e6"),
        15.367870165731132,
        scales,
        [5.3e-8, 1.95e-5],
    );
}

/// At ten times the size this is `blend/simple/R5`.
#[test]
fn e9_is_repaired() {
    let scales = [0.2, 1., 10.];
    assert_repaired(
        capture!("e9"),
        29.44522224159988,
        scales,
        [3.16e-6, 9.48e-6],
    );
}

#[test]
fn r6_is_repaired() {
    let scales = [0.1, 0.5, 1.];
    assert_repaired(
        capture!("r6"),
        2956.0322425390723,
        scales,
        [6.1e-7, 9.52e-5],
    );
}

/// The budget is a length, so a larger copy of a shell can need more than it allows.
#[test]
fn captures_that_miss_their_geometry_by_more_than_the_budget_are_refused() {
    // `blend/simple/Q9`. The end of an edge is 1.944e-4 from its vertex.
    let q9 = placed(capture!("e6"), Matrix4::from_scale(10.));
    // A vertex is 1.936e-3 from the face #230, which no reconstruction can mend.
    for (text, id, entity, needed) in [
        (q9.as_str(), 312, "EDGE_CURVE", 1.944e-4),
        (capture!("v7"), 76, "VERTEX_POINT", 1.0645e-4),
    ] {
        match repair(text) {
            Err(RepairError::ExceedsBudget { required, budget }) => {
                assert_eq!((required.id, required.entity), (id, entity));
                assert!((required.displacement / needed - 1.).abs() < 1e-3);
                assert_eq!(budget, 1e-4);
            }
            other => panic!("{other:?}"),
        }
    }
}

/// A smooth step and the line along which its faces touch, from `(0, 0, 0)` to `(0, 2, 0)`,
/// written after `spoil` changed them.
fn spoiled<C: Into<Curve>>(spoil: impl FnOnce(&mut Compressed, [Point3; 2]) -> C) -> String {
    let mut shell = smooth_step(2).compress();
    let contact = shell.edges.iter().position(|edge| {
        let ends = [edge.curve.front(), edge.curve.back()];
        ends.iter().all(|p| p.x.abs() + p.z.abs() < 1e-9)
    });
    let contact = contact.unwrap();
    let curve = &shell.edges[contact].curve;
    let ends = [curve.front(), curve.back()];
    shell.edges[contact].curve = spoil(&mut shell, ends).into();
    write(&shell)
}

fn spline<const N: usize>(controls: [Point3; N]) -> BSplineCurve<Point3> {
    BSplineCurve::new(KnotVec::bezier_knot(N - 1), controls.to_vec())
}

fn loosen(shell: &mut Compressed, y: f64, offset: Vector3) {
    *vertex_at(shell, Point3::new(0., y, 0.)) += offset;
}

fn assert_exceeds(error: RepairError, entity: &str, displacement: f64, allowed: f64) {
    let RepairError::ExceedsBudget { required, budget } = error else {
        panic!("{error}");
    };
    assert_eq!((required.entity, budget), (entity, allowed));
    assert!((required.displacement - displacement).abs() < 1e-9);
}

/// The curve where faces touch is continued like the faces, as far as the edge budget allows, and
/// the vertex budget only covers the vertex.
#[test]
fn a_contact_that_ends_short_of_its_vertex_is_continued() {
    let shortened = |gap: f64, offset: Vector3, vertex: f64, edge: f64| {
        let text = spoiled(|shell, ends| {
            loosen(shell, 0., offset);
            spline(ends.map(|p| {
                if p.y < 1. {
                    p + gap * Vector3::unit_y()
                } else {
                    p
                }
            }))
        });
        repair_within(&text, RepairBudget { vertex, edge })
    };
    let moved = OFFSET.magnitude();
    for (gap, offset, vertex, edge) in [
        (1.001e-6, OFFSET, 1e-4, 1e-4),
        (9.9e-5, OFFSET, 1e-4, 1e-4),
        (3e-5, OFFSET, moved + 1e-8, 3e-5 + 1e-8),
        (9.9e-5, OFFSET, moved + 1e-8, 1e-4),
        (1.1e-6, OFFSET, 1e-4, 1.1e-6 + 1e-8),
        (9.9e-5, Vector3::zero(), 0., 1e-4),
    ] {
        let (shell, repaired) = shortened(gap, offset, vertex, edge).unwrap();
        assert!(vertex_error(&shell, Point3::origin()) < 1e-9);
        assert!((largest(&repaired, "VERTEX_POINT") - offset.magnitude()).abs() < 1e-9);
        assert!((largest(&repaired, "EDGE_CURVE") - gap).abs() < 1e-9);
        assert_open(&shell);
    }
    for (gap, offset, vertex, edge, entity) in [
        (1.1e-4, OFFSET, 1e-4, 1e-4, "EDGE_CURVE"),
        (3e-5, OFFSET, 1e-4, 3e-5 - 1e-8, "EDGE_CURVE"),
        (3e-5, OFFSET, 1e-3, 1e-5, "EDGE_CURVE"),
        (3e-5, OFFSET, 1e-4, 0., "EDGE_CURVE"),
        (3e-5, OFFSET, moved - 1e-8, 1e-3, "VERTEX_POINT"),
        (3e-5, OFFSET, 0., 1e-3, "VERTEX_POINT"),
    ] {
        let error = shortened(gap, offset, vertex, edge).unwrap_err();
        let (displacement, budget) = match entity {
            "EDGE_CURVE" => (gap, edge),
            _ => (moved, vertex),
        };
        assert_exceeds(error, entity, displacement, budget);
    }
}

/// The vertices are within the tolerance of the line, and the line is within that of the faces, but
/// one vertex is not. The vector of a line says nothing about its ends.
#[test]
fn a_vertex_near_a_contact_still_has_to_lie_on_its_faces() {
    let rise = 9e-7 * Vector3::unit_z();
    for length in [0.01, 1., 10.] {
        let text = spoiled(|shell, ends| {
            loosen(shell, 0., OFFSET);
            loosen(shell, 2., 2. * rise);
            let [p, q] = ends.map(|p| p + rise);
            Line(p, p + (q - p) * length)
        });
        let (shell, _) = repair(&text).unwrap();
        for y in [0., 2.] {
            assert!(vertex_error(&shell, Point3::new(0., y, 0.) + rise) < 1e-9);
        }
        assert_open(&shell);
    }
}

/// Coincident controls leave the curve without a tangent at that end, which then tells nothing
/// about the place of a loose vertex there.
#[test]
fn a_contact_without_a_tangent_is_refused() {
    let degenerate = |end: f64, repeated: usize, loose: f64, offset: Vector3| {
        let text = spoiled(|shell, ends| {
            loosen(shell, loose, offset);
            let controls = ends.map(|p| vec![p; if p.y == end { repeated } else { 1 }]);
            let controls = controls.concat();
            BSplineCurve::new(KnotVec::bezier_knot(controls.len() - 1), controls)
        });
        repair(&text)
    };
    for (end, repeated) in [(0., 2), (0., 3), (2., 2), (2., 3)] {
        let (_, repaired) = degenerate(end, repeated, end, Vector3::zero()).unwrap();
        assert!(repaired.is_empty());
        let beyond = if end > 0. { -OFFSET } else { OFFSET };
        for offset in [beyond, beyond.y * Vector3::unit_y()] {
            match degenerate(end, repeated, end, offset) {
                Err(RepairError::Ambiguous { entity, .. }) => assert_eq!(entity, "VERTEX_POINT"),
                other => panic!("{end} {repeated} {offset:?}: {other:?}"),
            }
        }
        // Short of that end the curve has a tangent, and nothing but the wall at `y = 0` moves the
        // vertex along it.
        match degenerate(end, repeated, end, -beyond) {
            Ok((shell, _)) => {
                let expected = Point3::new(0., if end > 0. { end + OFFSET.y } else { 0. }, 0.);
                assert!(vertex_error(&shell, expected) < 1e-9);
            }
            Err(error) => assert!(matches!(error, RepairError::Ambiguous { .. }), "{error}"),
        }
        // The other end has a tangent.
        let (shell, repaired) = degenerate(end, repeated, 2. - end, OFFSET).unwrap();
        let along = if end > 0. { 0. } else { OFFSET.y };
        let expected = Point3::new(0., 2. - end + along, 0.);
        assert!(vertex_error(&shell, expected) < 1e-9);
        // The straight edges beside it follow the vertex.
        assert!(largest(&repaired, "EDGE_CURVE") < along.abs() + 1e-9);
        assert_open(&shell);
    }
}

/// Curves that cannot be where the faces touch, and faces that do not touch.
#[test]
fn contacts_without_a_witness_are_refused() {
    let moved = |offset: Vector3| {
        repair(&spoiled(|shell, ends| {
            loosen(shell, 0., OFFSET);
            spline(ends.map(|p| p + offset))
        }))
    };
    moved(Vector3::zero()).unwrap();
    // Off both faces, by more than the tolerance but less than the budget.
    let error = moved(Vector3::new(0., 0., 2e-5)).unwrap_err();
    assert!(matches!(error, RepairError::Ambiguous { .. }), "{error}");
    // Along both faces, but out of reach of the vertex.
    let error = moved(Vector3::new(1.6e-4, 0., 0.)).unwrap_err();
    assert!(
        matches!(error, RepairError::ExceedsBudget { .. }),
        "{error}"
    );
    // The faces cross at half a degree, and the curve is where a contact would be.
    let error = repair(&spoiled(|shell, ends| {
        loosen(shell, 0., OFFSET);
        let turn = Matrix4::from_angle_y(Rad(f64::to_radians(-0.5)));
        for face in &mut shell.faces {
            if face.surface.subs(0.5, 0.5).z > 1e-3 {
                face.surface.transform_by(turn);
            }
        }
        spline(ends)
    }))
    .unwrap_err();
    assert!(matches!(error, RepairError::Ambiguous { .. }), "{error}");
}

#[test]
fn contact_vertices_beyond_the_budget_are_refused() {
    // Most of the first offset lies within the faces that touch.
    for offset in [
        Vector3::new(1.05e-4, 0., 3e-5),
        Vector3::new(0., 0., 1.1e-4),
    ] {
        let mut shell = smooth_step(3).compress();
        *vertex_at(&mut shell, Point3::origin()) += offset;
        let error = repair(&write(&shell)).unwrap_err();
        assert!(
            matches!(error, RepairError::ExceedsBudget { .. }),
            "{error}"
        );
    }
}
