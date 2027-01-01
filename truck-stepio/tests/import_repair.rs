//! Budgeted reconstruction of loose vertices and off-support edges in STEP input.
//!
//! The fixtures are unmodified native OCCT captures of `chamfer/*_sequence/C1`.

use truck_meshalgo::prelude::*;
use truck_modeling::{builder, Curve, EuclideanSpace, Matrix4, Rad, Solid, Surface};
use truck_modeling::{Face as ModelingFace, Vertex};
use truck_stepio::{
    out::*,
    r#in::{
        repair::*,
        step_geometry::{BSplineCurve, Curve3D, KnotVec, Surface as StepSurface},
        ManifoldSolidBrepHolder, Table,
    },
};
use truck_topology::{compress::*, shell::ShellCondition};

type StepSolid = CompressedSolid<Point3, Curve3D, StepSurface>;

const BUDGET: RepairBudget = RepairBudget {
    vertex: 1.1e-4,
    edge: 5e-6,
};

fn brep(table: &Table) -> &ManifoldSolidBrepHolder {
    assert_eq!(table.manifold_solid_brep.len(), 1);
    table.manifold_solid_brep.values().next().unwrap()
}

fn modeling(solid: &StepSolid) -> CompressedSolid<Point3, Curve, Surface> {
    solid
        .try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        )
        .unwrap()
}

fn closed_mesh(solid: &Solid, tol: f64) -> PolygonMesh {
    let mut mesh = solid.triangulation(tol).to_polygon();
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    assert_eq!(mesh.shell_condition(), ShellCondition::Closed);
    mesh
}

fn largest(repaired: &[Repaired], entity: &str) -> f64 {
    repaired
        .iter()
        .filter(|r| r.entity == entity)
        .map(|r| r.displacement)
        .fold(0., f64::max)
}

fn clamped(surface: &Surface, (u, v): (f64, f64)) -> (f64, f64) {
    let (urange, vrange) = surface.try_range_tuple();
    let clamp = |range: Option<(f64, f64)>, t: f64| range.map_or(t, |(a, b)| t.clamp(a, b));
    (clamp(urange, u), clamp(vrange, v))
}

fn uv_excess(surface: &Surface, (u, v): (f64, f64)) -> f64 {
    let (urange, vrange) = surface.try_range_tuple();
    [(urange, u), (vrange, v)]
        .into_iter()
        .filter_map(|(range, t)| range.map(|(a, b)| (a - t).max(t - b)))
        .fold(0., f64::max)
}

fn distance_to_segment(p: Point3, a: Point3, b: Point3) -> f64 {
    let (d, length2) = (b - a, a.distance2(b));
    let t = match length2 > 0. {
        true => ((p - a).dot(d) / length2).clamp(0., 1.),
        false => 0.,
    };
    p.distance(a + d * t)
}

/// Checks a repair of a native capture against the file and the native volume.
fn assert_native_repair(step: &str, volume: f64, budget: RepairBudget) -> Vec<Repaired> {
    let mut table = Table::from_step(step).unwrap();
    let (repaired, changes) = table.to_repaired_solid(brep(&table), budget).unwrap();
    // The tolerant import keeps the imported vertices, curves and supports.
    table.edge_tolerance = Some(budget.vertex);
    let (imported, skipped) = table.to_compressed_solid(brep(&table)).unwrap();
    assert!(skipped.is_empty());
    let (imported, model) = (modeling(&imported), modeling(&repaired));
    assert!(!Solid::extract(imported.clone())
        .unwrap()
        .is_geometric_consistent());

    let (old, new) = (&imported.boundaries[0], &model.boundaries[0]);
    assert_eq!(old.vertices.len(), new.vertices.len());
    assert_eq!(old.edges.len(), new.edges.len());
    assert_eq!(old.faces.len(), new.faces.len());
    assert_eq!(new.vertices.len() + new.faces.len(), new.edges.len() + 2);

    let mut moved = 0;
    for (p, q) in old.vertices.iter().zip(&new.vertices) {
        assert!(p.distance(*q) <= budget.vertex);
        moved += usize::from(p != q);
    }
    let reported = |entity| changes.iter().filter(|r| r.entity == entity).count();
    assert_eq!(moved, reported("VERTEX_POINT"));

    for (old, new_edge) in old.edges.iter().zip(&new.edges) {
        assert_eq!(old.vertices, new_edge.vertices);
        assert!(new_edge
            .curve
            .front()
            .near(&new.vertices[new_edge.vertices.0]));
        assert!(new_edge
            .curve
            .back()
            .near(&new.vertices[new_edge.vertices.1]));
        let touched = [new_edge.vertices.0, new_edge.vertices.1]
            .into_iter()
            .any(|i| imported.boundaries[0].vertices[i] != new.vertices[i]);
        // Strict conversion joins the vertices of a line, so a loose one tilts the reference.
        let allowed = match touched {
            true => budget.vertex,
            false => budget.edge,
        };
        let points = |curve: &Curve, count: usize| -> Vec<Point3> {
            let (a, b) = curve.range_tuple();
            let t = |i| a + (b - a) * i as f64 / count as f64;
            (0..=count).map(|i| curve.subs(t(i))).collect()
        };
        let reference = points(&old.curve, 4000);
        for p in points(&new_edge.curve, 400) {
            let distance = reference
                .windows(2)
                .map(|s| distance_to_segment(p, s[0], s[1]))
                .fold(f64::INFINITY, f64::min);
            assert!(distance <= allowed + 1e-8, "{distance:e} > {allowed:e}");
        }
    }
    for (old, new_face) in old.faces.iter().zip(&new.faces) {
        assert_eq!(old.boundaries, new_face.boundaries);
        assert_eq!(old.orientation, new_face.orientation);
        let surface = &new_face.surface;
        for edge in new_face.boundaries.iter().flatten() {
            let curve = &new.edges[edge.index].curve;
            assert!(surface.include(curve));
            let ((a, b), mut hint) = (curve.range_tuple(), None);
            for i in 0..=1000 {
                let p = curve.subs(a + (b - a) * i as f64 / 1000.);
                let uv = surface.search_nearest_parameter(p, hint, 100).unwrap();
                assert!(surface.subs(uv.0, uv.1).distance(p) < 2. * TOLERANCE);
                // Parameters are no lengths, so measure to the finite support in space.
                let inside = clamped(surface, uv);
                assert!(surface.subs(inside.0, inside.1).distance(p) <= budget.edge);
                hint = Some(uv);
            }
        }
        // The original support is still part of the repaired one.
        let ((u0, u1), (v0, v1)) = old.surface.try_range_tuple().both().unwrap();
        for i in 0..=12 {
            for j in 0..=4 {
                let (u, v) = (
                    u0 + (u1 - u0) * i as f64 / 12.,
                    v0 + (v1 - v0) * j as f64 / 4.,
                );
                let p = old.surface.subs(u, v);
                let foot = surface.search_nearest_parameter(p, None, 100).unwrap();
                // The sweep length of an extrusion is fitted to its edges.
                if uv_excess(surface, foot) <= 0. {
                    assert!(surface.subs(foot.0, foot.1).distance(p) < 1e-9);
                }
            }
        }
    }

    let solid = Solid::extract(model).unwrap();
    assert_eq!(
        solid.boundaries()[0].shell_condition(),
        ShellCondition::Closed
    );
    assert!(solid.is_geometric_consistent());
    let mesh = closed_mesh(&solid, 2e-5);
    assert!((mesh.volume() / volume - 1.).abs() < 1e-4);
    let source = Solid::extract(imported)
        .unwrap()
        .triangulation(2e-5)
        .to_polygon();
    let (a, b) = (source.bounding_box(), mesh.bounding_box());
    assert!(a.min().distance(b.min()) <= budget.vertex);
    assert!(a.max().distance(b.max()) <= budget.vertex);
    changes
}

trait BothRanges {
    fn both(self) -> Option<((f64, f64), (f64, f64))>;
}
impl BothRanges for (Option<(f64, f64)>, Option<(f64, f64)>) {
    fn both(self) -> Option<((f64, f64), (f64, f64))> { self.0.zip(self.1) }
}

const ANGLE: &str = include_str!("fixtures/import-repair/dist-angle-c1-004.step");
const EQUAL: &str = include_str!("fixtures/import-repair/equal-dist-c1-005.step");

#[test]
fn loose_native_vertices_are_solved_from_their_supports() {
    let table = Table::from_step(ANGLE).unwrap();
    let (_, skipped) = table.to_compressed_solid(brep(&table)).unwrap();
    assert!(!skipped.is_empty(), "strict conversion stays strict");
    let changes = assert_native_repair(ANGLE, 0.002939033272326493, BUDGET);
    assert!((largest(&changes, "VERTEX_POINT") - 7.1098e-5).abs() < 1e-8);
}

#[test]
fn native_edges_are_rebuilt_on_both_supports() {
    let changes = assert_native_repair(EQUAL, 0.0029319629218987186, BUDGET);
    assert_eq!(largest(&changes, "VERTEX_POINT"), 0.);
    let edge = largest(&changes, "EDGE_CURVE");
    assert!(edge > 2.6e-6 && edge < 3e-6);
    assert!(changes.iter().any(|r| r.entity == "FACE_SURFACE"));
}

#[test]
fn native_repairs_beyond_the_budget_are_refused() {
    let refused = |step, budget| {
        let table = Table::from_step(step).unwrap();
        match table.to_repaired_solid(brep(&table), budget) {
            Err(RepairError::ExceedsBudget { required, budget }) => {
                assert!(required.displacement > budget);
                required.entity
            }
            other => panic!("{other:?}"),
        }
    };
    let vertex = RepairBudget {
        vertex: 7e-5,
        ..BUDGET
    };
    assert_eq!(refused(ANGLE, vertex), "VERTEX_POINT");
    // The native edge tolerance of this capture does not cover its own deviation.
    let edge = RepairBudget {
        edge: 2.60494403335457e-6,
        ..BUDGET
    };
    assert_eq!(refused(EQUAL, edge), "EDGE_CURVE");
}

/// Every import failure of the captures, on the unmodified files.
#[test]
#[ignore = "needs TRUCK_OCCT_CAPTURES, a directory of captured OCCT chamfer cases"]
fn all_captured_sequence_imports_are_repaired() {
    let root = std::path::PathBuf::from(std::env::var("TRUCK_OCCT_CAPTURES").unwrap());
    let cases = [
        ("dist_angle", vec![2, 3, 4, 5, 6, 7, 8]),
        ("dist_dist", vec![4, 5, 6]),
        ("equal_dist", vec![4, 5, 8]),
    ];
    std::thread::scope(|scope| {
        for (family, numbers) in cases {
            for number in numbers {
                let prefix = root.join(format!("chamfer/{family}_sequence/C1/capture/{number:03}"));
                scope.spawn(move || {
                    let read = |suffix: &str| {
                        std::fs::read_to_string(format!("{}.input.{suffix}", prefix.display()))
                            .unwrap()
                    };
                    let record: serde_json::Value = serde_json::from_str(&read("json")).unwrap();
                    let volume = record["volume"].as_f64().unwrap();
                    let changes = assert_native_repair(&read("step"), volume, BUDGET);
                    println!(
                        "{family} {number:03}: vertex {:.3e}, edge {:.3e}, support {:.3e}",
                        largest(&changes, "VERTEX_POINT"),
                        largest(&changes, "EDGE_CURVE"),
                        largest(&changes, "FACE_SURFACE"),
                    );
                });
            }
        }
    });
}

#[test]
fn consistent_imports_are_unchanged() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../resources/step");
    let mut solids = 0;
    for entry in std::fs::read_dir(root).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_none_or(|e| e != "step") {
            continue;
        }
        let table = Table::from_step(&std::fs::read_to_string(&path).unwrap()).unwrap();
        for holder in table.manifold_solid_brep.values() {
            let (strict, skipped) = table.to_compressed_solid(holder).unwrap();
            assert!(skipped.is_empty());
            let (repaired, changes) = table.to_repaired_solid(holder, BUDGET).unwrap();
            assert!(changes.is_empty(), "{path:?}: {changes:?}");
            assert_eq!(strict, repaired, "{path:?}");
            solids += 1;
        }
    }
    assert!(solids > 10);
}

fn step(solid: &CompressedSolid<Point3, Curve, Surface>) -> String {
    StepDisplay::new(
        Default::default(),
        StepDesign::from_model(StepModel::from(solid)),
    )
    .to_string()
}

fn prism(points: &[Point3], sweep: Vector3) -> Solid {
    let vertices: Vec<Vertex> = points.iter().map(|p| builder::vertex(*p)).collect();
    let edges: Vec<_> = (0..vertices.len())
        .map(|i| builder::line(&vertices[i], &vertices[(i + 1) % vertices.len()]))
        .collect();
    let face: ModelingFace = builder::try_attach_plane(&[edges.into()]).unwrap();
    builder::tsweep(&face, sweep)
}

fn cube() -> Solid {
    let base = [(0., 0.), (2., 0.), (2., 2.), (0., 2.)].map(|(x, y)| Point3::new(x, y, 0.));
    prism(&base, 2. * Vector3::unit_z())
}

#[test]
fn displaced_corners_return_to_their_planes_in_any_placement() {
    let placements = [
        (1., 0., 1.),
        (0.05, 0.73, 1.),
        (100., 2.1, 1.),
        (0.05, 0.73, 600.),
    ];
    for (scale, angle, shift) in placements {
        let placement = Matrix4::from_translation(Vector3::new(1., -2., 3.) * shift)
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(angle))
            * Matrix4::from_scale(scale);
        let exact = builder::transformed(&cube(), placement).compress();
        for corner in 0..8 {
            let mut loose = exact.clone();
            let offset = Vector3::new(3e-5, -2e-5, 4e-5);
            loose.boundaries[0].vertices[corner] += offset;
            let table = Table::from_step(&step(&loose)).unwrap();
            let (solid, changes) = table.to_repaired_solid(brep(&table), BUDGET).unwrap();
            let vertices: Vec<_> = changes
                .iter()
                .filter(|r| r.entity == "VERTEX_POINT")
                .collect();
            assert_eq!(vertices.len(), 1);
            assert!((vertices[0].displacement - offset.magnitude()).abs() < 1e-9);
            assert_eq!(changes.len(), 4, "one vertex and its three edges");
            for p in &exact.boundaries[0].vertices {
                let vertices = &solid.boundaries[0].vertices;
                assert!(vertices.iter().any(|q| q.distance(*p) < 1e-9));
            }
            let solid = Solid::extract(modeling(&solid)).unwrap();
            assert!(solid.is_geometric_consistent());
            let volume = closed_mesh(&solid, 1e-3).volume();
            assert!((volume / (2. * scale).powi(3) - 1.).abs() < 1e-7);
        }
    }
}

#[test]
fn edges_that_bulge_off_their_planes_are_rebuilt() {
    let exact = cube().compress();
    let bulge = Vector3::new(2e-6, 3e-6, 1e-6);
    for index in 0..12 {
        for clustered in [false, true] {
            let mut loose = exact.clone();
            let edge = &mut loose.boundaries[0].edges[index];
            let (p, q) = (edge.curve.front(), edge.curve.back());
            let knots = match clustered {
                true => vec![0., 0., 0., 0.48, 0.5, 0.52, 1., 1., 1.],
                false => vec![0., 0., 0., 0.25, 0.5, 0.75, 1., 1., 1.],
            };
            // Greville points reproduce the line; one control lifts a single narrow bulge.
            let mut points: Vec<_> = (0..6)
                .map(|i| p + (q - p) * ((knots[i + 1] + knots[i + 2]) / 2.))
                .collect();
            points[3] += bulge;
            edge.curve = Curve::BSplineCurve(BSplineCurve::new(KnotVec::from(knots), points));
            let table = Table::from_step(&step(&loose)).unwrap();
            let (solid, changes) = table.to_repaired_solid(brep(&table), BUDGET).unwrap();
            let [change] = changes.as_slice() else {
                panic!("{changes:?}")
            };
            assert_eq!(change.entity, "EDGE_CURVE");
            let across = bulge - (q - p) * bulge.dot(q - p) / (q - p).magnitude2();
            assert!(change.displacement > 0.4 * across.magnitude());
            assert!(change.displacement < across.magnitude());
            for edge in &solid.boundaries[0].edges {
                let (a, b) = edge.curve.range_tuple();
                let (p, q) = (edge.curve.front(), edge.curve.back());
                for i in 0..=100 {
                    let r = edge.curve.subs(a + (b - a) * i as f64 / 100.) - p;
                    let off = r.cross(q - p).magnitude() / (q - p).magnitude();
                    assert!(off < 2e-8);
                }
            }
            let budget = RepairBudget {
                edge: change.displacement * 0.99,
                ..BUDGET
            };
            assert!(matches!(
                table.to_repaired_solid(brep(&table), budget),
                Err(RepairError::ExceedsBudget { .. })
            ));
        }
    }
}

#[test]
fn invalid_budgets_are_refused() {
    let table = Table::from_step(&step(&cube().compress())).unwrap();
    for bad in [-1e-9, f64::NAN, f64::INFINITY] {
        for budget in [
            RepairBudget {
                vertex: bad,
                ..BUDGET
            },
            RepairBudget {
                edge: bad,
                ..BUDGET
            },
        ] {
            assert!(matches!(
                table.to_repaired_solid(brep(&table), budget),
                Err(RepairError::InvalidBudget)
            ));
        }
    }
    let zero = RepairBudget {
        vertex: 0.,
        edge: 0.,
    };
    let (_, changes) = table.to_repaired_solid(brep(&table), zero).unwrap();
    assert!(changes.is_empty());
}

fn ambiguous_vertex(solid: &Solid, corner: Point3, offset: Vector3, budget: RepairBudget) {
    let mut loose = solid.compress();
    let vertex = loose.boundaries[0]
        .vertices
        .iter_mut()
        .find(|p| (**p).near(&corner))
        .unwrap();
    *vertex += offset;
    let table = Table::from_step(&step(&loose)).unwrap();
    let result = table.to_repaired_solid(brep(&table), budget);
    assert!(
        matches!(
            result,
            Err(RepairError::Ambiguous {
                entity: "VERTEX_POINT",
                ..
            })
        ),
        "{result:?}"
    );
}

#[test]
fn ambiguous_vertices_are_refused() {
    let offset = Vector3::new(3e-5, -2e-5, 4e-5);
    // The budget reaches the neighbouring corners.
    let wide = RepairBudget {
        vertex: 1.,
        edge: 1.,
    };
    ambiguous_vertex(&cube(), Point3::origin(), offset, wide);
    // Two sides meet at one degree, so their crossing is badly determined.
    let width = f64::to_radians(1.).tan();
    let wedge = prism(
        &[
            Point3::origin(),
            Point3::new(1., 0., 0.),
            Point3::new(1., width, 0.),
        ],
        Vector3::unit_z(),
    );
    ambiguous_vertex(&wedge, Point3::origin(), offset, BUDGET);
}

#[test]
fn seam_vertices_without_three_supports_are_refused() {
    let source = include_str!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../resources/step/occt-cylinder.step"
    ));
    let table = Table::from_step(source).unwrap();
    let id = *table.vertex_point.keys().min().unwrap();
    let point = source
        .lines()
        .find_map(|line| line.strip_prefix(&format!("#{id} = VERTEX_POINT('',")))
        .unwrap()
        .trim_end_matches(");");
    let line = source
        .lines()
        .find(|line| line.starts_with(&format!("{point} = CARTESIAN_POINT")))
        .unwrap();
    let start = line.rfind('(').unwrap() + 1;
    let x: f64 = line[start..].split(',').next().unwrap().parse().unwrap();
    let rest = &line[start + line[start..].find(',').unwrap()..];
    let moved = format!("{}{:?}{rest}", &line[..start], x + 3e-5);
    let table = Table::from_step(&source.replace(line, &moved)).unwrap();
    assert!(matches!(
        table.to_repaired_solid(brep(&table), BUDGET),
        Err(RepairError::Ambiguous { .. })
    ));
}

type ModelingShell = CompressedShell<Point3, Curve, Surface>;

const SHELL_BUDGET: RepairBudget = RepairBudget {
    vertex: 1e-4,
    edge: 1e-4,
};

/// Two walls of a box corner: `x = 0` and `y = 0` meet along the z axis.
fn walls() -> ModelingShell {
    let points = [(3., 0.), (0., 0.), (0., 4.)].map(|(x, y)| Point3::new(x, y, 0.));
    let vertices = points.map(builder::vertex);
    let profile: truck_modeling::Wire = (0..2)
        .map(|i| builder::line(&vertices[i], &vertices[i + 1]))
        .collect();
    builder::tsweep(&profile, 5. * Vector3::unit_z()).compress()
}

type Repair = Result<(ModelingShell, Vec<Repaired>), RepairError>;

fn repair_shell(shell: &ModelingShell, budget: RepairBudget) -> Repair {
    let text = StepDisplay::new(
        Default::default(),
        StepDesign::from_model(StepModel::from(shell)),
    )
    .to_string();
    let table = Table::from_step(&text).unwrap();
    assert!(table.manifold_solid_brep.is_empty());
    let model = table.shell_based_surface_model.values().next().unwrap();
    let (shells, repaired) = table.to_repaired_shells(model, budget)?;
    let [shell] = shells.as_slice() else {
        panic!("{} shells", shells.len())
    };
    let shell = shell.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Ok((shell.unwrap(), repaired))
}

/// `walls` with the vertex at `corner` moved by `offset` and nothing else changed.
fn loose_walls(corner: Point3, offset: Vector3) -> ModelingShell {
    let mut shell = walls();
    let vertex = shell
        .vertices
        .iter_mut()
        .find(|p| (**p).near(&corner))
        .unwrap();
    *vertex += offset;
    shell
}

fn assert_open_and_consistent(shell: ModelingShell) {
    let shell = truck_modeling::Shell::extract(shell).unwrap();
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    assert_eq!(shell.extract_boundaries().len(), 1);
    assert!(shell.is_geometric_consistent());
}

#[test]
fn consistent_shells_are_unchanged() {
    let (shell, repaired) = repair_shell(&walls(), SHELL_BUDGET).unwrap();
    assert!(repaired.is_empty(), "{repaired:?}");
    assert_eq!(shell.vertices, walls().vertices);
    assert_open_and_consistent(shell);
}

/// A free vertex has one support or two, so it keeps what they leave open.
#[test]
fn free_vertices_move_to_the_nearest_point_on_their_supports() {
    let offset = Vector3::new(3e-5, -4e-5, 2e-5);
    for (corner, on_supports) in [
        (Point3::new(0., 0., 5.), Vector3::new(0., 0., 2e-5)),
        (Point3::new(3., 0., 0.), Vector3::new(3e-5, 0., 2e-5)),
        (Point3::new(0., 4., 5.), Vector3::new(0., -4e-5, 2e-5)),
    ] {
        let (shell, repaired) = repair_shell(&loose_walls(corner, offset), SHELL_BUDGET).unwrap();
        let expected = corner + on_supports;
        let nearest = |p: &Point3| p.distance(expected);
        let found = shell.vertices.iter().map(nearest).fold(f64::MAX, f64::min);
        assert!(found < 1e-9, "{corner:?}: {found}");
        let moved = largest(&repaired, "VERTEX_POINT");
        assert!((moved - (offset - on_supports).magnitude()).abs() < 1e-9);
        assert_open_and_consistent(shell);
    }
}

#[test]
fn free_edges_are_projected_onto_their_support() {
    let mut loose = walls();
    let edge = loose
        .edges
        .iter_mut()
        .find(|e| e.curve.front().near(&Point3::new(3., 0., 0.)) && e.curve.back().x < 1.)
        .unwrap();
    let (p, q) = (edge.curve.front(), edge.curve.back());
    // Off the wall by at most 3e-5, and bent within it by more than the budget.
    let middle = p.midpoint(q) + Vector3::new(0., 6e-5, 0.4);
    edge.curve = Curve::BSplineCurve(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![p, middle, q],
    ));
    let (shell, repaired) = repair_shell(&loose, SHELL_BUDGET).unwrap();
    assert!((largest(&repaired, "EDGE_CURVE") - 3e-5).abs() < 1e-8);
    let bent = shell.edges.iter().map(|edge| {
        let (a, b) = edge.curve.range_tuple();
        edge.curve.subs((a + b) / 2.)
    });
    assert!(bent
        .clone()
        .any(|p| p.distance(Point3::new(1.5, 0., 0.2)) < 1e-7));
    assert_open_and_consistent(shell);

    let tight = RepairBudget {
        edge: 2.9e-5,
        ..SHELL_BUDGET
    };
    let error = repair_shell(&loose, tight).unwrap_err();
    assert!(
        matches!(error, RepairError::ExceedsBudget { .. }),
        "{error}"
    );
}

#[test]
fn shell_repairs_beyond_the_budget_are_refused() {
    for corner in [Point3::new(0., 0., 5.), Point3::new(3., 0., 0.)] {
        let loose = loose_walls(corner, Vector3::new(0., 1.1e-4, 0.));
        let error = repair_shell(&loose, SHELL_BUDGET).unwrap_err();
        assert!(
            matches!(error, RepairError::ExceedsBudget { .. }),
            "{error}"
        );
    }
}

/// Two parallel sheets share an edge, but no point lies on both.
#[test]
fn supports_without_a_common_point_are_refused() {
    let points = [-1., 0., 1.].map(|x| Point3::new(x, 0., 0.));
    let vertices = points.map(builder::vertex);
    let profile: truck_modeling::Wire = (0..2)
        .map(|i| builder::line(&vertices[i], &vertices[i + 1]))
        .collect();
    let mut shell = builder::tsweep(&profile, Vector3::unit_y()).compress();
    repair_shell(&shell, SHELL_BUDGET).unwrap();
    shell.faces[1]
        .surface
        .transform_by(Matrix4::from_translation(Vector3::new(0., 0., 3e-5)));
    let error = repair_shell(&shell, SHELL_BUDGET).unwrap_err();
    assert!(matches!(error, RepairError::Ambiguous { .. }), "{error}");
}
