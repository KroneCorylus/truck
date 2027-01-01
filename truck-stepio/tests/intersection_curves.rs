//! `INTERSECTION_CURVE` is written with both of its surfaces, and read as the curve those surfaces
//! define rather than as the 3D curve that only guides it.

use ruststep::{
    ast::{DataSection, EntityInstance, Name, Parameter},
    tables::EntityTable,
};
use std::{collections::HashSet, f64::consts::PI, str::FromStr};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_stepio::{
    out::*,
    r#in::{step_geometry, EdgeCurveHolder, SurfaceAnyHolder, Table},
};
use truck_topology::compress;

type Shell = compress::CompressedShell<Point3, Curve, Surface>;
type ReadShell = compress::CompressedShell<Point3, step_geometry::Curve3D, step_geometry::Surface>;

const CUBE: &str = include_str!("../../resources/step/occt-cube.step");

/// A unit cube with a hole of radius 1/4. The leaders of its 8 intersection curves are parabolas.
fn punched_cube() -> CompressedSolid {
    let json = include_str!("../../resources/shape/punched-cube-shapeops.json");
    serde_json::from_str(json).unwrap()
}

fn to_step(solid: &CompressedSolid) -> String {
    let design = StepDesign::from_model(StepModel::from(solid));
    StepDisplay::new(Default::default(), design).to_string()
}

fn read(table: &Table) -> (ReadShell, Vec<String>) {
    let solid = table.manifold_solid_brep.values().next().unwrap();
    let (mut solid, skipped) = table.to_compressed_solid(solid).unwrap();
    assert_eq!(solid.boundaries.len(), 1);
    let skipped = skipped.iter().map(ToString::to_string).collect();
    (solid.boundaries.pop().unwrap(), skipped)
}

fn modeling(shell: &ReadShell) -> Shell {
    shell
        .try_mapped(|p| Some(*p), |c| c.try_into().ok(), |s| s.try_into().ok())
        .unwrap()
}

/// The ids defined by `data`, after checking that each is defined once and that every reference
/// resolves.
fn assert_references(data: &DataSection) -> HashSet<u64> {
    fn references(parameter: &Parameter, found: &mut HashSet<u64>) {
        match parameter {
            Parameter::Ref(Name::Entity(id)) => {
                found.insert(*id);
            }
            Parameter::List(list) => list.iter().for_each(|p| references(p, found)),
            Parameter::Typed { parameter, .. } => references(parameter, found),
            _ => {}
        }
    }
    let (mut ids, mut used) = (HashSet::new(), HashSet::new());
    for entity in &data.entities {
        let id = match entity {
            EntityInstance::Simple { id, record } => {
                references(&record.parameter, &mut used);
                id
            }
            EntityInstance::Complex { id, subsuper } => {
                let records = subsuper.0.iter();
                records.for_each(|record| references(&record.parameter, &mut used));
                id
            }
        };
        assert!(ids.insert(*id), "#{id} is defined twice");
    }
    let undefined: Vec<_> = used.difference(&ids).collect();
    assert!(undefined.is_empty(), "undefined {undefined:?}");
    ids
}

fn distance(surface: &Surface, point: Point3) -> f64 {
    let (u, v) = surface.search_nearest_parameter(point, None, 100).unwrap();
    surface.subs(u, v).distance(point)
}

fn points(curve: &impl BoundedCurve<Point = Point3>) -> Vec<Point3> {
    let (a, b) = curve.range_tuple();
    (0..=64)
        .map(|i| curve.subs(a + (b - a) * i as f64 / 64.))
        .collect()
}

/// Largest distance of `curve` from the wall of the hole.
fn off_wall(curve: &impl BoundedCurve<Point = Point3>) -> f64 {
    let distance = |p: Point3| ((p.x - 0.5).hypot(p.y - 0.5) - 0.25).abs();
    points(curve).into_iter().map(distance).fold(0., f64::max)
}

/// Checks a read punched cube against the original, with edges on their faces within `tol`.
fn assert_punched_cube(original: &CompressedSolid, read: &ReadShell, tol: f64) {
    let (original, read) = (&original.boundaries[0], &modeling(read));
    let (v, e, f) = (read.vertices.len(), read.edges.len(), read.faces.len());
    assert_eq!((v, e, f), (16, 24, 10));
    for (a, b) in original.vertices.iter().zip(&read.vertices) {
        assert!(read.vertices.iter().any(|p| p.distance(*a) < 1e-12));
        assert!(original.vertices.iter().any(|p| p.distance(*b) < 1e-12));
    }
    let loops: usize = read.faces.iter().map(|face| face.boundaries.len()).sum();
    // V - E + F - (loops - F) = 2 - 2g
    assert_eq!(v + 2 * f, e + loops, "genus 1");

    for face in &read.faces {
        for index in face.boundaries.iter().flatten() {
            let edge = &read.edges[index.index];
            assert!(edge.curve.front().distance(read.vertices[edge.vertices.0]) < tol);
            assert!(edge.curve.back().distance(read.vertices[edge.vertices.1]) < tol);
            for point in points(&edge.curve) {
                let distance = distance(&face.surface, point);
                assert!(distance < tol, "an edge is {distance:e} off its face");
            }
        }
    }
    let solid = Solid::extract(compress::CompressedSolid {
        boundaries: vec![read.clone()],
    })
    .unwrap();
    let chord = 1e-4;
    let mut mesh = solid.robust_triangulation(chord).to_polygon();
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    assert_eq!(mesh.shell_condition(), ShellCondition::Closed);
    let error = (mesh.volume() - (1. - PI / 16.)).abs();
    assert!(error < PI / 2. * (chord + tol), "volume off by {error:e}");
}

#[test]
fn both_surfaces_are_written_at_the_ids_that_refer_to_them() {
    let plane = Surface::Plane(Plane::xy());
    let spline = |n: usize| {
        let row =
            |i: usize| (0..=n).map(move |j| Point3::new(i as f64, j as f64, 0.1 * (j * j) as f64));
        let knots = (KnotVec::bezier_knot(1), KnotVec::bezier_knot(n));
        let controls = (0..2).map(|i| row(i).collect()).collect();
        BSplineSurface::new(knots, controls)
    };
    let nurbs = Surface::NurbsSurface(NurbsSurface::from(spline(2)));
    let spline = Surface::BSplineSurface(spline(4));
    let line = Line(Point3::origin(), Point3::new(0., 2., 0.));
    let wall = ExtrudedCurve::by_extrusion(Curve::Line(line), Vector3::unit_z());
    let surfaces = [plane, nurbs, spline, Surface::Extruded(wall)];
    let leaders = [Curve::Line(line), Curve::BSplineCurve(line.into())];
    let mut lengths = HashSet::new();
    for (s0, s1, leader) in itertools::iproduct!(&surfaces, &surfaces, &leaders) {
        let curve = IntersectionCurve::new(s0.clone(), s1.clone(), leader.clone());
        let text = StepDataDisplay::new(&curve, 7).to_string();
        let data = DataSection::from_str(&format!("DATA;\n{text}ENDSEC;")).unwrap();
        let ids = assert_references(&data);
        assert_eq!(ids, (7..7 + curve.step_length() as u64).collect());

        let Some(EntityInstance::Simple { record, .. }) = data.entities.first() else {
            panic!("{text}")
        };
        assert_eq!(record.name, "INTERSECTION_CURVE");
        let Parameter::List(parameters) = &record.parameter else {
            panic!("{record:?}")
        };
        let mut referred = HashSet::new();
        fn id(parameter: &Parameter) -> usize {
            match parameter {
                Parameter::Ref(Name::Entity(id)) => *id as usize,
                _ => panic!("{parameter:?}"),
            }
        }
        let Parameter::List(associated) = &parameters[2] else {
            panic!("{parameters:?}")
        };
        let [i0, i1] = [id(&associated[0]), id(&associated[1])];
        assert!(text.contains(&StepDataDisplay::new(leader, id(&parameters[1])).to_string()));
        assert!(text.contains(&StepDataDisplay::new(s0, i0).to_string()));
        assert!(text.contains(&StepDataDisplay::new(s1, i1).to_string()));
        assert_eq!(parameters[3], Parameter::Enumeration("CURVE_3D".into()));
        referred.extend([id(&parameters[1]), i0, i1]);
        assert_eq!(referred.len(), 3);
        lengths.insert(s0.step_length());
    }
    assert!(lengths.len() > 2, "surfaces of different lengths");
}

#[test]
fn a_boolean_result_reads_back_on_its_surfaces() {
    let original = punched_cube();
    let text = to_step(&original);
    let exchange = ruststep::parser::parse(&text).unwrap();
    assert_references(&exchange.data[0]);
    assert_eq!(text.matches("INTERSECTION_CURVE").count(), 8);

    let mut guided = 0;
    for edge in &original.boundaries[0].edges {
        if let Curve::IntersectionCurve(curve) = &edge.curve {
            assert!(off_wall(curve.leader()) > 2e-3, "the leader is not exact");
            guided += 1;
        }
    }
    assert_eq!(guided, 8);

    let table = Table::from_step(&text).unwrap();
    assert!(table.errors.is_empty());
    let (shell, skipped) = read(&table);
    assert!(skipped.is_empty(), "{skipped:?}");
    assert_punched_cube(&original, &shell, 1e-7);
    let hole = shell.edges.iter().filter(|edge| {
        matches!(edge.curve, step_geometry::Curve3D::BSplineCurve(_))
            && off_wall(&edge.curve) < 1e-7
    });
    assert_eq!(hole.count(), 8);
    // Without fitted edges, the ordinary tessellation closes too.
    let mut mesh = shell.triangulation(0.001).to_polygon();
    mesh.put_together_same_attrs(TOLERANCE);
    assert_eq!(mesh.shell_condition(), ShellCondition::Closed);

    let budget = truck_stepio::r#in::repair::RepairBudget {
        vertex: 0.,
        edge: 0.,
    };
    let solid = table.manifold_solid_brep.values().next().unwrap();
    let (repaired, changes) = table.to_repaired_solid(solid, budget).unwrap();
    assert!(changes.is_empty(), "{changes:?}");
    assert_eq!(repaired.boundaries[0], shell);
}

#[test]
fn a_prepared_boolean_result_reads_back_within_twice_its_tolerance() {
    let original = punched_cube();
    for tol in [1e-3, 5e-5, 1e-6] {
        let text = to_step(&prepare_for_step(&original, tol).unwrap());
        assert!(!text.contains("INTERSECTION_CURVE"));
        let (shell, skipped) = read(&Table::from_step(&text).unwrap());
        assert!(skipped.is_empty(), "{skipped:?}");
        assert_punched_cube(&original, &shell, 2. * tol);
        for edge in &shell.edges {
            if let step_geometry::Curve3D::BSplineCurve(_) = edge.curve {
                assert!(off_wall(&edge.curve) <= tol);
            }
        }
    }
}

#[test]
fn accurate_intersection_curves_are_kept_as_written() {
    for step in [
        CUBE,
        include_str!("../../resources/step/occt-cone.step"),
        include_str!("../../resources/step/occt-cylinder.step"),
    ] {
        let surface = read(&Table::from_step(step).unwrap());
        let renamed = step.replace("= SURFACE_CURVE(", "= INTERSECTION_CURVE(");
        assert_ne!(renamed, step);
        let intersection = read(&Table::from_step(&renamed).unwrap());
        assert!(intersection.1.is_empty(), "{:?}", intersection.1);
        assert_eq!(surface, intersection);
    }
}

#[test]
fn a_wider_edge_tolerance_keeps_the_written_curve() {
    let mut table = Table::from_step(&to_step(&punched_cube())).unwrap();
    table.edge_tolerance = Some(3e-3);
    let (shell, skipped) = read(&table);
    assert!(skipped.is_empty(), "{skipped:?}");
    let written = shell.edges.iter().filter(|edge| match &edge.curve {
        step_geometry::Curve3D::BSplineCurve(curve) => curve.control_points().len() == 3,
        _ => false,
    });
    assert_eq!(written.count(), 8);
}

#[test]
fn a_swept_intersection_curve_follows_its_surfaces() {
    let solid = punched_cube();
    let mut curves = solid.boundaries[0].edges.iter().map(|edge| &edge.curve);
    let curve = curves.find(|curve| matches!(curve, Curve::IntersectionCurve(_)));
    let swept = ExtrudedCurve::by_extrusion(curve.unwrap().clone(), Vector3::new(0., 0., 2.));
    let text = StepDataDisplay::new(Surface::Extruded(swept), 1).to_string();
    let data = DataSection::from_str(&format!("DATA;\n{text}ENDSEC;")).unwrap();
    assert_references(&data);
    let table = Table::from_data_section(&data);
    let surface = EntityTable::<SurfaceAnyHolder>::get_owned(&table, 1).unwrap();
    let surface = step_geometry::Surface::try_from(&surface).unwrap();
    let (a, b) = surface.try_range_tuple().0.unwrap();
    for i in 0..=32 {
        let p = surface.subs(a + (b - a) * i as f64 / 32., 0.7);
        assert!(((p.x - 0.5).hypot(p.y - 0.5) - 0.25).abs() < 1e-7);
    }
}

/// An edge from the origin to `(0, 2, 0)` on the intersection of `s0` and `s1`, whose 3D curve
/// bulges by `bulge` between them.
fn read_edge(s0: &Surface, s1: &Surface, bulge: f64) -> std::result::Result<Curve, String> {
    let points = [0., 2. * bulge, 0.].into_iter().enumerate();
    let points = points.map(|(i, x)| Point3::new(x, i as f64, 0.)).collect();
    let guide = Curve::BSplineCurve(BSplineCurve::new(KnotVec::bezier_knot(2), points));
    let curve = IntersectionCurve::new(s0.clone(), s1.clone(), guide);
    let text = format!(
        "DATA;
#1 = EDGE_CURVE('', #2, #4, #10, .T.);
#2 = VERTEX_POINT('', #3);
#3 = CARTESIAN_POINT('', (0.0, 0.0, 0.0));
#4 = VERTEX_POINT('', #5);
#5 = CARTESIAN_POINT('', (0.0, 2.0, 0.0));
{}ENDSEC;",
        StepDataDisplay::new(curve, 10)
    );
    let table = Table::from_data_section(&DataSection::from_str(&text).unwrap());
    let edge = EntityTable::<EdgeCurveHolder>::get_owned(&table, 1).unwrap();
    let curve = edge.parse_curve3d().map_err(|e| e.to_string())?;
    Curve::try_from(&curve).map_err(|e| e.to_string())
}

#[test]
fn an_inexact_guide_needs_surfaces_that_cross_at_the_vertices() {
    let plane = |normal: Vector3, z: f64| {
        let (origin, u) = (Point3::new(0., 0., z), Vector3::unit_y());
        Surface::Plane(Plane::new(origin, origin + u, origin + normal.cross(u)))
    };
    let (x, z) = (Vector3::unit_x(), Vector3::unit_z());
    let (floor, wall) = (plane(z, 0.), plane(x, 0.));
    // A cylinder that touches the floor along the edge.
    let bottom = Matrix4::from_cols(
        x.extend(0.),
        z.extend(0.),
        (-Vector3::unit_y()).extend(0.),
        Point3::new(0., 0., 1.).to_homogeneous(),
    );
    let circle = TrimmedCurve::new(UnitCircle::new(), (PI, 2. * PI));
    let circle = Curve::Conic(Processor::with_transform(circle, bottom));
    let cylinder = ExtrudedCurve::by_extrusion(circle, 2. * Vector3::unit_y());
    let cylinder = Surface::Extruded(cylinder);

    for (s0, s1, bulge) in [
        (&floor, &wall, 0.),
        (&floor, &wall, 0.1),
        (&wall, &floor, -0.1),
        (&wall, &cylinder, 0.1),
        // An exact curve needs no crossing.
        (&floor, &cylinder, 0.),
        (&cylinder, &floor, 0.),
    ] {
        let curve = read_edge(s0, s1, bulge).unwrap();
        assert!(points(&curve).iter().all(|p| p.x.hypot(p.z) < 1e-8));
        assert!(curve.front().near(&Point3::origin()));
        assert!(curve.back().near(&Point3::new(0., 2., 0.)));
    }
    for (s0, s1, bulge, reason) in [
        (&floor, &cylinder, 0.1, "do not cross transversally"),
        (&floor, &plane(z, 0.1), 0., "do not cross transversally"),
        (&wall, &plane(z, 0.01), 0., "do not meet at the vertices"),
    ] {
        let error = read_edge(s0, s1, bulge).unwrap_err();
        assert!(error.contains(reason), "{error}");
    }
}

/// The cube with its first edge on an `INTERSECTION_CURVE` of the given parameters.
fn cube_with(parameters: &str) -> Table {
    let original = "#26 = SURFACE_CURVE('',#27,(#31,#43),.PCURVE_S1.);";
    let step = CUBE.replace(
        original,
        &format!("#26 = INTERSECTION_CURVE({parameters});"),
    );
    assert_ne!(step, CUBE);
    Table::from_step(&step).unwrap()
}

fn counts(shell: &ReadShell) -> (usize, usize, usize) {
    (shell.vertices.len(), shell.edges.len(), shell.faces.len())
}

#[test]
fn malformed_intersection_curves_are_reported() {
    let (shell, skipped) = read(&cube_with("'',#27,(#31,#43),.PCURVE_S1."));
    assert_eq!((counts(&shell), skipped.len()), ((8, 12, 6), 0));

    for (parameters, unreadable, reason) in [
        ("'',#27,(#31),.PCURVE_S1.", true, "requires two surfaces"),
        (
            "'',#27,(#31,#43,#31),.CURVE_3D.",
            true,
            "requires two surfaces",
        ),
        ("'',#27,(#31,#43)", true, "could not be read"),
        (
            "'',#27,(#31,#9999),.CURVE_3D.",
            false,
            "#9999 could not be resolved",
        ),
        (
            "'',#9999,(#31,#43),.CURVE_3D.",
            false,
            "#9999 could not be resolved",
        ),
        ("'',#26,(#31,#43),.CURVE_3D.", false, "#26 refers to itself"),
    ] {
        let table = cube_with(parameters);
        assert_eq!(!table.errors.is_empty(), unreadable, "{parameters}");
        let (shell, skipped) = read(&table);
        assert_eq!(counts(&shell), (8, 11, 4), "{parameters}");
        assert_eq!(skipped.len(), 3, "{skipped:?}");
        assert!(skipped[0].starts_with("#21 EDGE_CURVE"), "{skipped:?}");
        assert!(skipped[0].contains(reason), "{skipped:?}");
    }
}

#[test]
fn curves_and_surfaces_inside_themselves_are_reported() {
    let sweep = "#32 = SURFACE_OF_LINEAR_EXTRUSION('',#26,#900);
#900 = VECTOR('',#901,1.);
#901 = DIRECTION('',(0.,0.,1.));";
    for name in ["SURFACE_CURVE", "INTERSECTION_CURVE"] {
        let curve = format!("#26 = {name}('',#26,");
        let itself = CUBE.replace("#26 = SURFACE_CURVE('',#27,", &curve);
        let curve = format!("#26 = {name}('',#27,");
        let swept = CUBE
            .replace("#26 = SURFACE_CURVE('',#27,", &curve)
            .replace("#32 = PLANE('',#33);", sweep);
        for step in [itself, swept] {
            assert_ne!(step, CUBE);
            let (shell, skipped) = read(&Table::from_step(&step).unwrap());
            assert!(shell.faces.len() < 6);
            assert!(skipped[0].contains("refers to itself"), "{skipped:?}");
        }
    }
}

#[test]
fn an_unsupported_surface_keeps_only_the_edges_that_can_be_checked() {
    let cube = CUBE.replace("= SURFACE_CURVE(", "= INTERSECTION_CURVE(");
    // #32 and #44 are the surfaces of the two faces at the first edge.
    let offset = |ids: &[u32], step: &str| {
        ids.iter().fold(step.to_string(), |step, id| {
            let (from, to) = (format!("#{id} = PLANE("), format!("#{id} = OFFSET_PLANE("));
            assert!(step.contains(&from), "{from}");
            step.replace(&from, &to)
        })
    };
    let (shell, skipped) = read(&Table::from_step(&offset(&[32], &cube)).unwrap());
    assert_eq!(counts(&shell), (8, 12, 5));
    assert!(
        skipped.len() == 1 && skipped[0].contains("OFFSET_PLANE"),
        "{skipped:?}"
    );

    let (shell, skipped) = read(&Table::from_step(&offset(&[32, 44], &cube)).unwrap());
    assert_eq!(counts(&shell), (8, 11, 4));
    assert!(skipped[0].starts_with("#21 EDGE_CURVE"), "{skipped:?}");
    assert!(skipped[0].contains("OFFSET_PLANE"), "{skipped:?}");

    // An inexact guide cannot be replaced with only one surface left.
    let step = to_step(&punched_cube());
    let (_, curve) = step.split_once("INTERSECTION_CURVE('', #").unwrap();
    let surface = curve
        .split(['(', ','])
        .nth(2)
        .unwrap()
        .trim_start_matches('#');
    let (shell, skipped) =
        read(&Table::from_step(&offset(&[surface.parse().unwrap()], &step)).unwrap());
    assert_eq!(counts(&shell), (16, 23, 8));
    assert!(
        skipped[0].contains("misses its only readable surface"),
        "{skipped:?}"
    );
}
