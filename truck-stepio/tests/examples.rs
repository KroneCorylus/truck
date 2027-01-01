//! The command line examples convert complete shapes, and fail on any other instead of writing
//! what is left.

#[allow(dead_code)]
#[path = "../examples/shape-to-step.rs"]
mod shape_to_step;
#[allow(dead_code)]
#[path = "../examples/step-to-mesh.rs"]
mod step_to_mesh;

use clap::Parser;
use std::{f64::consts::PI, fs, path::PathBuf};
use truck_meshalgo::prelude::*;
use truck_modeling::{
    builder, CompressedShell, CompressedSolid, Curve, Face, Plane, Rad, Shell, Solid, Surface,
};
use truck_stepio::out::{StepDesign, StepDisplay, StepModel};

const RESOURCES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../resources");

/// A path for the output of one test, without a file.
fn output(name: &str) -> String {
    let directory = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("examples");
    fs::create_dir_all(&directory).unwrap();
    let path = directory.join(name);
    let _ = fs::remove_file(&path);
    path.into_os_string().into_string().unwrap()
}

fn files(directory: &str, extension: &str) -> Vec<(String, String)> {
    let entries = fs::read_dir(format!("{RESOURCES}/{directory}")).unwrap();
    let paths = entries.map(|entry| entry.unwrap().path());
    let mut files: Vec<_> = paths
        .filter(|path| path.extension().is_some_and(|e| e == extension))
        .map(|path| {
            let name = path.file_stem().unwrap().to_str().unwrap().to_string();
            (name, path.into_os_string().into_string().unwrap())
        })
        .collect();
    files.sort();
    files
}

fn to_step(shape: &str, step: &str, options: &[&str]) -> Result<(), String> {
    let args = ["shape-to-step", shape, step];
    let args = shape_to_step::Args::parse_from(args.iter().chain(options));
    shape_to_step::run(args).map_err(|e| e.to_string())
}

fn to_mesh(step: &str, mesh: &str) -> Result<(), String> {
    let args = step_to_mesh::Args::parse_from(["step-to-mesh", step, mesh]);
    step_to_mesh::run(args).map_err(|e| e.to_string())
}

fn mesh(path: &str) -> PolygonMesh { obj::read(fs::File::open(path).unwrap()).unwrap() }

/// Writes the shape without preparing it.
fn write_step<'a, T>(shape: &'a T, name: &str) -> String
where StepModel<'a, Point3, Curve, Surface>: From<&'a T> {
    let design = StepDesign::from_model(StepModel::from(shape));
    let text = StepDisplay::new(Default::default(), design).to_string();
    let step = output(name);
    fs::write(&step, text).unwrap();
    step
}

/// A cube, a cylinder and a torus, all of size 1.
fn solids() -> [Solid; 3] {
    let origin = Point3::origin();
    let circle = |from: Point3, center, axis| {
        builder::rsweep(&builder::vertex(from), center, axis, Rad(7.), 3)
    };
    let edge = builder::tsweep(&builder::vertex(origin), Vector3::unit_x());
    let square = builder::tsweep(&edge, Vector3::unit_y());
    let rim = circle(Point3::new(0.5, 0., 0.), origin, Vector3::unit_z());
    let disk = builder::try_attach_plane(&[rim]).unwrap();
    let center = Point3::new(0.375, 0., 0.);
    let tube = circle(Point3::new(0.5, 0., 0.), center, Vector3::unit_y());
    let torus = builder::rsweep(&tube, origin, Vector3::unit_z(), Rad(7.), 3);
    [
        builder::tsweep(&square, Vector3::unit_z()),
        builder::tsweep(&disk, Vector3::unit_z()),
        Solid::new(vec![torus]),
    ]
}

/// Planar faces, each bounded by one polygon.
fn planar_shell(polygons: &[[(f64, f64); 4]]) -> CompressedShell {
    let faces = polygons.iter().map(|polygon| {
        let vertices = polygon.map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
        let edges = (0..4).map(|i| builder::line(&vertices[i], &vertices[(i + 1) % 4]));
        let plane = Plane::new(
            Point3::origin(),
            Point3::new(1., 0., 0.),
            Point3::new(0., 1., 0.),
        );
        Face::new_unchecked(vec![edges.collect()], plane.into())
    });
    faces.collect::<Shell>().compress()
}

#[test]
fn every_shape_and_step_file_becomes_a_closed_mesh() {
    let shapes = files("shape", "json");
    let steps = files("step", "step");
    assert_eq!((shapes.len(), steps.len()), (10, 10));
    let written = shapes.into_iter().map(|(name, shape)| {
        let step = output(&format!("{name}.stp"));
        to_step(&shape, &step, &[]).unwrap_or_else(|e| panic!("{name}: {e}"));
        (name, step)
    });
    let mut written: Vec<_> = written.collect();
    let punched = fs::read_to_string(format!("{RESOURCES}/shape/punched-cube-shapeops.json"));
    let punched: CompressedSolid = serde_json::from_str(&punched.unwrap()).unwrap();
    let raw = "punched-cube-shapeops-raw";
    written.push((raw.into(), write_step(&punched, &format!("{raw}.step"))));
    for (name, step) in written.iter().chain(&steps) {
        let obj = output(&format!("{name}.obj"));
        to_mesh(step, &obj).unwrap_or_else(|e| panic!("{name}: {e}"));
        let mesh = mesh(&obj);
        assert_eq!(mesh.shell_condition(), ShellCondition::Closed, "{name}");
        let volume = mesh.volume();
        assert!(volume > 0., "{name}: {volume}");
        if name.starts_with("punched-cube-shapeops") {
            let expected = 1. - PI / 16.;
            assert!((volume - expected).abs() < 3e-3, "{volume}");
        }
    }
}

#[test]
fn an_unconvertible_part_fails_without_a_mesh() {
    let cube = fs::read_to_string(format!("{RESOURCES}/step/occt-cube.step")).unwrap();
    for (name, from, to, reason) in [
        (
            "surface",
            "#32 = PLANE(",
            "#32 = HOGE_SURFACE(",
            "#32 is HOGE_SURFACE",
        ),
        (
            "vertex",
            "#22 = VERTEX_POINT(",
            "#22 = HOGE_POINT(",
            "#22 is HOGE_POINT",
        ),
        (
            "nothing",
            "#15 = MANIFOLD_SOLID_BREP(",
            "#15 = HOGE(",
            "Unknown Shape",
        ),
    ] {
        assert!(cube.contains(from), "{from}");
        let step = output(&format!("unconvertible-{name}.step"));
        fs::write(&step, cube.replace(from, to)).unwrap();
        let obj = output(&format!("unconvertible-{name}.obj"));
        let error = to_mesh(&step, &obj).unwrap_err();
        assert!(error.contains(reason), "{error}");
        assert!(!fs::exists(&obj).unwrap());
    }
}

#[test]
fn faces_without_a_mesh_fail() {
    const SQUARE: [(f64, f64); 4] = [(0., 0.), (1e3, 0.), (1e3, 1e3), (0., 1e3)];
    const CROSSING: [(f64, f64); 4] = [(0., 0.), (1e3, 0.), (0., 1e3), (1e3, 1e3)];
    for (name, polygons, expected) in [
        ("none", &[CROSSING][..], "1 of 1 faces cannot be meshed"),
        ("some", &[SQUARE, CROSSING], "1 of 2 faces cannot be meshed"),
    ] {
        let step = write_step(&planar_shell(polygons), &format!("unmeshable-{name}.step"));
        for extension in ["obj", "vtu"] {
            let file = output(&format!("unmeshable-{name}.{extension}"));
            assert_eq!(to_mesh(&step, &file).unwrap_err(), expected);
            assert!(!fs::exists(&file).unwrap());
        }
    }
    let step = write_step(&planar_shell(&[SQUARE]), "meshable.step");
    let obj = output("meshable.obj");
    to_mesh(&step, &obj).unwrap();
    assert_eq!(mesh(&obj).faces().len(), 2);
}

#[test]
fn small_shapes_keep_their_faces() {
    // The volume and the area. The second error is that of a radius within the tolerance.
    let expected = [
        (1., 6., "too small"),
        (PI / 4., 1.5 * PI, "3 of 5 faces cannot be meshed"),
        (PI * PI * 3. / 256., PI * PI * 3. / 16., "too small"),
    ];
    for (i, (solid, (volume, area, reason))) in solids().iter().zip(expected).enumerate() {
        let step = |size: f64| {
            let solid = builder::transformed(solid, Matrix4::from_scale(size));
            let name = format!("small-{i}-{size:e}");
            let shell = solid.boundaries()[0].compress();
            let step = write_step(&shell, &format!("{name}.step"));
            (step, output(&format!("{name}.obj")))
        };
        for size in [1., 1e-2, 1e-4, 1e-5] {
            let (step, obj) = step(size);
            to_mesh(&step, &obj).unwrap();
            let mesh = mesh(&obj);
            assert_eq!(mesh.shell_condition(), ShellCondition::Closed, "{step}");
            // The shapes are at most twice as long as `size`.
            let tolerance = f64::max(2e-3, TOLERANCE / size);
            let meshed = mesh.volume() / size.powi(3);
            assert!(meshed > 0., "{step}: {meshed}");
            assert!(
                (meshed - volume).abs() < area * tolerance,
                "{step}: {meshed}"
            );
        }
        let (step, obj) = step(1e-7);
        let error = to_mesh(&step, &obj).unwrap_err();
        assert!(error.contains(reason), "{error}");
        assert!(!fs::exists(&obj).unwrap());
    }
}

#[test]
fn an_open_shell_is_a_complete_shape() {
    let vertex = builder::vertex(Point3::new(1., 0., 0.));
    let line = builder::tsweep(&vertex, 2. * Vector3::unit_z());
    let tube = builder::rsweep(&line, Point3::origin(), Vector3::unit_z(), Rad(7.), 3);
    let (step, obj) = (
        write_step(&tube.compress(), "tube.step"),
        output("tube.obj"),
    );
    to_mesh(&step, &obj).unwrap();
    let mesh = mesh(&obj);
    assert_eq!(mesh.shell_condition(), ShellCondition::Oriented);
    assert_eq!(mesh.extract_boundaries().len(), 2);
}

fn to_edges(step: &str, mesh: &str) -> Result<(), String> {
    let args = step_to_mesh::Args::parse_from(["step-to-mesh", "--only-edge", step, mesh]);
    step_to_mesh::run(args).map_err(|e| e.to_string())
}

#[test]
fn a_component_without_a_place_fails_without_a_mesh() {
    const AXIS: &str = "#13 = DIRECTION('',(0.,0.,1.));";
    const POINT: &str = "#16 = CARTESIAN_POINT('',(0.,-1.9073486328E-06,8.000000953674));";
    const MOTION: &str = "#236 = ITEM_DEFINED_TRANSFORMATION('','',#11,#15);";
    let degenerate = "a placement has a zero or parallel direction, or is not finite";
    let assembly = fs::read_to_string(format!("{RESOURCES}/step/occt-assy.step")).unwrap();
    for (name, from, to, reason) in [
        ("none", AXIS, AXIS, ""),
        ("origin", AXIS, "#13 = DIRECTION('',(0.,0.,0.));", degenerate),
        // Parallel to the reference direction.
        ("parallel", AXIS, "#13 = DIRECTION('',(1.,0.,0.));", degenerate),
        ("target", "#17 = DIRECTION('',(0.,0.,1.));", "#17 = DIRECTION('',(0.,0.,0.));", degenerate),
        ("infinite", POINT, "#16 = CARTESIAN_POINT('',(0.,1.E400,8.));", degenerate),
        (
            "plane",
            MOTION,
            "#236 = ITEM_DEFINED_TRANSFORMATION('','',#11,#999);\n#999 = AXIS2_PLACEMENT_2D('',#16,$);",
            "not a 3D axis placement",
        ),
        ("missing", "#234 = CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(", "#234 = HOGE(", "places the component"),
    ] {
        assert!(assembly.contains(from), "{from}");
        let step = output(&format!("placement-{name}.step"));
        fs::write(&step, assembly.replace(from, to)).unwrap();
        let [obj, vtu, edges] = ["obj", "vtu", "edges.vtu"]
            .map(|extension| output(&format!("placement-{name}.{extension}")));
        let results = [(to_mesh(&step, &obj), obj), (to_mesh(&step, &vtu), vtu), (to_edges(&step, &edges), edges)];
        for (result, file) in results {
            match reason.is_empty() {
                true => assert_eq!(result, Ok(()), "{file}"),
                false => assert!(result.unwrap_err().contains(reason), "{file}"),
            }
            assert_eq!(fs::exists(&file).unwrap(), reason.is_empty(), "{file}");
        }
    }
}

#[test]
fn write_errors_are_reported() {
    let cube = format!("{RESOURCES}/step/occt-cube.step");
    let shape = format!("{RESOURCES}/shape/cube.json");
    let missing_directory = output("missing-directory") + "/cube";
    let full = output("full");
    #[cfg(target_os = "linux")]
    for extension in ["obj", "vtu", "stp"] {
        let link = output(&format!("full.{extension}"));
        std::os::unix::fs::symlink("/dev/full", link).unwrap();
    }
    let targets = match cfg!(target_os = "linux") {
        true => vec![missing_directory, full],
        false => vec![missing_directory],
    };
    for target in targets {
        to_mesh(&cube, &format!("{target}.obj")).unwrap_err();
        to_mesh(&cube, &format!("{target}.vtu")).unwrap_err();
        to_edges(&cube, &format!("{target}.vtu")).unwrap_err();
        to_step(&shape, &format!("{target}.stp"), &[]).unwrap_err();
    }
}

#[test]
fn a_shape_that_cannot_be_prepared_is_not_written() {
    let shape = format!("{RESOURCES}/shape/punched-cube-shapeops.json");
    let step = output("unprepared.stp");
    let error = to_step(&shape, &step, &["--tolerance", "0"]).unwrap_err();
    assert!(error.contains("cannot be fitted"), "{error}");
    assert!(!fs::exists(&step).unwrap());
}
