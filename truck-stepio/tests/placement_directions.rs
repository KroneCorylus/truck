//! The ratios of a `DIRECTION` only point. Their length has no effect on placements and sweeps.

use std::{collections::HashMap, f64::consts::PI};
use truck_meshalgo::prelude::*;
use truck_modeling::{Line as TruckLine, Matrix3, Matrix4, Plane as TruckPlane};
use truck_stepio::r#in::{
    convert::{ProductShape, StepAssembly},
    ruststep::{ast::DataSection, tables::EntityTable},
    *,
};

const STEP: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../resources/step/");

fn file(name: &str) -> String { std::fs::read_to_string(format!("{STEP}{name}.step")).unwrap() }

fn table(data: &str) -> Table {
    Table::from_data_section(
        &format!("DATA;{data}ENDSEC;")
            .parse::<DataSection>()
            .unwrap(),
    )
}

fn owned<H: ruststep::tables::Holder<Table = Table>>(data: &str) -> H::Owned
where Table: EntityTable<H> {
    EntityTable::<H>::get_owned(&table(data), 1).unwrap()
}

/// A list of reals in STEP.
fn list(numbers: impl IntoIterator<Item = f64>) -> String {
    let numbers: Vec<_> = numbers.into_iter().map(|x| format!("{x:.17E}")).collect();
    format!("({})", numbers.join(","))
}

/// Gives the directions of the file other lengths, and turns the reference direction of each
/// placement towards its axis.
fn rescale(text: &str) -> String {
    const LENGTHS: [f64; 7] = [2., 0.3, 1e-9, 1e9, 7., 1e-200, 1e200];
    let text = text.replace(['\n', '\r'], "");
    let entities = || {
        text.split(';').filter_map(|record| {
            let (id, entity) = record.split_once('=')?;
            Some((id.trim(), entity.trim()))
        })
    };
    let directions: HashMap<_, _> = entities()
        .filter(|(_, entity)| entity.starts_with("DIRECTION"))
        .map(|(id, entity)| {
            let ratios = entity.rsplit('(').next().unwrap().replace([')', ' '], "");
            let ratios = ratios.split(',').map(|ratio| ratio.parse().unwrap());
            (id, ratios.collect::<Vec<f64>>())
        })
        .collect();
    let axes: HashMap<_, _> = entities()
        .filter(|(_, entity)| entity.starts_with("AXIS2_PLACEMENT_3D"))
        .filter_map(|(_, entity)| {
            let mut ids = entity
                .trim_end_matches([')', ' '])
                .rsplit(',')
                .map(str::trim);
            let reference = ids.next()?;
            Some((reference, directions.get(ids.next()?)?))
        })
        .collect();
    assert!(!directions.is_empty());
    let mut count = 0;
    let records = text.split(';').map(|record| {
        let id = record.split('=').next().unwrap().trim();
        let Some(mut ratios) = directions.get(id).cloned() else {
            return record.to_string();
        };
        if let Some(axis) = axes.get(id) {
            let turn = [0., 0.4, -3.][count % 3];
            ratios
                .iter_mut()
                .zip(*axis)
                .for_each(|(x, z)| *x += turn * z);
        }
        let length = LENGTHS[count % LENGTHS.len()];
        count += 1;
        format!(
            "{id} = DIRECTION('',{})",
            list(ratios.iter().map(|x| x * length))
        )
    });
    records.collect::<Vec<_>>().join(";\n")
}

fn read(name: &str, text: &str) -> StepAssembly {
    let table = Table::from_step(text).unwrap();
    assert!(table.errors.is_empty(), "{name}: {:?}", table.errors);
    let (assembly, skipped) = table.step_assy().unwrap();
    assert!(skipped.is_empty(), "{name}: {skipped:?}");
    assembly
}

/// Points of all curves and surfaces at the same parameters, and the largest coordinate.
fn points(assembly: &StepAssembly) -> Vec<Point3> {
    let mut points = Vec::new();
    for shape in assembly.all_nodes().flat_map(|node| node.shape()) {
        let shells = match shape {
            ProductShape::Solid(solid) => &solid.boundaries,
            ProductShape::Shells(shells) => shells,
            ProductShape::Matrix(matrix) => {
                points.extend([0, 1, 2, 3].map(|i| Point3::from_vec(matrix[i].truncate())));
                continue;
            }
        };
        for shell in shells {
            for edge in &shell.edges {
                let (a, b) = edge.curve.range_tuple();
                points.extend([0., 0.3, 0.8, 1.].map(|t| edge.curve.subs(a + (b - a) * t)));
            }
            for face in &shell.faces {
                let (u, v) = face.surface.try_range_tuple();
                let [u, v] = [u, v].map(|range| range.unwrap_or((-0.7, 1.9)));
                let at = |(a, b): (f64, f64), t: f64| a + (b - a) * t;
                for (s, t) in [(0.1, 0.2), (0.4, 0.9), (0.9, 0.5)] {
                    points.push(face.surface.subs(at(u, s), at(v, t)));
                }
            }
        }
    }
    for path in assembly
        .top_nodes()
        .flat_map(|top| assembly.maximal_paths_iter(top.index()))
    {
        for edge in path.edges() {
            let matrix = Matrix4::try_from(&edge.entity().matrix).unwrap();
            points.extend([0, 1, 2, 3].map(|i| Point3::from_vec(matrix[i].truncate())));
        }
    }
    points
}

#[test]
fn rescaled_directions_give_the_same_shapes() {
    for name in [
        "occt-assy",
        "occt-cone",
        "occt-cube",
        "occt-cylinder",
        "occt-sphere",
        "occt-torus",
        "abc-0000",
        "abc-0006",
        "abc-0008",
        "abc-0035",
    ] {
        let text = file(name);
        let expected = points(&read(name, &text));
        let rescaled = points(&read(name, &rescale(&text)));
        assert_eq!(expected.len(), rescaled.len(), "{name}");
        let size = expected
            .iter()
            .flat_map(|p| [p.x, p.y, p.z])
            .fold(1., |a: f64, b| a.max(b.abs()));
        for (i, (p, q)) in expected.iter().zip(&rescaled).enumerate() {
            let distance = p.distance(*q);
            assert!(distance < 1e-12 * size, "{name} {i}: {p:?} {q:?}");
        }
    }
}

#[test]
fn a_component_keeps_its_size() {
    let text = file("occt-assy");
    // The axes of both placements of the roof.
    for (from, to) in [
        (
            "#17 = DIRECTION('',(0.,0.,1.));",
            "#17 = DIRECTION('',(0.,0.,2.));",
        ),
        (
            "#13 = DIRECTION('',(0.,0.,1.));",
            "#13 = DIRECTION('',(0.,0.,0.5));",
        ),
    ] {
        assert!(text.contains(from));
        let [expected, stretched] = [text.clone(), text.replace(from, to)].map(|text| {
            let assembly = read("occt-assy", &text);
            let matrices = assembly
                .all_edges()
                .map(|edge| Matrix4::try_from(edge.matrix()).unwrap());
            matrices.collect::<Vec<_>>()
        });
        assert_eq!(expected, stretched, "{to}");
    }
}

#[test]
fn elementary_surfaces_follow_their_placement() {
    let (radius, minor, angle) = (3., 0.75, 0.4_f64);
    let unit = |v: Vector3| v.normalize();
    let axis = unit(Vector3::new(2., 3., 6.));
    let far = Vector3::new(3.1e6, -1.7e6, 5.2e6);
    for origin in [Vector3::zero(), far] {
        for (axis_length, reference_length) in [(1., 1.), (0.3, 2.), (1e5, 1e-5)] {
            for (reference, size) in [(Vector3::unit_x(), 1.), (Vector3::new(1., 4., 5.), 1e4)] {
                let (radius, minor) = (radius * size, minor * size);
                let x = unit(reference - axis * axis.dot(reference));
                let y = axis.cross(x);
                let ratios = |v: Vector3| list([v.x, v.y, v.z]);
                let place = format!(
                    "#2 = AXIS2_PLACEMENT_3D('', #3, #4, #5); #3 = CARTESIAN_POINT('', {});
#4 = DIRECTION('', {}); #5 = DIRECTION('', {});",
                    ratios(origin),
                    ratios(axis * axis_length),
                    ratios(reference * reference_length),
                );
                let record = |surface: &str| format!("#1 = {surface}; {place}");
                let plane: TruckPlane = (&owned::<PlaneHolder>(&record("PLANE('', #2)"))).into();
                let cylinder = record(&format!("CYLINDRICAL_SURFACE('', #2, {radius:?})"));
                let cylinder =
                    step_geometry::CylindricalSurface::from(&owned::<CylindricalSurfaceHolder>(
                        &cylinder,
                    ));
                let cone = record(&format!("CONICAL_SURFACE('', #2, {radius:?}, {angle:?})"));
                let cone =
                    step_geometry::ConicalSurface::from(&owned::<ConicalSurfaceHolder>(&cone));
                let sphere = record(&format!("SPHERICAL_SURFACE('', #2, {radius:?})"));
                let sphere = step_geometry::SphericalSurface::from(
                    &owned::<SphericalSurfaceHolder>(&sphere),
                );
                let torus = record(&format!("TOROIDAL_SURFACE('', #2, {radius:?}, {minor:?})"));
                let torus =
                    step_geometry::ToroidalSurface::from(&owned::<ToroidalSurfaceHolder>(&torus));

                for (u, v) in [(0., 0.), (0.4, 0.3), (2.5, -0.9), (5.9, 1.2)] {
                    let radial = x * f64::cos(u) + y * f64::sin(u);
                    let (sin, cos) = f64::sin_cos(v);
                    for (name, point, expected) in [
                        ("plane", plane.subs(u, v), x * u + y * v),
                        ("cylinder", cylinder.subs(u, v), radial * radius + axis * v),
                        (
                            "cone",
                            cone.subs(u, v),
                            radial * (radius + v * angle.tan()) + axis * v,
                        ),
                        (
                            "sphere",
                            sphere.subs(u, v),
                            (radial * cos + axis * sin) * radius,
                        ),
                        (
                            "torus",
                            torus.subs(u, v),
                            radial * (radius + minor * cos) + axis * (minor * sin),
                        ),
                    ] {
                        let error = point.to_vec().distance(origin + expected);
                        // The rounding of the largest coordinates.
                        let bound = 1e-15 * (10. * size + 3. * origin.magnitude());
                        assert!(
                            error < bound,
                            "{name} {axis_length} {reference_length} {origin:?}: {error:e}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn a_missing_reference_direction_has_a_default() {
    let (x, y, z) = (Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z());
    for (axis, [x, y, z]) in [
        ("$", [x, y, z]),
        ("#4", [x, -z, y]),
        ("#5", [y, z, x]),
        ("#6", [y, -z, -x]),
    ] {
        let data = format!(
            "#1 = AXIS2_PLACEMENT_3D('', #2, {axis}, $); #2 = CARTESIAN_POINT('', (1., 2., 3.));
#4 = DIRECTION('', (0., 5., 0.)); #5 = DIRECTION('', (5., 0., 0.)); #6 = DIRECTION('', (-5., 0., 0.));"
        );
        let frame = Matrix4::from(&owned::<Axis2Placement3dHolder>(&data));
        let [x, y, z] = [x, y, z].map(|axis| axis.extend(0.));
        assert_eq!(
            frame,
            Matrix4::from_cols(x, y, z, Vector4::new(1., 2., 3., 1.)),
            "{axis}"
        );
    }
}

#[test]
fn plane_placements_and_vectors_ignore_the_length() {
    for length in [1., 0.25, 40., 1e-200, 1e200] {
        let data = format!(
            "#1 = AXIS2_PLACEMENT_2D('', #2, #3); #2 = CARTESIAN_POINT('', (7., -2.));
#3 = DIRECTION('', {}); #4 = VECTOR('', #3, 2.5); #5 = CIRCLE('', #1, 3.);
#6 = LINE('', #2, #4);",
            list([0.6 * length, 0.8 * length]),
        );
        let table = table(&data);
        let frame =
            Matrix3::from(&EntityTable::<Axis2Placement2dHolder>::get_owned(&table, 1).unwrap());
        assert_near!(
            frame,
            Matrix3::new(0.6, 0.8, 0., -0.8, 0.6, 0., 7., -2., 1.)
        );
        let vector = EntityTable::<VectorHolder>::get_owned(&table, 4).unwrap();
        assert_near!(Vector2::from(&vector), Vector2::new(1.5, 2.));
        assert_near!(Vector3::from(&vector), Vector3::new(1.5, 2., 0.));
        let line = EntityTable::<LineHolder>::get_owned(&table, 6).unwrap();
        assert_near!(TruckLine::<Point2>::from(&line).1, Point2::new(8.5, 0.));
        let circle = EntityTable::<CircleHolder>::get_owned(&table, 5).unwrap();
        let circle = step_geometry::Ellipse::<Point2, Matrix3>::try_from(&circle).unwrap();
        assert_near!(circle.subs(0.), Point2::new(8.8, 0.4));
        assert_near!(circle.subs(PI / 2.), Point2::new(4.6, -0.2));
    }
}

#[test]
fn a_reference_direction_close_to_the_axis_keeps_right_angles() {
    let axis = Vector3::new(1., 2., 3.).normalize();
    let across = Vector3::new(3., 0., -1.).normalize();
    for angle in [1e-3, 1e-7, 1e-9, 1e-11] {
        let [z, x] = [axis, axis + across * angle].map(|v| list([v.x, v.y, v.z]));
        let data = format!(
            "#1 = AXIS2_PLACEMENT_3D('', #2, #3, #4); #2 = CARTESIAN_POINT('', (0., 0., 0.));
#3 = DIRECTION('', {z}); #4 = DIRECTION('', {x});"
        );
        let frame = Matrix4::from(&owned::<Axis2Placement3dHolder>(&data));
        let product = frame.transpose() * frame;
        for (i, j) in (0..4).flat_map(|i| (0..4).map(move |j| (i, j))) {
            let error = product[i][j] - if i == j { 1. } else { 0. };
            assert!(error.abs() < 2e-15, "{angle} {i} {j}: {error:e}");
        }
        // The digits of the reference direction limit where it points.
        let error = frame[0].truncate().distance(across);
        assert!(error < 1e-15 * (1. + 1. / angle), "{angle}: {error:e}");
    }
}

#[test]
fn the_largest_and_smallest_ratios_have_a_direction() {
    const TINY: f64 = 5e-324;
    for ratios in [
        [1.6e308; 3],
        [f64::MAX, -f64::MAX, 1e308],
        [TINY; 3],
        [3. * TINY, 0., -4. * TINY],
        [1e-310, 2e-310, 2e-310],
        [f64::MAX, TINY, 1.],
    ] {
        let exponent = if ratios[0] > 1. { -1000 } else { 1060 };
        let [x, y, z] = ratios.map(|r| r * 2_f64.powi(exponent / 2) * 2_f64.powi(exponent / 2));
        let data = format!("#1 = DIRECTION('', {});", list(ratios));
        let direction = owned::<DirectionHolder>(&data);
        let error = Vector3::from(&direction) - Vector3::new(x, y, z).normalize();
        assert!(error.magnitude() < 1e-15, "{ratios:?}: {error:?}");
        let error = Vector2::from(&direction) - Vector2::new(x, y).normalize();
        assert!(error.magnitude() < 1e-15, "{ratios:?}: {error:?}");

        let data = format!(
            "#1 = AXIS2_PLACEMENT_3D('', #2, #3, #4); #2 = CARTESIAN_POINT('', (0., 0., 0.));
#3 = DIRECTION('', {}); #4 = DIRECTION('', {});",
            list(ratios),
            list([-ratios[1], ratios[0], ratios[2]]),
        );
        let frame = owned::<Axis2Placement3dHolder>(&data).frame().unwrap();
        let error = frame.transpose() * frame - Matrix4::identity();
        let columns: [[f64; 4]; 4] = error.into();
        let largest = columns
            .concat()
            .into_iter()
            .fold(0., |max, x| f64::max(max, x.abs()));
        assert!(largest < 2e-15, "{ratios:?}: {largest:e}");
    }
}

const MALFORMED: [(&str, &str); 6] = [
    ("(0.,0.,0.)", "(1.,0.,0.)"),
    ("(0.,0.,1.)", "(0.,0.,0.)"),
    ("(0.,0.,1.)", "(0.,0.,-3.)"),
    // Parallel but for the rounding.
    ("(1.,2.,3.)", "(0.7,1.4,2.1)"),
    ("(0.,0.,1.E400)", "(1.,0.,0.)"),
    ("(0.,0.,1.)", "(1.E400,0.,0.)"),
];

#[test]
fn a_shape_without_a_frame_is_reported() {
    let oblique = ("(1.,2.,3.)", "(0.7,1.4,2.2)");
    for surface in [
        "PLANE('', #2)",
        "CYLINDRICAL_SURFACE('', #2, 3.)",
        "CONICAL_SURFACE('', #2, 3., 0.4)",
        "SPHERICAL_SURFACE('', #2, 3.)",
        "TOROIDAL_SURFACE('', #2, 3., 1.)",
        "SURFACE_OF_LINEAR_EXTRUSION('', #6, #7)",
    ] {
        let convert = |(axis, reference): (&str, &str), point: &str| {
            let surface = owned::<SurfaceAnyHolder>(&format!(
                "#1 = {surface}; #2 = AXIS2_PLACEMENT_3D('', #3, #4, #5);
#3 = CARTESIAN_POINT('', {point}); #4 = DIRECTION('', {axis}); #5 = DIRECTION('', {reference});
#6 = CIRCLE('', #2, 1.); #7 = VECTOR('', #8, 1.); #8 = DIRECTION('', (0.,0.,1.));"
            ));
            step_geometry::Surface::try_from(&surface).map_err(|e| e.to_string())
        };
        convert(oblique, "(1.,2.,3.)").unwrap();
        for malformed in MALFORMED {
            let error = convert(malformed, "(1.,2.,3.)").unwrap_err();
            assert!(
                error.contains("zero or parallel direction"),
                "{surface}: {error}"
            );
        }
        convert(oblique, "(1.,1.E400,3.)").unwrap_err();
    }
}

#[test]
fn a_sweep_or_curve_without_a_direction_is_reported() {
    let data = |record: &str, direction: &str| {
        format!(
            "#1 = {record}; #2 = CARTESIAN_POINT('', (1.,2.)); #3 = DIRECTION('', {direction});
#4 = VECTOR('', #3, 1.); #5 = LINE('', #6, #7); #6 = CARTESIAN_POINT('', (1.,0.,0.));
#7 = VECTOR('', #8, 1.); #8 = DIRECTION('', (0.,0.,1.)); #9 = AXIS1_PLACEMENT('', #6, #3);
#10 = AXIS2_PLACEMENT_2D('', #2, #3);"
        )
    };
    let zero = ["(0.,0.)", "(0.,0.,0.)", "(1.E400,0.)"];
    for record in [
        "SURFACE_OF_LINEAR_EXTRUSION('', #5, #4)",
        "SURFACE_OF_REVOLUTION('', #5, #9)",
    ] {
        let convert = |direction| {
            let surface = owned::<SurfaceAnyHolder>(&data(record, direction));
            step_geometry::Surface::try_from(&surface)
        };
        convert("(0.,3.)").unwrap();
        for direction in zero {
            convert(direction).unwrap_err();
        }
    }
    for record in [
        "LINE('', #2, #4)",
        "CIRCLE('', #10, 2.)",
        "ELLIPSE('', #10, 2., 1.)",
    ] {
        let convert = |direction| {
            let curve = owned::<CurveAnyHolder>(&data(record, direction));
            step_geometry::Curve2D::try_from(&curve)
        };
        convert("(0.,3.)").unwrap();
        for direction in zero {
            convert(direction).unwrap_err();
        }
    }
}

#[test]
fn faces_and_edges_without_a_frame_are_skipped() {
    for (name, entity) in [
        ("occt-cube", "PLANE("),
        ("occt-cylinder", "CYLINDRICAL_SURFACE("),
        ("occt-cone", "CONICAL_SURFACE("),
        ("occt-sphere", "SPHERICAL_SURFACE("),
        ("occt-torus", "TOROIDAL_SURFACE("),
        ("occt-cylinder", "CIRCLE("),
    ] {
        let text = file(name);
        let reference = |entity: &str, last: usize| {
            let record = text
                .split(';')
                .find(|record| record.contains(entity))
                .unwrap();
            let id = record.split('#').rev().nth(last).unwrap();
            format!("#{} = ", id.split([',', ')']).next().unwrap())
        };
        let placement = reference(&format!("= {entity}"), 0);
        let [axis, direction] = [1, 0].map(|last| reference(&placement, last));
        for (z, x) in MALFORMED {
            let mut text = text.clone();
            for (id, ratios) in [(&axis, z), (&direction, x)] {
                let start = text.find(&format!("\n{id}DIRECTION")).unwrap() + 1;
                let end = start + text[start..].find(';').unwrap();
                text.replace_range(start..end, &format!("{id}DIRECTION('',{ratios})"));
            }
            let (_, skipped) = Table::from_step(&text).unwrap().step_assy().unwrap();
            let (failed, beside): (Vec<_>, Vec<_>) = skipped
                .iter()
                .partition(|skipped| skipped.code() == "TRUCK_STEP_CONVERSION_FAILED");
            assert!(!failed.is_empty(), "{name} {entity} {z} {x}");
            for skipped in failed {
                assert!(
                    skipped.to_string().contains("zero or parallel"),
                    "{skipped}"
                );
            }
            for skipped in beside {
                assert_eq!(skipped.code(), "TRUCK_STEP_SKIPPED_DEPENDENCY", "{skipped}");
            }
        }
    }
}
