//! Cylinders and planes keep their placement in solids so large that rounding a unit axis tilts
//! it by more than the tolerance across a face.

use std::f64::consts::{PI, TAU};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_stepio::{
    out::*,
    r#in::{
        ruststep::{ast::DataSection, tables::EntityTable},
        step_geometry, CylindricalSurfaceHolder, Table,
    },
};
use truck_topology::compress::CompressedSolid;

type Modeled = CompressedSolid<Point3, Curve, Surface>;
type Read = CompressedSolid<Point3, step_geometry::Curve3D, step_geometry::Surface>;

fn arc(transform: Matrix4, range: (f64, f64)) -> Curve {
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), range),
        transform,
    ))
}

/// A pipe through `rims`, which map the unit circle, between two planes. The wall behind each
/// rim sweeps a circle.
fn pipe(rims: &[Matrix4], walls: &[(Matrix4, Vector3)]) -> Solid {
    let angles = [0.3, 0.3 + PI, 0.3 + TAU];
    let vertex = |rim: &Matrix4, t: f64| {
        builder::vertex(rim.transform_point(Point3::new(t.cos(), t.sin(), 0.0)))
    };
    let vertices: Vec<_> = rims
        .iter()
        .map(|rim| [vertex(rim, angles[0]), vertex(rim, angles[1])])
        .collect();
    let edge = |k: usize, i: usize| {
        let (ends, range) = (&vertices[k], (angles[i], angles[i + 1]));
        Edge::new(&ends[i], &ends[1 - i], arc(rims[k], range))
    };
    let edges: Vec<_> = (0..rims.len()).map(|k| [edge(k, 0), edge(k, 1)]).collect();
    let mut shell = Shell::new();
    for (k, (circle, sweep)) in walls.iter().enumerate() {
        let posts = [0, 1].map(|i| builder::line(&vertices[k][i], &vertices[k + 1][i]));
        for i in 0..2 {
            let boundary = [
                edges[k][i].clone(),
                posts[1 - i].clone(),
                edges[k + 1][i].inverse(),
                posts[i].inverse(),
            ];
            let circle = arc(*circle, (angles[i], angles[i + 1]));
            let surface = Surface::Extruded(ExtrudedCurve::by_extrusion(circle, *sweep));
            shell.push(Face::new(vec![boundary.into_iter().collect()], surface));
        }
    }
    let cap = |k: usize| -> Face {
        let rim: Wire = edges[k].iter().cloned().collect();
        builder::try_attach_plane([rim]).unwrap()
    };
    shell.push(cap(0).inverse());
    shell.push(cap(rims.len() - 1));
    Solid::new(vec![shell])
}

/// A cylinder on z = 0 below the plane `z = 8 * radius + slope * x`, joined with its reflection
/// in that plane if `mitred`. Returns its volume, too.
fn cut(radius: f64, slope: f64, mitred: bool) -> (Solid, f64) {
    let height = 8.0 * radius;
    let circle = Matrix4::from_scale(radius);
    let lift = Matrix4::from_translation(Vector3::unit_z() * height);
    let mut shear = Matrix4::identity();
    shear.x.z = slope;
    let sweep = Vector3::unit_z() * (height + radius * slope.abs());
    let mut rims = vec![circle, lift * shear * circle];
    let mut walls = vec![(circle, sweep)];
    if mitred {
        let normal = Vector3::new(-slope, 0.0, 1.0).normalize();
        let mut reflect = Matrix4::identity();
        for i in 0..3 {
            reflect[i] -= (normal * (2.0 * normal[i])).extend(0.0);
        }
        let mirror = lift * reflect * Matrix4::from_translation(Vector3::unit_z() * -height);
        rims.push(mirror * circle);
        walls.push((
            mirror * Matrix4::from_translation(sweep) * circle,
            -mirror.transform_vector(sweep),
        ));
    }
    let volume = PI * radius * radius * height * walls.len() as f64;
    (pipe(&rims, &walls), volume)
}

fn placements(distance: f64) -> [(&'static str, Matrix4); 3] {
    let turn = Matrix4::from_axis_angle(Vector3::new(1.0, 2.0, -0.7).normalize(), Rad(0.8));
    let shift = Vector3::new(31.0, -17.0, 52.0) * distance;
    [
        ("upright", Matrix4::identity()),
        ("turned", turn),
        ("moved", Matrix4::from_translation(shift) * turn),
    ]
}

fn to_step(solid: &Modeled) -> String {
    let design = StepDesign::from_model(StepModel::from(solid));
    StepDisplay::new(Default::default(), design).to_string()
}

fn read_whole(name: &str, step: &str) -> Read {
    let table = Table::from_step(step).unwrap();
    let solid = table.manifold_solid_brep.values().next().unwrap();
    let (read, skipped) = table.to_compressed_solid(solid).unwrap();
    assert!(skipped.is_empty(), "{name}: {skipped:?}");
    read
}

/// Measures the volume of a tessellation that has every face and is closed.
fn closed_volume(
    name: &str,
    mesh: CompressedSolid<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>,
) -> f64 {
    let shells = &mesh.boundaries;
    let mut faces = shells.iter().flat_map(|shell| &shell.faces);
    let lost = faces.position(|face| face.surface.is_none());
    assert_eq!(lost, None, "{name}: lost a face");
    let mut mesh = mesh.to_polygon();
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    assert_eq!(mesh.shell_condition(), ShellCondition::Closed, "{name}");
    mesh.volume()
}

/// Checks the shape of a solid that was read, apart from any tessellation, and models it.
fn modeled(name: &str, read: &Read, gap: f64) -> Modeled {
    for shell in &read.boundaries {
        for (i, face) in shell.faces.iter().enumerate() {
            for usage in face.boundaries.iter().flatten() {
                let curve = &shell.edges[usage.index].curve;
                let (a, b) = curve.range_tuple();
                for k in 0..=64 {
                    let p = curve.subs(a + (b - a) * k as f64 / 64.0);
                    let uv = face.surface.search_parameter(p, None, 100);
                    let (u, v) = uv.unwrap_or_else(|| panic!("{name}: edge off face {i}"));
                    let distance = face.surface.subs(u, v).distance(p);
                    assert!(distance < gap, "{name}: {distance:e} off face {i}");
                }
            }
        }
    }
    let modeled: Modeled = read
        .try_mapped(|p| Some(*p), |c| c.try_into().ok(), |s| s.try_into().ok())
        .unwrap();
    let solid = Solid::extract(modeled.clone()).unwrap();
    assert!(solid.is_geometric_consistent(), "{name}");
    modeled
}

#[test]
fn large_cylinders_read_back_with_their_shape() {
    for (radius, slope) in [(2.0, 0.7), (4.5e4, 0.7), (1e5, 0.7), (1e5, 5.0)] {
        for mitred in [false, true] {
            let (solid, volume) = cut(radius, slope, mitred);
            for (place, matrix) in placements(radius) {
                let mut solid = builder::transformed(&solid, matrix).compress();
                for export in ["first", "second"] {
                    let name = format!("{radius}-{slope} mitred={mitred} {place} {export}");
                    let read = read_whole(&name, &to_step(&solid));
                    solid = modeled(&name, &read, 5e-8);
                    // What a finer mesh does not recover is lost from the shape.
                    for (chord, error) in [(1e-3, 5e-3), (1e-4, 5e-4)] {
                        let mesh = read.triangulation(volume.cbrt() * chord);
                        let ratio = closed_volume(&name, mesh) / volume;
                        assert!((ratio - 1.0).abs() < error, "{name}: {ratio}");
                    }
                }
            }
        }
    }
}

#[test]
fn trimmed_blends_read_back_wherever_they_are_placed() {
    for (blend, step) in [
        ("G4", include_str!("fixtures/guarded-g4-trimmed.step")),
        ("G8", include_str!("fixtures/guarded-g8-trimmed.step")),
    ] {
        let source = modeled(blend, &read_whole(blend, step), 1e-6);
        let volume = closed_volume(blend, source.triangulation(1e-3));
        for (place, matrix) in placements(1e3) {
            let placed = Solid::extract(source.clone()).unwrap();
            let mut placed = builder::transformed(&placed, matrix).compress();
            for export in ["first", "second"] {
                let name = format!("{blend} {place} {export}");
                let read = read_whole(&name, &to_step(&placed));
                let ratio = closed_volume(&name, read.triangulation(1e-3)) / volume;
                assert!((ratio - 1.0).abs() < 1e-3, "{name}: {ratio}");
                placed = modeled(&name, &read, 1e-6);
            }
        }
    }
}

#[test]
fn cylinders_follow_their_placement() {
    let (radius, height) = (4.5e4, 8e5);
    // Direction ratios are not normalized in a file.
    for scale in [1.0, 0.3, 2.0] {
        for origin in [[0.0; 3], [3.1e6, -1.7e6, 5.2e6]] {
            let [x, y, z] = origin;
            let (a, b, c) = (2.0 / 7.0 * scale, 3.0 / 7.0 * scale, 6.0 / 7.0 * scale);
            let data = format!(
                "DATA;
#1 = CYLINDRICAL_SURFACE('', #2, {radius:?});
#2 = AXIS2_PLACEMENT_3D('', #3, #4, #5);
#3 = CARTESIAN_POINT('', ({x:?}, {y:?}, {z:?}));
#4 = DIRECTION('', ({a:?}, {b:?}, {c:?}));
#5 = DIRECTION('', (1.0, 0.0, 0.0));
ENDSEC;"
            );
            let table = Table::from_data_section(&data.parse::<DataSection>().unwrap());
            let holder = EntityTable::<CylindricalSurfaceHolder>::get_owned(&table, 1).unwrap();
            let cylinder = step_geometry::CylindricalSurface::from(&holder);
            let axis = Vector3::new(2.0, 3.0, 6.0) / 7.0;
            let first = (Vector3::unit_x() - axis * axis.x).normalize();
            let second = axis.cross(first);
            for i in 0..=32 {
                let (sin, cos) = (TAU * i as f64 / 32.0).sin_cos();
                let radial = first * cos + second * sin;
                for v in [-height, 0.0, 1.0, height] {
                    let expected = Point3::from(origin) + radial * radius + axis * v;
                    let u = TAU * i as f64 / 32.0;
                    let distance = cylinder.subs(u, v).distance(expected);
                    assert!(distance < 1e-8, "{scale} {origin:?} {v}: {distance:e}");
                    assert!(cylinder.normal(u, v).dot(radial).abs() > 1.0 - 1e-12);
                }
            }
        }
    }
}
