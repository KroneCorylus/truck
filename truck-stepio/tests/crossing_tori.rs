//! Tori whose tube is wider than its distance from the axis, read back from STEP.
//!
//! The tube crosses the axis, so the whole surface has two sheets that meet at two poles.
//! Areas and volumes are the integrals of the circle `r = major + minor cos t` about the axis.
use std::f64::consts::PI;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_stepio::{out::*, r#in::Table};

/// The arc `center + x cos t + y sin t` over `range`.
fn arc(center: Point3, x: Vector3, y: Vector3, range: (f64, f64)) -> Curve {
    let transform = Matrix4::from_cols(
        x.extend(0.),
        y.extend(0.),
        x.cross(y).normalize().extend(0.),
        center.to_homogeneous(),
    );
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), range),
        transform,
    ))
}

struct Sector {
    solid: Solid,
    /// Exact area of the toroidal face, the last one of the solid.
    area: f64,
    volume: f64,
    /// The smaller of the tube radius and the widest parallel.
    radius: f64,
}

impl Sector {
    fn new(faces: Vec<Face>, offset: f64, minor: f64, (t0, t1): (f64, f64), angle: f64) -> Self {
        let area = |t: f64| minor * (offset * t + minor * t.sin());
        // The integral of r² dz / 2 with z = minor sin t.
        let volume = |t: f64| {
            let (s, c) = t.sin_cos();
            minor / 2.
                * (offset * offset * s
                    + offset * minor * (t + s * c)
                    + minor * minor * (s - s.powi(3) / 3.))
        };
        Self {
            solid: Solid::new(vec![faces.into()]),
            area: angle * (area(t1) - area(t0)),
            volume: angle * (volume(t1) - volume(t0)),
            radius: minor.min(offset + minor * t0.max(0.).cos()),
        }
    }
}

/// The solid under the tube angles `t0 < t1` of a circle of radius `minor` centred `offset`
/// from the axis, turned by `angle`. It is closed by horizontal sectors and by the axis.
fn sector(offset: f64, minor: f64, (t0, t1): (f64, f64), angle: f64) -> Sector {
    let (o, x, y, z) = (
        Point3::origin(),
        Vector3::unit_x(),
        Vector3::unit_y(),
        Vector3::unit_z(),
    );
    let x1 = Vector3::new(angle.cos(), angle.sin(), 0.);
    let radius = |t: f64| offset + minor * t.cos();
    let at = |t: f64, x: Vector3| o + radius(t) * x + minor * t.sin() * z;
    let on_axis = |t: f64| radius(t).abs() < 1e-9;
    let plane = |p: Point3, u: Vector3, v: Vector3| Surface::Plane(Plane::new(p, p + u, p + v));
    let feet = [t0, t1].map(|t| builder::vertex(o + minor * t.sin() * z));
    let ends = [0, 1].map(|i| {
        let t = [t0, t1][i];
        match on_axis(t) {
            true => [feet[i].clone(), feet[i].clone()],
            false => [x, x1].map(|x| builder::vertex(at(t, x))),
        }
    });
    let meridians = [x, x1].map(|x| arc(o + offset * x, minor * x, minor * z, (t0, t1)));
    let [m0, m1] = [0, 1].map(|i| Edge::new(&ends[0][i], &ends[1][i], meridians[i].clone()));
    let axis: Edge = builder::line(&feet[0], &feet[1]);
    let mut faces = Vec::new();
    let mut sides = [vec![m0.clone()], vec![m1.clone()]];
    let mut parallels = [None, None];
    for i in 0..2 {
        let t = [t0, t1][i];
        if on_axis(t) {
            continue;
        }
        let foot = o + minor * t.sin() * z;
        let circle = arc(foot, radius(t) * x, radius(t) * y, (0., angle));
        let parallel = Edge::new(&ends[i][0], &ends[i][1], circle);
        let spokes = [0, 1].map(|j| builder::line::<Curve>(&feet[i], &ends[i][j]));
        let wire = vec![spokes[0].clone(), parallel.clone(), spokes[1].inverse()];
        let mut face = Face::new(vec![wire.into()], plane(foot, x, y));
        if i == 0 {
            face.invert();
        }
        faces.push(face);
        for (side, spoke) in sides.iter_mut().zip(&spokes) {
            match i {
                0 => side.insert(0, spoke.clone()),
                _ => side.push(spoke.inverse()),
            }
        }
        parallels[i] = Some(parallel);
    }
    for (i, (mut side, x)) in sides.into_iter().zip([x, x1]).enumerate() {
        side.push(axis.inverse());
        let mut face = Face::new(vec![side.into()], plane(o, x, z));
        if i == 1 {
            face.invert();
        }
        faces.push(face);
    }
    let [bottom, top] = parallels;
    let tube: Vec<Edge> = bottom
        .into_iter()
        .chain([m1])
        .chain(top.map(|edge| edge.inverse()))
        .chain([m0.inverse()])
        .collect();
    let revolved = RevolutedCurve::by_revolution(meridians[0].clone(), o, z);
    let mut surface = Processor::new(revolved);
    surface.invert();
    faces.push(Face::new(
        vec![tube.into()],
        Surface::RevolutedCurve(surface),
    ));
    Sector::new(faces, offset, minor, (t0, t1), angle)
}

/// The full turn of the tube from its angle `t0` to the pole, closed by a disc.
fn dome(offset: f64, minor: f64, t0: f64) -> Sector {
    let (x, y, z) = (Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z());
    let foot = Point3::origin() + minor * t0.sin() * z;
    let start = builder::vertex(foot + (offset + minor * t0.cos()) * x);
    let rim: Wire = builder::rsweep(&start, foot, z, Rad(2. * PI), 3);
    let t1 = f64::acos(-offset / minor);
    let meridian = arc(
        Point3::origin() + offset * x,
        minor * x,
        minor * z,
        (t0, t1),
    );
    let mut surface = Processor::new(RevolutedCurve::by_revolution(meridian, Point3::origin(), z));
    surface.invert();
    let disc = Surface::Plane(Plane::new(foot, foot + y, foot + x));
    let faces = vec![
        Face::new(vec![rim.inverse()], disc),
        Face::new(vec![rim], Surface::RevolutedCurve(surface)),
    ];
    Sector::new(faces, offset, minor, (t0, t1), 2. * PI)
}

fn round_trip(solid: &Solid) -> Solid {
    let compressed = solid.compress();
    let design = StepDesign::from_model(StepModel::from(&compressed));
    let step = StepDisplay::new(Default::default(), design).to_string();
    let table = Table::from_step(&step).unwrap();
    let entity = table.manifold_solid_brep.values().next().unwrap();
    let (read, skipped) = table.to_compressed_solid(entity).unwrap();
    assert!(skipped.is_empty(), "{skipped:?}");
    let read = read.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Solid::extract(read.unwrap()).unwrap()
}

fn area(mesh: &PolygonMesh) -> f64 {
    let positions = mesh.positions();
    mesh.faces()
        .triangle_iter()
        .map(|tri| {
            let [p, q, r] = [0, 1, 2].map(|i| positions[tri[i].pos]);
            (q - p).cross(r - p).magnitude() / 2.
        })
        .sum()
}

/// What is wrong with the mesh of `solid`, compared with the exact measures of `sector`.
fn defect(solid: &Solid, sector: &Sector, tol: f64) -> Option<String> {
    let meshed = solid.triangulation(tol);
    let Some(face) = meshed.face_iter().last().unwrap().surface() else {
        return Some("the toroidal face has no mesh".into());
    };
    let area = area(&face);
    if (area - sector.area).abs() > sector.area * 4. * tol / sector.radius {
        return Some(format!("area {area}, expected {}", sector.area));
    }
    let mut mesh = meshed.to_polygon();
    // Neighbouring faces share their samples exactly, and the smallest caps are 1e-6 wide.
    mesh.put_together_same_attrs(1e-9)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    if mesh.shell_condition() != ShellCondition::Closed {
        return Some(format!("mesh is {:?}", mesh.shell_condition()));
    }
    let volume = mesh.volume();
    ((volume - sector.volume).abs() > sector.area * tol)
        .then(|| format!("volume {volume}, expected {}", sector.volume))
}

/// Checks the STEP image of a solid with the toroidal trim starting at each of its edges, with
/// every face and surface reversed, and moved.
fn check(sector: Sector, case: &str, defects: &mut Vec<String>) {
    assert!(sector.solid.is_geometric_consistent());
    let source = sector.solid.compress();
    let trim = source.boundaries[0].faces.last().unwrap().boundaries[0].len();
    let mut variants: Vec<_> = (0..trim)
        .map(|start| {
            let mut solid = source.clone();
            let face = solid.boundaries[0].faces.last_mut().unwrap();
            face.boundaries[0].rotate_left(start);
            (format!("from edge {start}"), Solid::extract(solid).unwrap())
        })
        .collect();
    let mut flipped = source;
    for face in &mut flipped.boundaries[0].faces {
        face.surface.invert();
        face.orientation = !face.orientation;
        for wire in &mut face.boundaries {
            wire.reverse();
            wire.iter_mut().for_each(|e| e.orientation = !e.orientation);
        }
    }
    variants.push(("flipped".into(), Solid::extract(flipped).unwrap()));
    let placement = Matrix4::from_translation(Vector3::new(7., -11., 17.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    let moved = builder::transformed(&variants[trim / 2].1, placement);
    variants.push(("moved".into(), moved));
    let tol = 5e-3 * sector.radius;
    for (name, solid) in variants {
        if let Some(defect) = defect(&round_trip(&solid), &sector, tol) {
            defects.push(format!("{case} {name}: {defect}"));
        }
    }
}

fn check_all(cases: impl IntoIterator<Item = (f64, f64, (f64, f64), f64)>) {
    let mut defects = Vec::new();
    for (offset, minor, range, angle) in cases {
        let case = format!("offset {offset:e} minor {minor} range {range:.2?} angle {angle}");
        check(sector(offset, minor, range, angle), &case, &mut defects);
    }
    assert_sound(defects);
}

fn assert_sound(defects: Vec<String>) {
    let count = defects.len();
    assert!(count == 0, "{count} defects\n{}", defects.join("\n"));
}

const MINORS: [f64; 2] = [1., 100.];

/// The corner patches of a fillet whose radius nearly equals the corner radius.
#[test]
fn quarter_tubes_beside_the_axis_keep_their_area() {
    check_all(MINORS.into_iter().flat_map(|minor| {
        [2e-6, 1e-5, 1e-4, 1e-3, 1e-2, 0.1 * minor, 0.7 * minor]
            .into_iter()
            .flat_map(move |major| [0.4, 1.86, 3.5].map(|a| (major, minor, (0., PI / 2.), a)))
    }));
}

/// Faces of the outer sheet, and of the inner one for a negative offset, that reach the poles.
#[test]
fn faces_that_reach_a_pole_stay_on_their_sheet() {
    check_all(MINORS.into_iter().flat_map(|minor| {
        [1e-5, 1e-3, 0.1 * minor, 0.4 * minor, 0.8 * minor]
            .into_iter()
            .flat_map(|major| [major, -major])
            .flat_map(move |offset| {
                let pole = f64::acos(-offset / minor);
                [(0., 1.86), (0., 3.5), (-pole, 1.86)]
                    .map(|(start, angle)| (offset, minor, (start, pole), angle))
            })
    }));
}

/// Arcs revolved a full turn about an axis off their centre, such as ogives and lenses.
#[test]
fn full_domes_close_at_their_pole() {
    let mut defects = Vec::new();
    for minor in MINORS {
        for share in [-0.8, -0.4, -0.1, -1e-4, 1e-4, 0.1, 0.4, 0.8] {
            for start in [0., 0.3] {
                let case = format!("dome offset {share} minor {minor} from {start}");
                check(dome(share * minor, minor, start), &case, &mut defects);
            }
        }
    }
    assert_sound(defects);
}

/// An offset below the kernel tolerance is written as a sphere, which must stay on the axis.
#[test]
fn a_tube_within_tolerance_of_the_axis_is_a_sphere_on_the_axis() {
    check_all(MINORS.into_iter().flat_map(|minor| {
        [0., 1e-9, 5e-7, 9e-7].into_iter().flat_map(move |major| {
            let pole = f64::acos(-major / minor);
            [1.86, 3.5].map(|angle| (major, minor, (0., pole), angle))
        })
    }));
}

#[test]
fn tori_that_clear_the_axis_are_unchanged() {
    check_all(MINORS.into_iter().flat_map(|minor| {
        [1.01, 1.5, 4.].into_iter().flat_map(move |share| {
            [(0., PI / 2.), (-PI / 2., PI / 2.)].map(|range| (share * minor, minor, range, 1.86))
        })
    }));
}

/// The edges around the tube angles `t0..t1` and the turn `a0..a1`, and their images in the
/// parameters of the whole torus. The inner sheet lies half a turn away, with its tube reversed.
fn window(
    offset: f64,
    minor: f64,
    (t0, t1): (f64, f64),
    (a0, a1): (f64, f64),
) -> (Wire, [[Point2; 2]; 4]) {
    let z = Vector3::unit_z();
    let x = |a: f64| Vector3::new(a.cos(), a.sin(), 0.);
    let foot = |t: f64| Point3::origin() + minor * t.sin() * z;
    let radius = |t: f64| offset + minor * t.cos();
    let corners = [(t0, a0), (t0, a1), (t1, a1), (t1, a0)];
    let vertices = corners.map(|(t, a)| builder::vertex(foot(t) + radius(t) * x(a)));
    let parallel = |t: f64| {
        let (x, y) = (Vector3::unit_x(), Vector3::unit_y());
        arc(foot(t), radius(t) * x, radius(t) * y, (a0, a1))
    };
    let meridian = |a: f64| {
        let center = Point3::origin() + offset * x(a);
        arc(center, minor * x(a), minor * z, (t0, t1))
    };
    let edge = |i: usize, j: usize, curve| Edge::new(&vertices[i], &vertices[j], curve);
    let wire = vec![
        edge(0, 1, parallel(t0)),
        edge(1, 2, meridian(a1)),
        edge(3, 2, parallel(t1)).inverse(),
        edge(0, 3, meridian(a0)).inverse(),
    ];
    let image = |i: usize| match (corners[i], offset > 0.) {
        ((t, a), true) => Point2::new(a, t),
        ((t, a), false) => Point2::new(a + PI, PI - t),
    };
    let images = [[0, 1], [1, 2], [3, 2], [0, 3]].map(|ends| ends.map(image));
    (wire.into(), images)
}

/// Adds `pcurves` on the torus to the edges of the only face in a STEP file, as OCCT does.
fn with_pcurves(step: &str, pcurves: &[[Point2; 2]], master: &str) -> String {
    let ids = |kind: &str| -> Vec<&str> {
        let lines = step.lines().filter(|line| line.contains(kind));
        lines.map(|line| line.split(' ').next().unwrap()).collect()
    };
    let torus = ids("TOROIDAL_SURFACE")[0];
    let edges = ids(" EDGE_CURVE");
    assert_eq!(edges.len(), pcurves.len());
    let mut step = step.to_string();
    let mut added = "#1000 = (GEOMETRIC_REPRESENTATION_CONTEXT(2) \
        PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('', ''));\n"
        .to_string();
    for (i, (edge, [a, b])) in edges.into_iter().zip(pcurves).enumerate() {
        let line = step
            .lines()
            .find(|line| line.starts_with(&format!("{edge} ")));
        let line = line.unwrap().to_string();
        let curve = line.split(", ").nth(3).unwrap();
        let [n, pcurve, image, spline, start, end] = [0, 1, 2, 3, 4, 5].map(|k| 1010 + 10 * i + k);
        step = step.replace(
            &line,
            &line.replace(&format!("{curve},"), &format!("#{n},")),
        );
        added += &format!(
            "#{n} = SURFACE_CURVE('', {curve}, (#{pcurve}), .{master}.);
#{pcurve} = PCURVE('', {torus}, #{image});
#{image} = DEFINITIONAL_REPRESENTATION('', (#{spline}), #1000);
#{spline} = B_SPLINE_CURVE_WITH_KNOTS('', 1, (#{start}, #{end}), .UNSPECIFIED., .F., .F., \
(2, 2), (0.0, 1.0), .UNSPECIFIED.);
#{start} = CARTESIAN_POINT('', ({:?}, {:?}));
#{end} = CARTESIAN_POINT('', ({:?}, {:?}));\n",
            a.x, a.y, b.x, b.y
        );
    }
    step.replace("ENDSEC;\nEND-ISO", &format!("{added}ENDSEC;\nEND-ISO"))
}

/// A hole winds around the parameters of the inner sheet as an outer boundary does elsewhere, so
/// the images of the edges must not be taken for bounds of the sheet itself.
#[test]
fn faces_bounded_by_parameter_curves_stay_on_their_sheet() {
    let mut defects = Vec::new();
    for minor in MINORS {
        for share in [-0.8, -0.4, -1e-3, 1e-3, 0.4, 0.8] {
            let offset = share * minor;
            let pole = f64::acos(-share);
            let (tube, turn) = ((-0.7 * pole, 0.8 * pole), (0.2, 2.06));
            let (inner_tube, inner_turn) = ((-0.3 * pole, 0.5 * pole), (0.7, 1.5));
            let (outer, outer_pcurves) = window(offset, minor, tube, turn);
            let (hole, hole_pcurves) = window(offset, minor, inner_tube, inner_turn);
            let whole = |(t0, t1): (f64, f64), (a0, a1): (f64, f64)| {
                (a1 - a0) * minor * (offset * (t1 - t0) + minor * (t1.sin() - t0.sin()))
            };
            let meridian = arc(
                Point3::origin() + offset * Vector3::unit_x(),
                minor * Vector3::unit_x(),
                minor * Vector3::unit_z(),
                (-pole, pole),
            );
            let axis = Vector3::unit_z();
            let revolved = RevolutedCurve::by_revolution(meridian, Point3::origin(), axis);
            let mut surface = Processor::new(revolved);
            surface.invert();
            let surface = Surface::RevolutedCurve(surface);
            for pierced in [false, true] {
                let mut wires = vec![outer.clone()];
                let mut pcurves = outer_pcurves.to_vec();
                let mut expected = whole(tube, turn);
                if pierced {
                    wires.push(hole.inverse());
                    pcurves.extend(hole_pcurves.into_iter().rev());
                    expected -= whole(inner_tube, inner_turn);
                }
                let shell: Shell = vec![Face::new(wires, surface.clone())].into();
                let compressed = shell.compress();
                let design = StepDesign::from_model(StepModel::from(&compressed));
                let step = StepDisplay::new(Default::default(), design).to_string();
                for master in ["CURVE_3D", "PCURVE_S1"] {
                    let table = Table::from_step(&with_pcurves(&step, &pcurves, master)).unwrap();
                    let entity = table.shell.values().next().unwrap();
                    let (read, skipped) = table.to_compressed_shell(entity).unwrap();
                    assert!(skipped.is_empty(), "{skipped:?}");
                    let read = read.try_mapped(
                        |p| Some(*p),
                        |c| Curve::try_from(c).ok(),
                        |s| Surface::try_from(s).ok(),
                    );
                    let read = read.unwrap();
                    let case = format!(
                        "offset {offset:e} minor {minor} pierced {pierced} master {master}"
                    );
                    let surface = &read.faces[0].surface;
                    let carries = |curve: &Curve| {
                        let (a, b) = curve.range_tuple();
                        (0..=8).all(|i| {
                            let p = curve.subs(a + (b - a) * i as f64 / 8.);
                            surface
                                .search_parameter(p, None, 100)
                                .is_some_and(|(u, v)| surface.subs(u, v).near(&p))
                        })
                    };
                    if !read.edges.iter().all(|edge| carries(&edge.curve)) {
                        defects.push(format!("{case}: the surface ends before its boundary"));
                    }
                    let shell = Shell::extract(read).unwrap();
                    let radius = minor.min(offset + minor * tube.1.cos());
                    let tol = 5e-3 * radius;
                    let mesh = shell.triangulation(tol)[0].surface();
                    let got = mesh.map_or(0., |mesh| area(&mesh));
                    if (got - expected).abs() > expected * 4. * tol / radius {
                        defects.push(format!("{case}: area {got}, expected {expected}"));
                    }
                }
            }
        }
    }
    assert_sound(defects);
}
