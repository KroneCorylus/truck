//! Ellipse arcs on cylinders are written with parameter curves that agree with both.

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_stepio::{
    out::*,
    r#in::{step_geometry, Table},
};
use truck_topology::compress::{CompressedEdge, CompressedFace, CompressedShell, CompressedSolid};

/// Half of the edge tolerance that OpenCASCADE assigns on import.
const AGREEMENT: f64 = 5e-8;

/// Whether the portable writer runs, whose budgets differ from those of the certified one.
const PORTABLE: bool = !cfg!(feature = "ellipse-reviewed-glibc");

fn arc(transform: Matrix4, range: (f64, f64)) -> Curve {
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), range),
        transform,
    ))
}

/// How the ellipse of a cut is stored.
#[derive(Clone, Copy, Debug)]
enum Stored {
    Plain,
    Turned(f64),
    /// With conjugate axes at another angle, which are skewed or have the minor one first.
    Rephased(f64),
    Reversed,
}

/// A cylinder on z = 0 below the plane `z = height + slope * x`, split at `angles`.
#[derive(Clone, Debug)]
struct Cut {
    radius: f64,
    height: f64,
    slope: f64,
    angles: Vec<f64>,
    stored: Stored,
    revolved: bool,
}

const CUT: Cut = Cut {
    radius: 2.0,
    height: 5.0,
    slope: 0.7,
    angles: Vec::new(),
    stored: Stored::Plain,
    revolved: false,
};

const STORED: [(&str, Stored); 7] = [
    ("plain", Stored::Plain),
    ("turned", Stored::Turned(1.0)),
    ("turned-back", Stored::Turned(-2.0)),
    ("skewed", Stored::Rephased(0.4)),
    ("skewed-back", Stored::Rephased(-2.3)),
    ("minor-first", Stored::Rephased(FRAC_PI_2)),
    ("reversed", Stored::Reversed),
];

fn place(scale: f64, angle: f64) -> Matrix4 {
    Matrix4::from_translation(Vector3::new(31.0, -17.0, 52.0) * scale)
        * Matrix4::from_axis_angle(Vector3::new(1.0, 2.0, -0.7).normalize(), Rad(angle))
}

impl Cut {
    /// Maps the unit circle onto the ellipse of the cut.
    fn rim(&self) -> Matrix4 {
        let r = self.radius;
        Matrix4::from_cols(
            Vector4::new(r, 0.0, self.slope * r, 0.0),
            Vector4::new(0.0, r, 0.0, 0.0),
            Vector4::unit_z(),
            Vector4::new(0.0, 0.0, self.height, 1.0),
        )
    }

    fn ellipse(&self, a: f64, b: f64) -> Curve {
        let rim = self.rim();
        match self.stored {
            Stored::Plain => arc(rim, (a, b)),
            Stored::Turned(turns) => arc(rim, (a + turns * TAU, b + turns * TAU)),
            Stored::Rephased(angle) => arc(
                rim * Matrix4::from_angle_z(Rad(angle)),
                (a - angle, b - angle),
            ),
            Stored::Reversed => arc(
                rim * Matrix4::from_nonuniform_scale(1.0, -1.0, 1.0),
                (-b, -a),
            )
            .inverse(),
        }
    }

    /// The walls and the base, followed by the open ellipse wire above them.
    fn body(&self) -> (Vec<Face>, Wire) {
        let default = vec![0.3, 0.3 + PI];
        let mut angles = match self.angles.is_empty() {
            true => default,
            false => self.angles.clone(),
        };
        angles.push(angles[0] + TAU);
        let n = angles.len() - 1;
        let circle = Matrix4::from_scale(self.radius);
        let vertices = |transform: Matrix4| -> Vec<Vertex> {
            let on_circle = |t: f64| Point3::new(t.cos(), t.sin(), 0.0);
            let vertex = |&t: &f64| builder::vertex(transform.transform_point(on_circle(t)));
            angles[..n].iter().map(vertex).collect()
        };
        let (low, high) = (vertices(circle), vertices(self.rim()));
        let mut base = Wire::new();
        let mut rim = Wire::new();
        for i in 0..n {
            let (j, a, b) = ((i + 1) % n, angles[i], angles[i + 1]);
            base.push_back(Edge::new(&low[i], &low[j], arc(circle, (a, b))));
            rim.push_back(Edge::new(&high[i], &high[j], self.ellipse(a, b)));
        }
        let posts: Vec<Edge> = low
            .iter()
            .zip(&high)
            .map(|(a, b)| builder::line(a, b))
            .collect();
        let axis = Vector3::unit_z() * (self.height + self.radius * self.slope.abs());
        let wall = |i: usize| {
            let j = (i + 1) % n;
            let surface = if self.revolved {
                let foot = Point3::new(self.radius, 0.0, 0.0);
                let line = Curve::Line(Line(foot, foot + axis));
                let surface =
                    RevolutedCurve::by_revolution(line, Point3::origin(), Vector3::unit_z());
                Surface::RevolutedCurve(Processor::new(surface))
            } else {
                let circle = arc(circle, (angles[i], angles[i + 1]));
                Surface::Extruded(ExtrudedCurve::by_extrusion(circle, axis))
            };
            let loops = |edges: [Edge; 4]| vec![edges.into_iter().collect()];
            let boundary = [
                base[i].clone(),
                posts[j].clone(),
                rim[i].inverse(),
                posts[i].inverse(),
            ];
            // The normal of a revolved line points away from the axis when the line runs down.
            match surface.elementary() {
                Some((_, true)) => Face::new(loops(boundary), surface),
                _ => {
                    let [a, b, c, d] = boundary.map(|edge| edge.inverse());
                    Face::new(loops([d, c, b, a]), surface).inverse()
                }
            }
        };
        let mut faces: Vec<Face> = (0..n).map(wall).collect();
        faces.push(builder::try_attach_plane(&[base]).unwrap().inverse());
        (faces, rim)
    }

    fn solid(&self) -> Solid {
        let (mut faces, rim) = self.body();
        faces.push(builder::try_attach_plane(&[rim]).unwrap());
        Solid::new(vec![faces.into()])
    }

    /// The body joined with its reflection in the cut, so that each ellipse bounds two walls.
    fn miter(&self) -> Solid {
        let normal = Vector3::new(-self.slope, 0.0, 1.0).normalize();
        let reflect = |v: Vector3| v - normal * (2.0 * v.dot(normal));
        let height = Vector3::unit_z() * self.height;
        let mirror = Matrix4::from_translation(height)
            * Matrix4::from_cols(
                reflect(Vector3::unit_x()).extend(0.0),
                reflect(Vector3::unit_y()).extend(0.0),
                reflect(Vector3::unit_z()).extend(0.0),
                Vector4::unit_w(),
            )
            * Matrix4::from_translation(-height);
        let mut shell = Shell::from(self.body().0).compress();
        let on_cut = |p: Point3| (p.to_vec() - height).dot(normal).abs() < 1e-9 * self.radius;
        let shared: Vec<bool> = shell.vertices.iter().map(|&p| on_cut(p)).collect();
        let (points, curves) = (shell.vertices.clone(), shell.edges.clone());
        let mut vertex = Vec::new();
        for (i, p) in points.into_iter().enumerate() {
            vertex.push(if shared[i] { i } else { shell.vertices.len() });
            if !shared[i] {
                shell.vertices.push(mirror.transform_point(p));
            }
        }
        let mut edge = Vec::new();
        for (i, CompressedEdge { vertices, curve }) in curves.into_iter().enumerate() {
            let (a, b) = vertices;
            let keep = shared[a] && shared[b];
            edge.push(if keep { i } else { shell.edges.len() });
            if !keep {
                shell.edges.push(CompressedEdge {
                    vertices: (vertex[a], vertex[b]),
                    curve: curve.transformed(mirror),
                });
            }
        }
        for mut face in shell.faces.clone() {
            for usage in face.boundaries.iter_mut().flatten() {
                usage.index = edge[usage.index];
            }
            face.surface = face.surface.transformed(mirror);
            face.orientation = !face.orientation;
            shell.faces.push(face);
        }
        Solid::new(vec![Shell::extract(shell).unwrap()])
    }

    fn volume(&self) -> f64 { PI * self.radius * self.radius * self.height }
}

struct Case {
    name: String,
    solid: Solid,
    volume: f64,
    /// Ellipse edges, and their parameter curves.
    curves: (usize, usize),
}

fn cases() -> Vec<Case> {
    let mut cases = Vec::new();
    let mut add = |name: &str, solid: Solid, volume: f64, curves: (usize, usize)| {
        let name = name.to_string();
        cases.push(Case {
            name,
            solid,
            volume,
            curves,
        });
    };
    for (name, stored) in STORED {
        let cut = Cut { stored, ..CUT };
        add(name, cut.solid(), cut.volume(), (2, 2));
        let placed = builder::transformed(&cut.solid(), place(1.0, 1.1));
        add(&format!("{name}-placed"), placed, cut.volume(), (2, 2));
        let miter = builder::transformed(&cut.miter(), place(1.0, 2.6));
        add(&format!("{name}-miter"), miter, 2.0 * cut.volume(), (2, 4));
    }
    let splits: [(&str, &[f64]); 7] = [
        ("below-zero", &[-1e-12, 2.0]),
        ("from-zero", &[0.0, PI]),
        ("near-zero", &[1e-7, PI - 0.2]),
        ("quarters", &[0.0, FRAC_PI_2, PI, 1.5 * PI]),
        ("across-seam", &[-0.2, 0.2, 2.9]),
        ("long", &[1.0, 1.02]),
        ("short", &[5.0, 5.0005, 5.4]),
    ];
    for (name, angles) in splits {
        for stored in [Stored::Plain, Stored::Rephased(FRAC_PI_2)] {
            let cut = Cut {
                angles: angles.to_vec(),
                stored,
                ..CUT
            };
            let n = angles.len();
            let name = format!(
                "{name}-{}",
                if matches!(stored, Stored::Plain) {
                    "a"
                } else {
                    "b"
                }
            );
            add(&name, cut.solid(), cut.volume(), (n, n));
        }
    }
    for scale in [0.02, 1.0, 40.0, 1000.0] {
        for (slope, height) in [(0.05, 1.0), (-1.0, 3.0), (6.0, 8.0)] {
            let cut = Cut {
                radius: scale,
                height: height * scale,
                slope,
                ..CUT
            };
            let solid = builder::transformed(&cut.solid(), place(scale, 0.8));
            add(
                &format!("size{scale}-slope{slope}"),
                solid,
                cut.volume(),
                (2, 2),
            );
        }
    }
    let revolved = Cut {
        revolved: true,
        ..CUT
    };
    add("revolved", revolved.solid(), revolved.volume(), (2, 2));

    let corner = builder::vertex(Point3::new(-4.0, -4.0, -1.0));
    let side: Face = builder::tsweep(
        &builder::tsweep(&corner, Vector3::unit_x() * 8.0),
        Vector3::unit_y() * 8.0,
    );
    let block: Solid = builder::tsweep(&side, Vector3::unit_z() * 9.0);
    let mut hollow = block.into_boundaries();
    let cavity = CUT.solid().into_boundaries().remove(0);
    hollow.push(cavity.into_iter().map(|face| face.inverse()).collect());
    add("cavity", Solid::new(hollow), 576.0 - CUT.volume(), (2, 2));
    cases
}

/// Sizes at which rounding becomes comparable to the agreement.
fn large_cases() -> Vec<Case> {
    let mut cases = Vec::new();
    let mut add = |name: String, solid: Solid, volume: f64, curves: (usize, usize)| {
        cases.push(Case {
            name,
            solid,
            volume,
            curves,
        });
    };
    for (radius, slope) in [(1e4, 5.0), (2e4, 5.0), (4.5e4, 0.7), (1e5, 0.7), (1e5, 5.0)] {
        for (name, stored) in STORED {
            let cut = Cut {
                radius,
                height: 8.0 * radius,
                slope,
                stored,
                ..CUT
            };
            let name = format!("{radius}-slope{slope}-{name}");
            add(name.clone(), cut.solid(), cut.volume(), (2, 2));
            // Larger cylinders off the axes are read too inaccurately to mesh, with or without
            // these curves.
            if radius < 4e4 {
                let turned = builder::transformed(&cut.solid(), place(0.0, 0.8));
                add(format!("{name}-turned"), turned, cut.volume(), (2, 2));
                let volume = 2.0 * cut.volume();
                add(format!("{name}-miter"), cut.miter(), volume, (2, 4));
            }
        }
    }
    // Rounding the parameters of the longer arc moves the second size too far.
    for (radius, curves) in [(3e5, (2, 2)), (6.5e5, (1, 1))] {
        let cut = Cut {
            radius,
            height: 0.25 * radius,
            slope: 0.2,
            angles: vec![3.0, 3.1],
            ..CUT
        };
        let lower = Matrix4::from_translation(Vector3::unit_z() * -cut.height);
        let solid = builder::transformed(&cut.solid(), lower);
        add(format!("{radius}-flat"), solid, cut.volume(), curves);
    }
    cases
}

fn to_step(model: StepModel<'_, Point3, Curve, Surface>) -> String {
    let header = StepHeaderDescriptor {
        time_stamp: "2026-12-30T00:00:00".into(),
        ..Default::default()
    };
    StepDisplay::new(header, StepDesign::from_model(model)).to_string()
}

/// The entities of a file, evaluated from their definitions in ISO 10303-42.
struct Entities<'a>(HashMap<usize, &'a str>);

impl<'a> Entities<'a> {
    fn new(step: &'a str) -> Self {
        let data = step.split("DATA;\n").nth(1).unwrap();
        let data = data.split("ENDSEC;").next().unwrap();
        let mut entities = HashMap::new();
        for record in data.split(";\n").filter(|record| !record.trim().is_empty()) {
            let (id, body) = record.trim().split_once(" = ").unwrap();
            assert!(
                entities.insert(id[1..].parse().unwrap(), body).is_none(),
                "{id}"
            );
        }
        for body in entities.values() {
            for id in Self::ids(body) {
                assert!(entities.contains_key(&id), "dangling #{id} in {body}");
            }
        }
        Self(entities)
    }

    fn ids(text: &str) -> Vec<usize> {
        let digits = |s: &str| {
            s.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
        };
        let id = |s: &str| digits(s).parse().ok();
        text.split('#').skip(1).filter_map(id).collect()
    }

    fn reals(text: &str) -> Vec<f64> {
        let text = text.trim_matches(|c| c == '(' || c == ')');
        text.split(", ").map(|x| x.parse().unwrap()).collect()
    }

    fn args(&self, id: usize, name: &str) -> Vec<&'a str> {
        let body = self.0[&id]
            .strip_prefix(name)
            .unwrap_or_else(|| panic!("{}", self.0[&id]));
        let body = &body[1..body.len() - 1];
        let (mut depth, mut start, mut args) = (0, 0, Vec::new());
        for (i, c) in body.char_indices() {
            match c {
                '(' => depth += 1,
                ')' => depth -= 1,
                ',' if depth == 0 => {
                    args.push(body[start..i].trim());
                    start = i + 1;
                }
                _ => {}
            }
        }
        args.push(body[start..].trim());
        args
    }

    fn all(&self, name: &str) -> Vec<usize> {
        let named = |body: &str| body.strip_prefix(name).is_some_and(|s| s.starts_with('('));
        self.0
            .iter()
            .filter(|(_, body)| named(body))
            .map(|(id, _)| *id)
            .collect()
    }

    fn point(&self, id: usize) -> Point3 {
        let x = Self::reals(self.args(id, "CARTESIAN_POINT")[1]);
        Point3::new(x[0], x[1], x[2])
    }

    fn placement(&self, id: usize) -> (Point3, [Vector3; 3]) {
        let ids = Self::ids(self.0[&id]);
        let direction = |id| {
            let x = Self::reals(self.args(id, "DIRECTION")[1]);
            Vector3::new(x[0], x[1], x[2])
        };
        let z = direction(ids[1]).normalize();
        let x = direction(ids[2]);
        let x = (x - z * x.dot(z)).normalize();
        (self.point(ids[0]), [x, z.cross(x), z])
    }

    /// Checks every `SURFACE_CURVE`. Returns their number and that of the parameter curves.
    fn check_all(&self) -> (usize, usize) {
        let mut edges = self.all("EDGE_CURVE");
        edges.retain(|&edge| {
            let curve = Self::ids(self.args(edge, "EDGE_CURVE")[3])[0];
            self.0[&curve].starts_with("SURFACE_CURVE")
        });
        (
            edges.len(),
            edges.into_iter().map(|edge| self.check(edge)).sum(),
        )
    }

    /// Checks the `SURFACE_CURVE` of an edge. Returns its number of parameter curves.
    fn check(&self, edge: usize) -> usize {
        let edge_args = self.args(edge, "EDGE_CURVE");
        let args = self.args(Self::ids(edge_args[3])[0], "SURFACE_CURVE");
        assert_eq!(args[3], ".CURVE_3D.");
        let pcurves = Self::ids(args[2]);
        let trimmed = self.args(Self::ids(args[1])[0], "TRIMMED_CURVE");
        assert_eq!(&trimmed[4..], [".T.", ".PARAMETER."]);
        let trim = |arg: &str| {
            let value = arg.strip_prefix("(PARAMETER_VALUE(").unwrap();
            value.strip_suffix("))").unwrap().parse::<f64>().unwrap()
        };
        let (lo, hi) = (trim(trimmed[2]), trim(trimmed[3]));
        assert!(lo < hi && hi - lo < TAU);
        let ellipse = self.args(Self::ids(trimmed[1])[0], "ELLIPSE");
        let radii = [2, 3].map(|i| ellipse[i].parse::<f64>().unwrap());
        let (center, [x, y, _]) = self.placement(Self::ids(ellipse[1])[0]);
        let conic = |t: f64| center + x * (radii[0] * t.cos()) + y * (radii[1] * t.sin());

        let vertex = |i: usize| {
            let vertex = self.args(Self::ids(edge_args[i])[0], "VERTEX_POINT");
            self.point(Self::ids(vertex[1])[0])
        };
        let (front, back) = match edge_args[4] {
            ".T." => (vertex(1), vertex(2)),
            _ => (vertex(2), vertex(1)),
        };
        assert!(conic(lo).distance(front) <= AGREEMENT);
        assert!(conic(hi).distance(back) <= AGREEMENT);

        let mut faces = Vec::new();
        for face in self.all("FACE_SURFACE") {
            let args = self.args(face, "FACE_SURFACE");
            let uses_edge = Self::ids(args[1]).into_iter().any(|bound| {
                let bound = Self::ids(self.args(bound, "FACE_BOUND")[1])[0];
                Self::ids(self.args(bound, "EDGE_LOOP")[1])
                    .into_iter()
                    .any(|usage| Self::ids(self.args(usage, "ORIENTED_EDGE")[3]) == [edge])
            });
            if uses_edge {
                faces.push(Self::ids(args[2])[0]);
            }
        }
        // OpenCASCADE measures the parameter from the major axis.
        let shift = if radii[1] > radii[0] { FRAC_PI_2 } else { 0.0 };
        let mut supports = Vec::new();
        for &pcurve in &pcurves {
            let ids = Self::ids(self.0[&pcurve]);
            supports.push(ids[0]);
            let cylinder = self.args(ids[0], "CYLINDRICAL_SURFACE");
            let radius: f64 = cylinder[2].parse().unwrap();
            let (origin, [x, y, z]) = self.placement(Self::ids(cylinder[1])[0]);
            let curve = Self::ids(self.args(ids[1], "DEFINITIONAL_REPRESENTATION")[1])[0];
            let curve = self.args(curve, "B_SPLINE_CURVE_WITH_KNOTS");
            assert_eq!(curve[4], ".F.");
            let pole = |id| Self::reals(self.args(id, "CARTESIAN_POINT")[1]);
            let poles = Self::ids(curve[2]).into_iter().map(pole);
            let poles: Vec<_> = poles.map(|p| Point2::new(p[0], p[1])).collect();
            let multiplicities = Self::reals(curve[6]);
            let knots = Self::reals(curve[7]).into_iter().zip(multiplicities);
            let knots: Vec<f64> = knots.flat_map(|(t, m)| vec![t; m as usize]).collect();
            let curve = BSplineCurve::new(KnotVec::from(knots), poles);
            // Well within the parameter confusion of 1e-9 in OpenCASCADE.
            let (first, last) = curve.range_tuple();
            assert!((first - lo - shift).abs().max((last - hi - shift).abs()) < 1e-12);
            for i in 0..=2000 {
                let t = lo + (hi - lo) * i as f64 / 2000.0;
                let p = curve.subs((t + shift).clamp(first, last));
                let q = origin + (x * p.x.cos() + y * p.x.sin()) * radius + z * p.y;
                let deviation = q.distance(conic(t));
                assert!(deviation <= AGREEMENT, "{deviation:e} at {t}");
            }
        }
        // Each parameter curve lies on the surface of its own adjacent face.
        supports.sort_unstable();
        faces.retain(|surface| self.0[surface].starts_with("CYLINDRICAL_SURFACE"));
        faces.sort_unstable();
        assert_eq!(supports, faces);
        pcurves.len()
    }
}

#[test]
fn pcurves_agree_with_the_ellipse_and_its_cylinders() {
    for Case {
        name,
        solid,
        curves,
        ..
    } in cases()
    {
        let compressed = solid.compress();
        let step = to_step(StepModel::from(&compressed));
        assert_eq!(step, to_step(StepModel::from(&compressed)), "{name}");
        assert_eq!(Entities::new(&step).check_all(), curves, "{name}");
    }
}

/// Reads the only solid of a file, which must be complete.
fn read_whole(
    name: &str,
    step: &str,
) -> CompressedSolid<Point3, step_geometry::Curve3D, step_geometry::Surface> {
    let table = Table::from_step(step).unwrap();
    let solid = table.manifold_solid_brep.values().next().unwrap();
    let (read, skipped) = table.to_compressed_solid(solid).unwrap();
    assert!(skipped.is_empty(), "{name}: {skipped:?}");
    read
}

/// Checks that a solid reads back with the same shape, and returns the file written from that.
fn rewritten(case: &Case) -> String {
    let Case { name, volume, .. } = case;
    let compressed = case.solid.compress();
    let read = read_whole(name, &to_step(StepModel::from(&compressed)));
    let (old, new) = (&compressed.boundaries[0], &read.boundaries[0]);
    assert_eq!(old.vertices.len(), new.vertices.len(), "{name}");
    assert_eq!(old.edges.len(), new.edges.len(), "{name}");
    assert_eq!(old.faces.len(), new.faces.len(), "{name}");
    let tolerance = volume.cbrt() * 1e-3;
    let mesh = read.triangulation(tolerance).to_polygon();
    assert!(
        (mesh.volume() / volume - 1.0).abs() < 0.01,
        "{name}: {}",
        mesh.volume()
    );
    let modeling: CompressedSolid<Point3, Curve, Surface> = read
        .try_mapped(|p| Some(*p), |c| c.try_into().ok(), |s| s.try_into().ok())
        .unwrap();
    to_step(StepModel::from(&modeling))
}

#[test]
fn solids_read_back_with_their_arcs() {
    for case in cases() {
        if case.solid.boundaries().len() > 1 {
            assert_eq!(case.name, "cavity"); // A `BREP_WITH_VOIDS`, which is not read.
            continue;
        }
        let again = rewritten(&case);
        assert_eq!(
            Entities::new(&again).check_all(),
            case.curves,
            "{}",
            case.name
        );
    }
}

#[test]
fn large_solids_read_back_whole() {
    for case in large_cases() {
        let name = &case.name;
        let step = to_step(StepModel::from(&case.solid.compress()));
        let curves = Entities::new(&step).check_all();
        if PORTABLE {
            assert_eq!(curves, case.curves, "{name}");
        }
        // Cylinders are read less accurately this far out, which can leave fewer arcs here.
        let again = rewritten(&case);
        assert!(Entities::new(&again).check_all() <= curves, "{name}");
        read_whole(name, &again);
    }
}

fn has_pcurves(shell: &CompressedShell<Point3, Curve, Surface>) -> bool {
    let step = to_step(StepModel::from(shell));
    Entities::new(&step).check_all() != (0, 0)
}

#[test]
fn arcs_that_miss_the_cylinder_keep_the_plain_ellipse() {
    let source = CUT.solid().compress().boundaries.remove(0);
    assert!(has_pcurves(&source));
    for (offset, fits) in [(1e-9, true), (2e-8, PORTABLE), (6e-8, false), (1e-6, false)] {
        for scaled in [false, true] {
            let mut shell = source.clone();
            let edit = match scaled {
                true => Matrix4::from_scale(1.0 + offset / CUT.radius),
                false => Matrix4::from_translation(Vector3::unit_y() * offset),
            };
            for face in &mut shell.faces {
                if matches!(face.surface, Surface::Extruded(_)) {
                    face.surface = face.surface.transformed(edit);
                }
            }
            assert_eq!(has_pcurves(&shell), fits, "{offset:e} {scaled}");
        }
    }
}

#[test]
fn arcs_with_displaced_ends_keep_the_plain_ellipse() {
    let source = CUT.solid().compress().boundaries.remove(0);
    for (offset, fits) in [(1e-9, true), (1e-6, false)] {
        let mut shell = source.clone();
        for point in &mut shell.vertices {
            point.z += offset;
        }
        assert_eq!(has_pcurves(&shell), fits, "{offset:e}");
    }
    // Swapped ends select the complementary arc.
    let mut shell = source;
    for edge in &mut shell.edges {
        edge.vertices = (edge.vertices.1, edge.vertices.0);
    }
    assert!(!has_pcurves(&shell));
}

#[test]
fn coordinates_too_large_to_verify_keep_the_plain_ellipse() {
    let far = |distance: f64| {
        let position = Matrix4::from_translation(Vector3::new(distance, 0.0, 0.0));
        let solid = builder::transformed(&CUT.solid(), position);
        has_pcurves(&solid.compress().boundaries[0])
    };
    assert!(far(1e5));
    assert!(!far(1e8));
}

#[test]
fn unsupported_edges_keep_their_curves() {
    let circle = Cut { slope: 0.0, ..CUT }.solid().compress();
    assert!(!has_pcurves(&circle.boundaries[0]));

    let (faces, _) = CUT.body();
    let wall = &faces[0].surface();
    let shell = |vertices: (usize, usize), range, boundaries, surface: &Surface| {
        let curve = arc(CUT.rim(), range);
        CompressedShell {
            vertices: vec![curve.front(), curve.back()],
            edges: vec![CompressedEdge { vertices, curve }],
            faces: vec![CompressedFace {
                boundaries,
                orientation: true,
                surface: surface.clone(),
            }],
        }
    };
    let used = |orientations: &[bool]| vec![orientations.iter().map(|&x| (0, x).into()).collect()];
    assert!(has_pcurves(&shell((0, 1), (0.1, 2.0), used(&[true]), wall)));
    // The same face on both sides of the edge.
    let slit = shell((0, 1), (0.1, 2.0), used(&[true, false]), wall);
    assert!(!has_pcurves(&slit));
    // A closed ellipse.
    assert!(!has_pcurves(&shell(
        (0, 0),
        (0.0, TAU),
        used(&[true]),
        wall
    )));
    // More than a turn, which a trimmed ellipse cannot express.
    let turns = (0.1, 0.1 + 1.5 * TAU);
    assert!(!has_pcurves(&shell((0, 1), turns, used(&[true]), wall)));
    // Broken indices are not reported, but must not panic.
    let mut broken = shell((0, 9), (0.1, 2.0), used(&[true]), wall);
    broken.faces[0].boundaries[0][0].index = 7;
    assert!(!to_step(StepModel::from(&broken)).contains("PCURVE"));
    // Only a plane.
    let plane = Surface::Plane(Plane::new(
        Point3::new(0.0, 0.0, 5.0),
        Point3::new(1.0, 0.0, 5.7),
        Point3::new(0.0, 1.0, 5.0),
    ));
    assert!(!has_pcurves(&shell(
        (0, 1),
        (0.1, 2.0),
        used(&[true]),
        &plane
    )));
}
