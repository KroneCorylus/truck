//! Seams of periodic surfaces beside and between the holes of their faces.

#[path = "common/trimmed_faces.rs"]
mod trimmed_faces;

use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, TAU};
use trimmed_faces::*;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_topology::compress::CompressedShell;

type Meshed = CompressedShell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

/// Numbers points in space, the same for near ones.
#[derive(Default)]
struct Points(HashMap<[i64; 3], Vec<(Point3, usize)>>, usize);

impl Points {
    fn number(&mut self, p: Point3) -> usize {
        const NEAR: f64 = 1e-7;
        let cell = |x: f64| (x / 1e-3).floor() as i64;
        let around = |x: f64| [cell(x - NEAR), cell(x + NEAR)];
        for x in around(p.x) {
            for y in around(p.y) {
                for z in around(p.z) {
                    let near = self.0.get(&[x, y, z]).into_iter().flatten();
                    let mut near = near.filter(|(q, _)| q.distance(p) < NEAR);
                    if let Some((_, number)) = near.next() {
                        return *number;
                    }
                }
            }
        }
        self.1 += 1;
        let cells = [cell(p.x), cell(p.y), cell(p.z)];
        self.0.entry(cells).or_default().push((p, self.1));
        self.1
    }
}

/// Checks the mesh of a face with one shell. Its free edges have to be the samples of the
/// boundaries, each in its direction, so no hole is covered and no seam is open.
#[track_caller]
fn assert_mesh(
    name: &str,
    (meshed, tol): (&Meshed, f64),
    surface: &Surface,
    characteristic: i32,
    area: f64,
) {
    let [face] = &meshed.faces[..] else {
        panic!("one face")
    };
    let mesh = face
        .surface
        .as_ref()
        .unwrap_or_else(|| panic!("{name} has no mesh"));
    let mut points = Points::default();
    let numbers: Vec<_> = mesh.positions().iter().map(|p| points.number(*p)).collect();
    let mut edges = HashSet::new();
    let mut used = HashSet::new();
    let mut count = 0;
    for triangle in mesh.faces().triangle_iter() {
        let corners = triangle.map(|v| numbers[v.pos]);
        let [a, b, c] = triangle.map(|v| mesh.positions()[v.pos]);
        // Two corners may be the same pole.
        if (0..3).any(|i| corners[i] == corners[(i + 1) % 3]) {
            continue;
        }
        for i in 0..3 {
            let edge = (corners[i], corners[(i + 1) % 3]);
            assert!(
                edges.insert(edge),
                "{name}: two triangles on one side of an edge"
            );
        }
        count += 1;
        used.extend(corners);
        let uv = triangle.map(|v| mesh.uv_coords()[v.uv.unwrap()]);
        let uv = (uv[0] + uv[1] + uv[2]) / 3.;
        let middle = Point3::from_vec((a.to_vec() + b.to_vec() + c.to_vec()) / 3.);
        let distance = surface.subs(uv.x, uv.y).distance(middle);
        // The parameters in between need not run evenly along a chord.
        assert!(
            distance < 0.05,
            "{name}: {distance} from the surface at {uv:?}"
        );
        let normal = (b - a).cross(c - a);
        assert!(
            normal.dot(surface.normal(uv.x, uv.y)) > 0.,
            "{name}: folded at {uv:?}"
        );
    }
    let free: HashSet<_> = edges
        .iter()
        .filter(|(a, b)| !edges.contains(&(*b, *a)))
        .collect();
    let mut samples = HashSet::new();
    for edge in face.boundaries.iter().flatten() {
        let mut line = meshed.edges[edge.index].curve.clone();
        if !edge.orientation {
            line.invert();
        }
        let line: Vec<_> = line.iter().map(|p| points.number(*p)).collect();
        samples.extend(line.windows(2).map(|p| (p[0], p[1])));
    }
    let samples: HashSet<_> = samples.iter().collect();
    assert_eq!(
        free.difference(&samples).count(),
        0,
        "{name}: edges beside the boundaries"
    );
    assert_eq!(
        samples.difference(&free).count(),
        0,
        "{name}: boundaries that are covered"
    );
    let sides = (edges.len() + free.len()) / 2;
    let found = used.len() as i32 - sides as i32 + count;
    assert_eq!(
        found,
        characteristic - face.boundaries.len() as i32,
        "{name}: another topology"
    );
    let measured = mesh_area(mesh);
    let error = (measured - area).abs() / area;
    assert!(error < 1.25 * tol, "{name}: area {measured}, not {area}");
}

/// Checks every kind of mesh of a face and its inverse. `characteristic` is the one of the closed
/// surface that the face is cut out of: 2 for a sphere and 0 for a torus.
#[track_caller]
fn check(surface: &Surface, loops: &[Loop], characteristic: i32, area: f64) {
    check_within(TOL, surface, loops, characteristic, area);
}

#[track_caller]
fn check_within(tol: f64, surface: &Surface, loops: &[Loop], characteristic: i32, area: f64) {
    let face = face(surface, loops);
    for face in [face.clone(), face.inverse()] {
        assert_eq!(boundaries_agree(&face, tol), Some(true));
        let shell: Shell = vec![face].into();
        let compressed = shell.compress();
        for (name, meshed) in [
            ("shell", shell.triangulation(tol).compress()),
            ("robust shell", shell.robust_triangulation(tol).compress()),
            ("compressed", compressed.triangulation(tol)),
            ("robust compressed", compressed.robust_triangulation(tol)),
        ] {
            assert_mesh(name, (&meshed, tol), surface, characteristic, area);
        }
    }
}

/// Holes of the given size in rows, each turned by half a step against the one below.
fn staggered(rows: &[(f64, f64)], count: usize, width: f64, first: f64) -> Vec<Loop> {
    let step = TAU / count as f64;
    let row = |(i, &heights): (usize, &(f64, f64))| {
        (0..count).map(move |k| {
            let middle = first + step * (k as f64 + 0.5 * (i % 2) as f64);
            rectangle((middle - width / 2., middle + width / 2.), heights)
        })
    };
    rows.iter().enumerate().flat_map(row).collect()
}

fn cylinders() -> [(Surface, Place); 2] {
    let circle = TrimmedCurve::new(UnitCircle::new(), (0., TAU));
    let circle = Curve::Conic(Processor::new(circle));
    let extruded = ExtrudedCurve::by_extrusion(circle, 4. * Vector3::unit_z());
    let line = Line(Point3::new(1., 0., 0.), Point3::new(1., 0., 4.));
    [
        (extruded.into(), |points| points),
        (revolved(Curve::Line(line)), turned),
    ]
}

#[test]
fn a_tube_with_staggered_holes() {
    for (surface, place) in cylinders() {
        for first in [0., 0.2, PI / 6., 3.] {
            let holes = staggered(&[(0.2, 0.4), (0.6, 0.8)], 6, 0.7, first);
            let rims = [rim(0.1, true), rim(0.9, false)];
            let holes = holes.into_iter().map(reversed);
            let loops: Vec<_> = rims.into_iter().chain(holes).map(place).collect();
            check(&surface, &loops, 2, 4. * (TAU * 0.8 - 12. * 0.7 * 0.2));
        }
    }
}

/// Rims at 0.1 and 0.9 with holes between them that run along their outer side.
fn tube(holes: Vec<Loop>) -> Vec<Loop> {
    let rims = [rim(0.1, true), rim(0.9, false)].into_iter();
    rims.chain(holes.into_iter().map(reversed)).collect()
}

#[test]
fn a_tube_with_many_rows() {
    let rows: Vec<_> = (0..7)
        .map(|i| 0.12 + 0.11 * i as f64)
        .map(|v| (v, v + 0.07))
        .collect();
    for (surface, place) in cylinders() {
        for count in [1, 2, 3, 10] {
            let width = 0.8 * TAU / count as f64;
            let holes = staggered(&rows, count, width, 0.3);
            let area = 4. * TAU * (0.8 - 7. * 0.8 * 0.07);
            let loops: Vec<_> = tube(holes).into_iter().map(place).collect();
            check(&surface, &loops, 2, area);
        }
    }
}

#[test]
fn a_tube_with_a_narrow_way_through() {
    // The rims have samples further apart than the ends of the slot.
    for (surface, place) in cylinders() {
        for (i, gap) in [0.02, 0.05, 0.1, 0.2].into_iter().enumerate() {
            let first = 0.3 + 0.11 * i as f64;
            let slot = rectangle((first, first + TAU - gap), (0.3, 0.7));
            let loops: Vec<_> = tube(vec![slot]).into_iter().map(place).collect();
            check_within(
                0.01,
                &surface,
                &loops,
                2,
                4. * (TAU * 0.8 - (TAU - gap) * 0.4),
            );
        }
    }
}

/// The widest gap in front of a hole may start inside another one.
#[test]
fn a_tube_with_a_hole_behind_another() {
    for (surface, place) in cylinders() {
        for end in [7.1, 7.15, 7.2, 7.3] {
            let holes = [
                rectangle((1.3, 6.8), (0.2, 0.4)),
                rectangle((6.5, end), (0.6, 0.8)),
            ];
            let loops: Vec<_> = tube(holes.into()).into_iter().map(place).collect();
            let cut = 0.2 * (5.5 + end - 6.5);
            check_within(0.01, &surface, &loops, 2, 4. * (TAU * 0.8 - cut));
        }
    }
}

#[test]
fn a_tube_with_slots_around_it() {
    // Steep and flat slots that wind round the tube more than once, and two that interlock.
    let winding = |from: f64, angle: f64, (low, high): (f64, f64), width: f64| {
        let corners = [
            (from, low),
            (from + angle, high),
            (from + angle, high + width),
            (from, low + width),
        ];
        (corners.to_vec(), angle * width)
    };
    let hook = |from: f64, side: f64| {
        let corners = [
            (0., 0.),
            (5., 0.),
            (5., 0.2),
            (4.6, 0.2),
            (4.6, 0.06),
            (0., 0.06),
        ];
        let corners = corners.map(|(u, v)| (from + side * u, 0.5 + side * (v - 0.15)));
        (corners.to_vec(), 5. * 0.06 + 0.4 * 0.14)
    };
    let cases = [
        vec![winding(1., 9., (0.15, 0.75), 0.08)],
        vec![winding(1., -9., (0.15, 0.75), 0.08)],
        vec![winding(0., 14., (0.15, 0.8), 0.05)],
        vec![
            winding(2., 8., (0.15, 0.6), 0.05),
            winding(4.5, 8., (0.15, 0.6), 0.05),
        ],
        vec![hook(0., 1.), hook(7.7, -1.)],
    ];
    for (surface, place) in cylinders() {
        for case in &cases {
            let cut: f64 = case.iter().map(|(_, area)| area).sum();
            let holes = case.iter().map(|(points, _)| {
                // The corners run along the outer side if they enclose a positive area.
                let pairs = (0..points.len()).map(|i| (points[i], points[(i + 1) % points.len()]));
                let area: f64 = pairs.map(|(p, q)| p.0 * q.1 - p.1 * q.0).sum();
                if area > 0. {
                    points.clone()
                } else {
                    reversed(points.clone())
                }
            });
            let loops: Vec<_> = tube(holes.collect()).into_iter().map(place).collect();
            check(&surface, &loops, 2, 4. * (TAU * 0.8 - cut.abs()));
        }
    }
}

#[test]
fn domes_and_cones_with_staggered_holes() {
    let sphere = revolved(upright_arc(0., (-PI / 2., PI / 2.)));
    let (south, north) = sphere.try_range_tuple().0.expect("a bounded meridian");
    let latitude = |v: f64| south + (north - south) * v;
    let zone = |low: f64, high: f64| f64::sin(PI * (high - 0.5)) - f64::sin(PI * (low - 0.5));
    let line = Line(Point3::origin(), Point3::new(2., 0., 2.));
    let cone = revolved(Curve::Line(line));
    // The area of a cone between two slant heights for each unit of the angle.
    let sector = |low: f64, high: f64| (high * high - low * low) * 8. * f64::sqrt(0.5) / 2.;
    for first in [0., 0.4, 2.] {
        for rows in [
            &[(0.3, 0.45), (0.5, 0.65)][..],
            &[(0.2, 0.3), (0.4, 0.5), (0.6, 0.7)],
        ] {
            let holes = staggered(rows, 5, 0.9, first);
            let cut = |area: &dyn Fn(f64, f64) -> f64| -> f64 {
                5. * 0.9 * rows.iter().map(|&(low, high)| area(low, high)).sum::<f64>()
            };
            let holes: Vec<_> = holes
                .into_iter()
                .map(|hole| turned(reversed(hole)))
                .collect();
            let on_sphere =
                |points: &Loop| -> Loop { points.iter().map(|&(u, v)| (latitude(u), v)).collect() };
            let spherical: Vec<_> = holes.iter().map(on_sphere).collect();
            check(&sphere, &spherical, 2, 2. * TAU - cut(&zone));
            for (height, above) in [(0.1, true), (0.85, false)] {
                let rim = on_sphere(&turned(rim(height, above)));
                let (low, high) = if above { (height, 1.) } else { (0., height) };
                let loops = [&[rim], &spherical[..]].concat();
                check(&sphere, &loops, 2, TAU * zone(low, high) - cut(&zone));
            }
            let loops = [&[turned(rim(0.9, false))], &holes[..]].concat();
            check(&cone, &loops, 2, TAU * sector(0., 0.9) - cut(&sector));
        }
    }
}

/// The seam opposite the hole is a circle whose samples are just about close enough.
#[test]
fn a_ring_with_one_hole() {
    let torus = revolved(upright_arc(3., (0., TAU)));
    for seam in [2.6, 2.65, 2.7] {
        let (from, to) = (seam - PI - 0.7, seam - PI + 0.7);
        let hole = turned(reversed(rectangle((1., 1.5), (from, to))));
        let cut = 0.5 * (3. * 1.4 + to.sin() - from.sin());
        check_within(0.01, &torus, &[hole], 0, 3. * TAU * TAU - cut);
    }
}

#[test]
fn rings_with_staggered_holes() {
    let torus = revolved(upright_arc(3., (0., TAU)));
    let strip = |(from, to): (f64, f64)| 3. * (to - from) + to.sin() - from.sin();
    let rows = |count: usize, start: f64, width: f64| -> Vec<(f64, f64)> {
        let step = TAU / count as f64;
        let row = |i: usize| start + step * i as f64;
        (0..count).map(|i| (row(i), row(i) + width)).collect()
    };
    for first in [0., 0.3, 1.] {
        for start in [-0.2, 0.1, 2.] {
            // Every way around the axis is blocked, and a way around the tube is free or not.
            for (rows, width) in [
                (rows(4, start, 1.), 0.7),
                (rows(4, start, 1.2), 0.5),
                (rows(1, start, 1.), 0.9),
            ] {
                let holes = staggered(&rows, 6, width, first);
                let cut: f64 = rows.iter().map(|&row| 6. * width * strip(row)).sum();
                let holes: Vec<_> = holes
                    .into_iter()
                    .map(|hole| turned(reversed(hole)))
                    .collect();
                check_within(0.01, &torus, &holes, 0, 3. * TAU * TAU - cut);
            }
        }
        // Bands that end before the seam around the tube, and beyond it.
        for from in [0.5, 2., 4.] {
            let to = from + 4.;
            let rows = [(from + 0.5, from + 1.5), (from + 2., from + 3.)];
            let holes = staggered(&rows, 6, 0.7, first).into_iter().map(reversed);
            let rims = [rim(from, true), rim(to, false)].into_iter();
            let loops: Vec<_> = rims.chain(holes).map(turned).collect();
            let cut: f64 = rows.iter().map(|&row| 6. * 0.7 * strip(row)).sum();
            check_within(0.01, &torus, &loops, 2, TAU * strip((from, to)) - cut);
        }
    }
}

/// A pipe with a way through its wall at each hole.
#[test]
fn a_pipe_with_staggered_holes_is_closed() {
    let holes = staggered(&[(0.2, 0.4), (0.5, 0.7)], 6, 0.7, 0.2);
    let rims = [rim(0., true), rim(1., false)].into_iter();
    let loops: Vec<_> = rims.chain(holes.into_iter().map(reversed)).collect();
    let [outer, inner] = [1., 0.8].map(|radius| {
        let line = Line(Point3::new(radius, 0., 0.), Point3::new(radius, 0., 4.));
        let point = |(angle, z): (f64, f64)| {
            Point3::new(radius * angle.cos(), radius * angle.sin(), 4. * z)
        };
        let wire = |corners: &Loop| -> Wire {
            let count = corners.len().min(4);
            let vertices = corners[..count].iter().map(|&p| builder::vertex(point(p)));
            let vertices: Vec<_> = vertices.collect();
            let edge = |i: usize| {
                let (from, to) = (corners[i], corners[(i + 1) % corners.len()]);
                let ends = [&vertices[i], &vertices[(i + 1) % count]];
                if from.0 == to.0 {
                    return builder::line(ends[0], ends[1]);
                }
                builder::circle_arc(ends[0], ends[1], point(((from.0 + to.0) / 2., from.1)))
            };
            // The angle is the second parameter of the surface.
            (0..count).map(edge).collect::<Wire>().inverse()
        };
        Face::new(
            loops.iter().map(wire).collect(),
            revolved(Curve::Line(line)),
        )
    });
    let mut shell: Shell = vec![outer.clone(), inner.inverse()].into();
    for (outer, inner) in outer.boundaries().iter().zip(&inner.boundaries()) {
        shell.append(&mut builder::try_wire_homotopy(inner, outer).unwrap());
    }
    let solid = Solid::new(vec![shell]);
    let volume = (1. - 0.64) / 2. * 4. * (TAU - 12. * 0.7 * 0.2);
    for tol in [0.02, 0.005] {
        let mut mesh = solid.triangulation(tol).to_polygon();
        mesh.put_together_same_attrs(1e-7).remove_degenerate_faces();
        assert_eq!(mesh.shell_condition(), ShellCondition::Closed);
        let error = (mesh.volume().abs() - volume).abs() / volume;
        assert!(error < 1.25 * tol, "{tol}: {error}");
    }
}
