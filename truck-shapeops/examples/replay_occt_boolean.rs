//! Replay newline-delimited cases from scripts/occt_boolean.py on stdin.
#[path = "../tests/common/mod.rs"]
mod common;

use common::modeling::*;
use serde_json::Value;
use std::{
    collections::HashMap,
    f64::consts::TAU,
    io::{self, BufRead},
};
use truck_base::diagnostics::Diagnostic;
use truck_meshalgo::prelude::{MeshableShape, MeshedShape};
use truck_modeling::*;
use truck_shapeops::{try_and, try_or, try_subtract};

fn point(p: &[f64]) -> Point3 { Point3::new(p[0], p[1], p[2]) }
fn vector(p: &[f64]) -> Vector3 { point(p).to_vec() }

fn outline(p: &[f64], curved: bool) -> Wire {
    let width = if curved { 6 } else { 3 };
    let v: Vec<_> = p
        .chunks_exact(width)
        .map(|p| builder::vertex(point(p)))
        .collect();
    (0..v.len())
        .map(|i| {
            let (a, b) = (&v[i], &v[(i + 1) % v.len()]);
            if curved {
                let mid = point(&p[3 + width * i..]);
                if !mid.near(&a.point().midpoint(b.point())) {
                    return builder::circle_arc(a, b, mid);
                }
            }
            builder::line(a, b)
        })
        .collect()
}

fn prism(p: &[f64], curved: bool) -> Solid {
    let direction = vector(p);
    let wire = outline(&p[3..], curved);
    let mut face: Face = builder::try_attach_plane(&[wire]).unwrap();
    if face.oriented_surface().normal(0., 0.).dot(direction) < 0. {
        face.invert();
    }
    builder::tsweep(&face, direction)
}

fn revol(p: &[f64], curved: bool, patches: usize) -> Solid {
    let (origin, d) = (point(p), vector(&p[3..]).normalize());
    let mut profile = outline(&p[7..], curved);
    let axial = |v: &Vertex| (v.point() - origin).cross(d).magnitude() < TOLERANCE;
    if let Some(i) = profile
        .iter()
        .position(|e| axial(e.front()) && axial(e.back()))
    {
        assert_eq!(p[6].abs(), 360.);
        profile.rotate_left(i);
        profile.pop_front();
        if (profile.front_vertex().unwrap().point() - profile.back_vertex().unwrap().point()).dot(d)
            < 0.
        {
            profile.invert();
        }
        return Solid::new(vec![builder::cone(&profile, d, Rad(TAU), 4)]);
    }
    let tangent = d.cross(profile.front_vertex().unwrap().point() - origin) * p[6].signum();
    let mut face: Face = builder::try_attach_plane(&[profile]).unwrap();
    if face.oriented_surface().normal(0., 0.).dot(tangent) < 0. {
        face.invert();
    }
    builder::rsweep(&face, origin, d, Deg(p[6]), patches)
}

fn torus(major: f64, minor: f64) -> Solid {
    let profile: Wire = primitive::circle(
        Point3::new(major + minor, 0., 0.),
        Point3::new(major, 0., 0.),
        Vector3::unit_y(),
        4,
    );
    let shell: Shell = builder::rsweep(&profile, Point3::origin(), Vector3::unit_z(), Rad(TAU), 4);
    Solid::new(vec![shell])
}

fn cone(p: &[f64]) -> Solid {
    let [r, s, h] = [p[0], p[1], p[2]];
    let bottom = builder::vertex(Point3::new(r, 0., 0.));
    let top = builder::vertex(Point3::new(s, 0., h));
    let generator = builder::line(&top, &bottom);
    let z = Vector3::unit_z();
    let mut shell: Shell = if r == 0. || s == 0. {
        let edge = if s == 0. {
            generator
        } else {
            generator.inverse()
        };
        let mut shell: Shell = builder::cone(&Wire::from(vec![edge]), z, Rad(TAU), 4);
        if r == 0. {
            for face in shell.iter_mut() {
                face.invert();
            }
        }
        shell
    } else {
        builder::rsweep(&generator, Point3::origin(), z, Rad(TAU), 4)
    };
    for w in shell.extract_boundaries() {
        shell.push(builder::try_attach_plane(&[w.inverse()]).unwrap());
    }
    Solid::new(vec![shell])
}

fn check(result: &Solid, volume: f64, genera: &[usize], area: f64, tol: f64) {
    common::assert_solid(result, volume, genera, tol);
    let mesh = result.triangulation(tol);
    assert!(
        mesh.face_iter().all(|f| f.surface().is_some()),
        "missing mesh"
    );
    let measured = common::surface_area(&mesh.to_polygon());
    assert!(
        (measured - area).abs() <= area * 0.002 + TOLERANCE,
        "area {measured}, expected {area}"
    );
}

type Step = (String, String, Vec<String>, Vec<f64>);

fn replay(case: Value) -> std::result::Result<(), Diagnostic> {
    let steps: Vec<Step> = serde_json::from_value(case["steps"].clone()).unwrap();
    let area = case["area"].as_f64().unwrap();
    let volume = case["volume"].as_f64().unwrap();
    let genera: Vec<usize> = serde_json::from_value(case["genera"].clone()).unwrap();
    let tol = (area.sqrt() * 0.0001).clamp(0.00025, 0.05);
    let mut shapes = HashMap::<String, Solid>::new();
    for (op, name, args, p) in steps {
        let a = || &shapes[&args[0]];
        let b = || &shapes[&args[1]];
        let solid: Solid = match op.as_str() {
            "box" => {
                let o = if p.len() == 6 {
                    point(&p)
                } else {
                    Point3::origin()
                };
                cuboid(o, o + vector(&p[p.len() - 3..]))
            }
            "psphere" => sphere(Point3::origin(), p[0]),
            "pcone" => cone(&p),
            "ptorus" => torus(p[0], p[1]),
            "pcylinder" => cylinder(Point3::origin(), Vector3::unit_z(), p[0], p[1]),
            "disk" => {
                let d = vector(&p[3..]);
                cylinder(point(&p), d.normalize(), p[6], d.magnitude())
            }
            "prism" | "arcprism" => prism(&p, op == "arcprism"),
            "clip" => {
                let mut plane = Plane::new(point(&p), point(&p[3..]), point(&p[6..]));
                let positive = (point(&p[9..]) - plane.origin()).dot(plane.normal()) > 0.;
                if positive != (p[12] != 0.) {
                    plane.invert();
                }
                let [shell] = a().boundaries().as_slice() else {
                    panic!("expected one shell")
                };
                Solid::new(truck_shapeops::try_split_shell_by_plane(shell, plane, tol)?.negative)
            }
            "placed_cylinder" => {
                let (o, d, x) = (
                    point(&p),
                    vector(&p[3..]).normalize(),
                    vector(&p[6..]).normalize(),
                );
                let rim: Wire = primitive::circle(o + p[9] * x, o, d, 2);
                let face: Face = builder::try_attach_plane(&[rim]).unwrap();
                builder::tsweep(&face, p[10] * d)
            }
            "trotate" => builder::rotated(
                a(),
                point(&p),
                vector(&p[3..]).normalize(),
                Deg(p[6]).into(),
            ),
            "ttranslate" => builder::translated(a(), vector(&p)),
            "nurbsconvert" => nurbs_box(a()),
            "copy" => a().mapped(|p| *p, Clone::clone, Clone::clone),
            "revol" | "arcrevol" => revol(&p, op == "arcrevol", 3),
            "fillet" => {
                let (v, w) = (point(&p[1..]), point(&p[4..]));
                let edge = a()
                    .edge_iter()
                    .find(|e| {
                        let (l, r) = (e.front().point(), e.back().point());
                        (l.near(&v) && r.near(&w)) || (l.near(&w) && r.near(&v))
                    })
                    .unwrap();
                truck_shapeops::fillet::try_fillet_solid_edges(a(), &[edge.id()], p[0], tol)?.solid
            }
            "cavity" => {
                let parts = truck_shapeops::try_solid_components(a(), tol)?;
                assert_eq!(parts.len(), 1);
                let [_, shell] = parts[0].boundaries().as_slice() else {
                    panic!("expected one cavity")
                };
                let mut result = Solid::new(vec![shell.clone()]);
                result.not();
                result
            }
            "single" => {
                assert_eq!(truck_shapeops::try_solid_components(a(), tol)?.len(), 1);
                a().clone()
            }
            "bfuse" => try_or(a(), b(), tol)?,
            "bcut" => try_subtract(a(), b(), tol)?,
            "bcommon" => try_and(a(), b(), tol)?,
            _ => panic!("unsupported step {op}"),
        };
        assert!(
            solid.is_geometric_consistent(),
            "inconsistent geometry after {op}"
        );
        shapes.insert(name, solid);
    }
    let result = &shapes["result"];
    check(result, volume, &genera, area, tol);
    Ok(())
}

fn main() {
    let mut count = 0;
    let mut failed = 0;
    for line in io::stdin().lock().lines() {
        let case: Value = serde_json::from_str(&line.unwrap()).unwrap();
        let id = case["id"].as_str().unwrap().to_owned();
        count += 1;
        match std::panic::catch_unwind(|| replay(case)) {
            Ok(Ok(())) => continue,
            Ok(Err(error)) => eprintln!("FAILED {id} {:?} in {}", error.code, error.stage),
            Err(_) => eprintln!("FAILED {id}"),
        }
        failed += 1;
    }
    eprintln!("{} of {count} passed", count - failed);
    if count == 0 || failed != 0 {
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn revolved_slot_on_a_box_face() {
        // bcut_simple/G6 rotates a rounded slot about an axis above the stock.
        let profile = [
            0., 0., 50., 0., 1., 0., 360., 50., 20., 40., 50., 45., 40., 50., 70., 40., 40., 80.,
            40., 30., 70., 40., 30., 45., 40., 30., 20., 40., 40., 10., 40.,
        ];
        let mut failures = Vec::new();
        for patches in [2, 3, 4, 5, 6, 8] {
            let outcome = std::panic::catch_unwind(|| {
                let stock = cuboid(Point3::origin(), Point3::new(100., 100., 40.));
                let cutter = revol(&profile, true, patches);
                let tol = 41187.4f64.sqrt() * 0.0001;
                let cut = try_subtract(&stock, &cutter, tol).unwrap();
                check(&cut, 330656.7793183683, &[1], 41187.4, tol);
            });
            if outcome.is_err() {
                failures.push(patches);
            }
        }
        assert!(failures.is_empty(), "failed with {failures:?} patches");
    }

    #[test]
    fn ring() { common::assert_solid(&torus(4., 1.), 2. * TAU * TAU, &[1], 0.005); }
    // boptuc_simple/ZG4 previously collapsed a short section edge.
    #[test]
    fn rotated_frustum_preserves_the_two_side_sections() {
        let p = Point3::new(2., 0., 0.);
        let frustum = builder::translated(&cone(&[3., 2., 4.]), p.to_vec());
        let frustum = builder::rotated(&frustum, p, Vector3::unit_z(), Deg(30.).into());
        let stock = cuboid(Point3::origin(), Point3::new(4., 4., 4.));
        let tol = 96.1059f64.sqrt() * 0.0001;
        let cut = try_subtract(&frustum, &stock, tol).unwrap();
        common::assert_solid(&cut, 44.56074371718726, &[0], tol);
        let area = common::surface_area(&cut.triangulation(tol).to_polygon());
        assert!((area - 96.1059).abs() < 0.002 * 96.1059);
    }
    #[test]
    fn frusta_and_poles() {
        for (r, s) in [(1., 2.), (0., 1.), (1., 0.)] {
            common::assert_solid(
                &cone(&[r, s, 6.]),
                TAU * (r * r + r * s + s * s),
                &[0],
                0.001,
            );
        }
    }
}
