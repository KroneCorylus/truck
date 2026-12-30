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

fn prism(p: &[f64]) -> Solid {
    let direction = vector(p);
    let v: Vec<_> = p[3..]
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| builder::vertex(point(p)))
        .collect();
    let wire: Wire = (0..v.len())
        .map(|i| builder::line(&v[i], &v[(i + 1) % v.len()]))
        .collect();
    let mut face: Face = builder::try_attach_plane(&[wire]).unwrap();
    if face.oriented_surface().normal(0., 0.).dot(direction) < 0. {
        face.invert();
    }
    builder::tsweep(&face, direction)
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
            "prism" => prism(&p),
            "trotate" => builder::rotated(
                a(),
                point(&p),
                vector(&p[3..]).normalize(),
                Deg(p[6]).into(),
            ),
            "ttranslate" => builder::translated(a(), vector(&p)),
            "nurbsconvert" => nurbs_box(a()),
            "copy" => a().mapped(|p| *p, Clone::clone, Clone::clone),
            "single" => {
                assert_eq!(a().boundaries().len(), 1);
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
    common::assert_solid(result, volume, &genera, tol);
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
    fn ring() { common::assert_solid(&torus(4., 1.), 2. * TAU * TAU, &[1], 0.005); }
    // boptuc_simple/ZG4 coalesces both vertices of a short edge.
    #[test]
    fn collapsed_intersection_edge_is_diagnosed() {
        let p = Point3::new(2., 0., 0.);
        let frustum = builder::translated(&cone(&[3., 2., 4.]), p.to_vec());
        let frustum = builder::rotated(&frustum, p, Vector3::unit_z(), Deg(30.).into());
        let stock = cuboid(Point3::origin(), Point3::new(4., 4., 4.));
        let error = try_subtract(&frustum, &stock, 96.1059f64.sqrt() * 0.0001).unwrap_err();
        assert_eq!(
            error.code,
            truck_base::diagnostics::Code::IntersectionFailed
        );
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
