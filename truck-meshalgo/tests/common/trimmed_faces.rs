//! Faces with boundaries that are straight in the parameters of flat, periodic and polar surfaces.
#![allow(dead_code)]

use std::f64::consts::{PI, TAU};
use truck_meshalgo::prelude::*;
use truck_modeling::*;

pub const TOL: f64 = 0.002;

/// Corners of a loop in the parameters of a surface, with the face on the left.
pub type Loop = Vec<(f64, f64)>;

/// Puts a loop given by angle and height into the parameters of a surface.
pub type Place = fn(Loop) -> Loop;

pub fn rectangle(u: (f64, f64), v: (f64, f64)) -> Loop {
    vec![(u.0, v.0), (u.1, v.0), (u.1, v.1), (u.0, v.1)]
}

pub fn reversed(mut points: Loop) -> Loop {
    points.reverse();
    points
}

/// A face whose edges are straight in the parameters of `surface`.
pub fn face(surface: &Surface, loops: &[Loop]) -> Face {
    let wire = |corners: &Loop| -> Wire {
        let point = |i: usize| surface.subs(corners[i].0, corners[i].1);
        // The end of a rim is its first vertex one period on.
        let is_rim = point(0).near(&point(corners.len() - 1));
        let count = corners.len() - usize::from(is_rim);
        let vertices: Vec<_> = (0..count).map(|i| builder::vertex(point(i))).collect();
        let edge = |i: usize| {
            let ends = [corners[i], corners[(i + 1) % corners.len()]];
            let line = BSplineCurve::new(
                KnotVec::bezier_knot(1),
                ends.map(|(u, v)| Point2::new(u, v)).to_vec(),
            );
            let curve = PCurve::new(line, surface.clone()).to_same_geometry();
            Edge::new(&vertices[i], &vertices[(i + 1) % count], curve)
        };
        (0..count).map(edge).collect()
    };
    Face::new(loops.iter().map(wire).collect(), surface.clone())
}

pub fn mesh_area(mesh: &PolygonMesh) -> f64 {
    let areas = mesh.faces().triangle_iter().map(|triangle| {
        let [a, b, c] = triangle.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    areas.sum()
}

/// The areas of every kind of mesh of `face`.
pub fn mesh_areas(face: &Face) -> [(&'static str, Option<f64>); 4] {
    let shell: Shell = vec![face.clone()].into();
    let compressed = shell.compress();
    [
        ("shell", shell.triangulation(TOL)[0].surface()),
        ("robust shell", shell.robust_triangulation(TOL)[0].surface()),
        (
            "compressed",
            compressed.triangulation(TOL).faces[0].surface.clone(),
        ),
        (
            "robust compressed",
            compressed.robust_triangulation(TOL).faces[0]
                .surface
                .clone(),
        ),
    ]
    .map(|(name, mesh)| (name, mesh.map(|mesh| mesh_area(&mesh))))
}

pub fn revolved(curve: Curve) -> Surface {
    let surface = RevolutedCurve::by_revolution(curve, Point3::origin(), Vector3::unit_z());
    Surface::RevolutedCurve(Processor::new(surface))
}

/// An arc of the unit circle around `center` in the xz plane.
pub fn upright_arc(center: f64, range: (f64, f64)) -> Curve {
    let upright =
        Matrix4::from_translation(center * Vector3::unit_x()) * Matrix4::from_angle_x(Rad(PI / 2.));
    let arc = TrimmedCurve::new(UnitCircle::new(), range);
    Curve::Conic(Processor::new(arc).transformed(upright))
}

/// Swaps the parameters for a surface of revolution, whose angle is the second one.
pub fn turned(points: Loop) -> Loop { reversed(points.into_iter().map(|(u, v)| (v, u)).collect()) }

/// A boundary all the way around at the height `v`, with the face above or below it.
pub fn rim(v: f64, face_above: bool) -> Loop {
    let rim = (0..=4).map(|i| (TAU * i as f64 / 4., v)).collect();
    match face_above {
        true => rim,
        false => reversed(rim),
    }
}
