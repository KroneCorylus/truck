//! Shells of three faces around one corner, with a free boundary, and measures of their blends.
#![allow(dead_code)]

use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_topology::shell::ShellCondition;

pub const TOL: f64 = 1e-3;

pub const LENGTH: f64 = 2.;

/// Three edges leave the origin in the directions `axes`. Face `i` lies between the other two
/// edges, and face 0 goes round the outside of its edges if the corner is `reentrant`.
#[derive(Clone, Copy, Debug)]
pub struct Corner {
    pub axes: [[f64; 3]; 3],
    pub reentrant: bool,
    /// Bilinear splines that end at the edges of the faces, instead of planes.
    pub splines: bool,
}

pub const SQUARE: [[f64; 3]; 3] = [[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]];

pub const OBLIQUE: [[f64; 3]; 3] = [[0.2, -0.1, 1.], [1., 0.1, 0.2], [-0.3, 1., -0.1]];

pub fn corners(reentrant: bool) -> Vec<Corner> {
    let shapes = [
        (SQUARE, false),
        (SQUARE, true),
        (OBLIQUE, false),
        (OBLIQUE, true),
    ];
    let corner = |(axes, splines)| Corner {
        axes,
        reentrant,
        splines,
    };
    shapes.map(corner).to_vec()
}

/// A point in the coordinates along the three axes, which need not be perpendicular.
pub type Place = [f64; 3];

pub fn place(entries: &[(usize, f64)]) -> Place {
    let mut place = [0.; 3];
    entries.iter().for_each(|&(i, x)| place[i] = x);
    place
}

impl Corner {
    pub fn axis(&self, i: usize) -> Vector3 { Vector3::from(self.axes[i]).normalize() }

    pub fn point(&self, place: Place) -> Point3 {
        Point3::from_vec((0..3).map(|i| self.axis(i) * place[i]).sum())
    }

    /// Outline of face `f`, out along edge `f + 1` and back along edge `f + 2`.
    pub fn outline(&self, f: usize) -> Vec<Place> {
        let l = LENGTH;
        let corners: &[_] = if f == 0 && self.reentrant {
            &[(0., 0.), (l, 0.), (l, -l), (-l, -l), (-l, l), (0., l)]
        } else {
            &[(0., 0.), (l, 0.), (l, l), (0., l)]
        };
        let corner = |&(a, b): &(f64, f64)| place(&[((f + 1) % 3, a), ((f + 2) % 3, b)]);
        corners.iter().map(corner).collect()
    }

    /// The shell and its three inner edges, away from the corner.
    pub fn build(&self) -> (Shell, [Edge; 3]) {
        let mut vertices: Vec<Vertex> = Vec::new();
        let mut edges: Vec<Edge> = Vec::new();
        let mut vertex = |place: &Place| {
            let point = self.point(*place);
            let known = vertices.iter().find(|v| v.point().near(&point)).cloned();
            known.unwrap_or_else(|| {
                vertices.push(Vertex::new(point));
                vertices[vertices.len() - 1].clone()
            })
        };
        let mut faces = Vec::new();
        for f in 0..3 {
            let corners: Vec<_> = self.outline(f).iter().map(&mut vertex).collect();
            let n = corners.len();
            let side = |i: usize| {
                let (from, to) = (&corners[i], &corners[(i + 1) % n]);
                let known = edges.iter().find(|e| e.front() == to && e.back() == from);
                known.map(Edge::inverse).unwrap_or_else(|| {
                    edges.push(builder::line(from, to));
                    edges[edges.len() - 1].clone()
                })
            };
            let wire: Wire = (0..n).map(side).collect();
            let [a, b] = [(f + 1) % 3, (f + 2) % 3].map(|i| self.axis(i) * LENGTH);
            let outside = f == 0 && self.reentrant;
            let at = |u: f64, v: f64| Point3::from_vec(a * u + b * v);
            let mut surface = if self.splines {
                let start = if outside { -1. } else { 0. };
                let poles = [start, 1.].map(|u| vec![at(u, start), at(u, 1.)]);
                let knots = KnotVec::bezier_knot(1);
                BSplineSurface::new((knots.clone(), knots), poles.to_vec()).into()
            } else {
                Surface::Plane(Plane::new(at(0., 0.), at(1., 0.), at(0., 1.)))
            };
            if outside {
                surface.invert();
            }
            faces.push(Face::new(vec![wire], surface));
        }
        let shell = Shell::from(faces);
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        let inner = [0, 1, 2].map(|i| {
            let ends = [[0.; 3], place(&[(i, LENGTH)])].map(|place| self.point(place));
            let is = |v: &Vertex, p: Point3| v.point().near(&p);
            let found = edges.iter().find_map(|e| {
                let forward = is(e.front(), ends[0]) && is(e.back(), ends[1]);
                let backward = is(e.back(), ends[0]) && is(e.front(), ends[1]);
                forward.then(|| e.clone()).or(backward.then(|| e.inverse()))
            });
            found.unwrap()
        });
        (shell, inner)
    }
}

/// A cube without its bottom, standing on `z = 0` in the positive octant. The top comes first, then
/// the sides `y = 0`, `x = LENGTH`, `y = LENGTH` and `x = 0`.
pub fn open_box() -> Shell {
    let corner = builder::vertex(Point3::new(0., 0., LENGTH));
    let edge = builder::tsweep(&corner, LENGTH * Vector3::unit_x());
    let top = builder::tsweep(&edge, LENGTH * Vector3::unit_y());
    let cube: Solid = builder::tsweep(&top, -LENGTH * Vector3::unit_z());
    let middles = [
        [1., 1., 2.],
        [1., 0., 1.],
        [2., 1., 1.],
        [1., 2., 1.],
        [0., 1., 1.],
    ];
    let side = |middle: [f64; 3]| {
        let on = |face: &&Face| {
            let surface = face.oriented_surface();
            surface
                .search_parameter(Point3::from(middle), None, 100)
                .is_some()
        };
        cube.boundaries()[0].iter().find(on).unwrap().clone()
    };
    middles.map(side).to_vec().into()
}

pub fn edge_between(shell: &Shell, ends: [[f64; 3]; 2]) -> Edge {
    let on = |v: &Vertex| ends.iter().any(|&p| v.point().near(&Point3::from(p)));
    shell
        .edge_iter()
        .find(|e| on(e.front()) && on(e.back()))
        .unwrap()
}

/// Setbacks of the chamfer on edge `i`, on the faces `i + 1` and `i + 2`.
pub type Sizes = [Option<[f64; 2]>; 3];

/// The chamfers of `sizes` on a shell. The first length of a chord lies on the face that runs along
/// the edge.
pub fn chamfers(shell: &Shell, edges: &[Edge; 3], sizes: Sizes) -> Vec<(Edge, ChamferSize)> {
    let chamfer = |i: usize| {
        let [near, far] = sizes[i]?;
        let boundary = shell[(i + 1) % 3]
            .edge_iter()
            .find(|e| e.id() == edges[i].id())?;
        let along = boundary.front() == edges[i].front();
        let chords = if along { (near, far) } else { (far, near) };
        Some((edges[i].clone(), ChamferSize::Chords(chords.0, chords.1)))
    };
    (0..3).filter_map(chamfer).collect()
}

/// The chamfered shell and its inverse, with the edges given in both directions and orders. The
/// bevels are put back in the order of the edges.
pub fn each_way(shell: &Shell, edges: &[Edge; 3], sizes: Sizes) -> Vec<(bool, Shell)> {
    let inverse: Shell = shell.face_iter().map(Face::inverse).collect();
    let mut results = Vec::new();
    for (inverted, shell) in [(false, shell), (true, &inverse)] {
        let request = chamfers(shell, edges, sizes);
        let reversed = chamfers(shell, &edges.each_ref().map(Edge::inverse), sizes);
        let result = try_chamfer_shell_edges(shell, &request, TOL);
        results.push((
            inverted,
            result.unwrap_or_else(|e| panic!("{sizes:?} {inverted}: {e}")),
        ));
        let reversed: Vec<_> = reversed.into_iter().rev().collect();
        let result = try_chamfer_shell_edges(shell, &reversed, TOL);
        let mut result = result.unwrap_or_else(|e| panic!("{sizes:?} {inverted}: {e}"));
        result[3..3 + reversed.len()].reverse();
        results.push((inverted, result));
    }
    results
}

pub fn is_manifold(shell: &Shell) -> bool {
    shell.shell_condition() == ShellCondition::Oriented
        && shell.is_connected()
        && shell.singular_vertices().is_empty()
        && shell.is_geometric_consistent()
        && shell.extract_boundaries().len() == 1
}

pub fn facets(mesh: PolygonMesh) -> Vec<[Point3; 3]> {
    let corners = |t: [StandardVertex; 3]| t.map(|v| mesh.positions()[v.pos]);
    mesh.faces().triangle_iter().map(corners).collect()
}

pub fn face_areas(shell: &Shell) -> Vec<f64> {
    let meshes = shell.triangulation(1e-5);
    meshes
        .iter()
        .map(|face| size(&facets(face.surface().unwrap())))
        .collect()
}

pub fn area(triangles: &[[Point3; 3]]) -> Vector3 {
    let area = |[a, b, c]: &[Point3; 3]| (b - a).cross(c - a) / 2.;
    triangles.iter().map(area).sum()
}

pub fn size(triangles: &[[Point3; 3]]) -> f64 {
    triangles.iter().map(|t| area(&[*t]).magnitude()).sum()
}

/// The bilinear face between four corners.
pub fn ruled([a, b, c, d]: [Point3; 4]) -> Vec<[Point3; 3]> {
    const N: usize = 64;
    let at = |i: usize, j: usize| {
        let (u, v) = (i as f64 / N as f64, j as f64 / N as f64);
        let [near, far] = [(a, b), (d, c)].map(|(p, q)| p + (q - p) * u);
        near + (far - near) * v
    };
    let cell = |k: usize| {
        let (i, j) = (k / N, k % N);
        let [p, q, r, s] = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
        [[p, q, r], [p, r, s]]
    };
    (0..N * N).flat_map(cell).collect()
}

pub fn integrate(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 4000;
    let step = (b - a) / N as f64;
    (0..N).map(|i| f(a + (i as f64 + 0.5) * step)).sum::<f64>() * step
}

/// Gives a straight edge an intersection curve that has no point in `gap`, a part of its range
/// from 0 to 1, because its leader stands still there. Elsewhere it runs along the edge.
pub fn break_edge(edge: &Edge, gap: [f64; 2]) {
    const RAMP: f64 = 1. / 131072.;
    let (from, to) = (edge.absolute_front().point(), edge.absolute_back().point());
    let along = to - from;
    let stop = (gap[0] + gap[1]) / 2.;
    let in_gap = |t: f64| gap[0] <= t && t <= gap[1];
    let point = |t: f64| from + along * if in_gap(t) { stop } else { t };
    let mut cuts = vec![0., gap[0] - RAMP, gap[0], gap[1], gap[1] + RAMP, 1.];
    cuts.retain(|t| (0. ..=1.).contains(t));
    cuts.dedup();
    let mut poles = vec![point(0.)];
    for cut in cuts.windows(2) {
        let beside = cut.iter().any(|&t| in_gap(t));
        let middle = if beside { stop } else { (cut[0] + cut[1]) / 2. };
        poles.extend([from + along * middle, point(cut[1])]);
    }
    let inner = cuts[1..cuts.len() - 1].iter().flat_map(|&t| [t; 2]);
    let knots: Vec<_> = [0.; 3].into_iter().chain(inner).chain([1.; 3]).collect();
    let leader = BSplineCurve::new(KnotVec::from(knots), poles);
    let axis = [Vector3::unit_x(), Vector3::unit_y()][usize::from(along.y.abs() < 1e-9)];
    let across = along.cross(axis);
    let [first, second] =
        [across, along.cross(across)].map(|v| Plane::new(from, to, from + v).into());
    let curve: Curve = IntersectionCurve::new(first, second, leader).into();
    assert!(gap.iter().all(|&t| curve.try_subs(t).is_none()));
    assert!([0.3, 0.8]
        .iter()
        .all(|&t| in_gap(t) || curve.try_subs(t).is_some()));
    edge.set_curve(curve);
}
