#![allow(clippy::many_single_char_names)]
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};

use super::*;
use crate::profile::{self, Stage};
use rustc_hash::FxHashMap as HashMap;
use truck_base::cgmath64::*;
use truck_geometry::prelude::*;
use truck_meshalgo::prelude::*;
use truck_topology::{Vertex, *};

type PolylineCurve = truck_meshalgo::prelude::PolylineCurve<Point3>;

/// Which set operations keep a piece of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapesOpStatus {
    Unknown,
    And,
    Or,
    /// The overlap of two coincident faces whose outward normals agree: kept by both operations.
    Both,
    /// A copy of an overlap that is dropped by both operations.
    Neither,
}

impl ShapesOpStatus {
    /// The status seen from the other side of a boundary. The far side of a coincident overlap
    /// is undetermined.
    fn not(self) -> Self {
        match self {
            Self::And => Self::Or,
            Self::Or => Self::And,
            Self::Unknown | Self::Both | Self::Neither => Self::Unknown,
        }
    }

    /// The status of the region across a new cut edge, given the status `prev` the region had.
    /// A transversal cut swaps inside and outside; the boundary of a coincident overlap tells
    /// nothing about the region beyond it.
    fn across(self, prev: Self) -> Self {
        match self {
            Self::Both | Self::Neither => prev,
            _ => self.not(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct BoundaryWire<P, C> {
    wire: Wire<P, C>,
    status: ShapesOpStatus,
}

impl<P, C> BoundaryWire<P, C> {
    #[inline(always)]
    pub fn new(wire: Wire<P, C>, status: ShapesOpStatus) -> Self { Self { wire, status } }
    #[inline(always)]
    pub fn status(&self) -> ShapesOpStatus { self.status }
    #[inline(always)]
    pub fn invert(&mut self) {
        self.wire.invert();
        self.status = self.status.not();
    }
    #[inline(always)]
    pub fn inverse(&self) -> Self {
        Self {
            wire: self.wire.inverse(),
            status: self.status.not(),
        }
    }
}

impl ShapesOpStatus {
    fn from_is_curve<C, S0, S1>(curve: &IntersectionCurve<C, S0, S1>) -> Option<ShapesOpStatus>
    where
        C: ParametricCurve3D + BoundedCurve,
        S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
        S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>, {
        let (t0, t1) = curve.range_tuple();
        let t = (t0 + t1) / 2.0;
        let (_, pt0, pt1) = curve.search_triple(t, 100)?;
        let der = curve.leader().der(t);
        let normal0 = curve.surface0().normal(pt0[0], pt0[1]);
        let normal1 = curve.surface1().normal(pt1[0], pt1[1]);
        match normal0.cross(der).dot(normal1) > 0.0 {
            true => Some(ShapesOpStatus::Or),
            false => Some(ShapesOpStatus::And),
        }
    }
}

impl<P, C> std::ops::Deref for BoundaryWire<P, C> {
    type Target = Wire<P, C>;
    #[inline(always)]
    fn deref(&self) -> &Self::Target { &self.wire }
}

impl<P, C> std::ops::DerefMut for BoundaryWire<P, C> {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut Self::Target { &mut self.wire }
}

#[derive(Clone, Debug)]
pub struct Loops<P, C>(Vec<BoundaryWire<P, C>>);
#[derive(Clone, Debug)]
pub struct LoopsStore<P, C>(Vec<Loops<P, C>>);

impl<P, C> std::ops::Deref for Loops<P, C> {
    type Target = Vec<BoundaryWire<P, C>>;
    #[inline(always)]
    fn deref(&self) -> &Self::Target { &self.0 }
}

impl<P, C> std::ops::DerefMut for Loops<P, C> {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut Self::Target { &mut self.0 }
}

impl<P, C> std::ops::Deref for LoopsStore<P, C> {
    type Target = Vec<Loops<P, C>>;
    #[inline(always)]
    fn deref(&self) -> &Self::Target { &self.0 }
}

impl<P, C> std::ops::DerefMut for LoopsStore<P, C> {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut Self::Target { &mut self.0 }
}

impl<P, C> FromIterator<BoundaryWire<P, C>> for Loops<P, C> {
    #[inline(always)]
    fn from_iter<I: IntoIterator<Item = BoundaryWire<P, C>>>(iter: I) -> Self {
        Self(Vec::from_iter(iter))
    }
}

impl<'a, P, C, S> From<&'a Face<P, C, S>> for Loops<P, C> {
    #[inline(always)]
    fn from(face: &'a Face<P, C, S>) -> Loops<P, C> {
        face.absolute_boundaries()
            .iter()
            .map(|wire| BoundaryWire::new(wire.clone(), ShapesOpStatus::Unknown))
            .collect()
    }
}

impl<'a, P: 'a, C: 'a, S: 'a> FromIterator<&'a Face<P, C, S>> for LoopsStore<P, C> {
    fn from_iter<I: IntoIterator<Item = &'a Face<P, C, S>>>(iter: I) -> Self {
        Self(iter.into_iter().map(Loops::from).collect())
    }
}

impl<'a, P, C> IntoIterator for &'a LoopsStore<P, C> {
    type Item = <&'a Vec<Loops<P, C>> as IntoIterator>::Item;
    type IntoIter = <&'a Vec<Loops<P, C>> as IntoIterator>::IntoIter;
    fn into_iter(self) -> Self::IntoIter { self.0.iter() }
}

#[derive(Clone, Debug, Copy, PartialEq)]
enum ParameterKind {
    Front,
    Back,
    Inner(f64),
}

impl ParameterKind {
    fn try_new(t: f64, (t0, t1): (f64, f64)) -> Option<ParameterKind> {
        if t0.near2(&t) {
            Some(ParameterKind::Front)
        } else if t1.near2(&t) {
            Some(ParameterKind::Back)
        } else if t0 < t && t < t1 {
            Some(ParameterKind::Inner(t))
        } else {
            None
        }
    }
}

impl<P: Copy + Tolerance + MetricSpace<Metric = f64>, C: Clone> Loops<P, C> {
    fn search_parameter(&self, pt: P) -> Option<(usize, usize, ParameterKind)>
    where C: BoundedCurve<Point = P> + SearchNearestParameter<D1, Point = P> {
        self.search_parameter_with_tolerance(pt, BOOLEAN_IDENTITY)
    }

    fn search_parameter_with_tolerance(
        &self,
        pt: P,
        tolerance: f64,
    ) -> Option<(usize, usize, ParameterKind)>
    where
        C: BoundedCurve<Point = P> + SearchNearestParameter<D1, Point = P>,
    {
        self.iter()
            .enumerate()
            .flat_map(|(i, wire)| wire.iter().enumerate().map(move |(j, edge)| (i, j, edge)))
            .find_map(|(i, j, edge)| {
                let kind = if pt.distance(edge.absolute_front().point()) <= tolerance {
                    ParameterKind::Front
                } else if pt.distance(edge.absolute_back().point()) <= tolerance {
                    ParameterKind::Back
                } else {
                    let curve = edge.curve();
                    let t = curve.search_nearest_parameter(pt, None, 1)?;
                    if curve.subs(t).distance2(pt) > tolerance * tolerance {
                        return None;
                    }
                    ParameterKind::try_new(t, curve.range_tuple())?
                };
                Some((i, j, kind))
            })
    }

    fn change_vertex(
        &mut self,
        old_vertex: &Vertex<P>,
        new_vertex: &Vertex<P>,
        emap: &mut HashMap<EdgeID<C>, Edge<P, C>>,
    ) -> Option<()> {
        if old_vertex == new_vertex {
            return Some(());
        }
        self.iter_mut()
            .flat_map(|wire| wire.iter_mut())
            .try_for_each(|edge| {
                if (edge.absolute_front() == old_vertex && edge.absolute_back() == new_vertex)
                    || (edge.absolute_back() == old_vertex && edge.absolute_front() == new_vertex)
                {
                    return None;
                }
                let mut new_edge = if edge.absolute_front() == old_vertex {
                    emap.entry(edge.id()).or_insert_with(|| {
                        Edge::new(new_vertex, edge.absolute_back(), edge.curve())
                    })
                } else if edge.absolute_back() == old_vertex {
                    emap.entry(edge.id()).or_insert_with(|| {
                        Edge::new(edge.absolute_front(), new_vertex, edge.curve())
                    })
                } else {
                    return Some(());
                }
                .clone();
                if !edge.orientation() {
                    new_edge.invert();
                }
                // Remove the edge from the HashMap when it is no longer there because ID reassignment will occur.
                if edge.count() == 1 {
                    emap.remove(&edge.id());
                }
                *edge = new_edge;
                Some(())
            })
    }

    fn swap_edge_into_wire(&mut self, edge_id: EdgeID<C>, new_wire: &Wire<P, C>) {
        self.iter_mut().for_each(|wire| {
            let mut iter = wire.iter().enumerate();
            if let Some((idx, edge)) = iter.find(|(_, edge)| edge.id() == edge_id) {
                if edge.orientation() {
                    wire.swap_edge_into_wire(idx, new_wire.clone());
                } else {
                    wire.swap_edge_into_wire(idx, new_wire.inverse());
                }
            }
        });
    }

    #[inline(always)]
    fn add_independent_loop(&mut self, r#loop: BoundaryWire<P, C>) {
        self.push(r#loop.inverse());
        self.push(r#loop);
    }

    fn add_edge(
        &mut self,
        edge0: Edge<P, C>,
        status: ShapesOpStatus,
        normal: impl Fn(P) -> Option<Vector3>,
    ) -> Option<[Option<(usize, usize)>; 2]>
    where
        P: std::ops::Sub<P, Output = Vector3>,
        C: BoundedCurve<Point = P, Vector = Vector3>,
    {
        let direction = |edge: &Edge<P, C>| {
            let curve = edge.curve();
            let (a, b) = curve.range_tuple();
            let t = if edge.orientation() {
                a + (b - a) * 1.0e-4
            } else {
                b - (b - a) * 1.0e-4
            };
            Some(curve.try_subs(t)? - edge.front().point())
        };
        let position = |incoming: &Edge<P, C>| {
            let candidates: Vec<_> = self
                .iter()
                .enumerate()
                .flat_map(|(i, wire)| {
                    wire.iter().enumerate().filter_map(move |(j, edge)| {
                        (edge.front() == incoming.back()).then_some((i, j))
                    })
                })
                .collect();
            if candidates.len() < 2 {
                return Some(candidates.first().copied());
            }
            // Follow the next clockwise ray from the incoming edge's reverse. This
            // selects the face sector even when earlier cuts repeat the vertex.
            let reverse = direction(&incoming.inverse())?;
            let n = normal(incoming.back().point())?;
            let angle = |(i, j): (usize, usize)| {
                let d = direction(&self[i][j])?;
                let angle = (-n.dot(reverse.cross(d))).atan2(reverse.dot(d));
                Some((angle.rem_euclid(std::f64::consts::TAU), (i, j)))
            };
            let angles: Vec<_> = candidates.into_iter().map(angle).collect::<Option<_>>()?;
            let first = angles.into_iter().min_by(|a, b| a.0.total_cmp(&b.0));
            Some(first.map(|(_, position)| position))
        };
        let a = position(&edge0)?;
        let b = position(&edge0.inverse())?;
        self.add_edge_at(edge0, status, [a, b]);
        Some([a, b])
    }

    fn add_edge_at(
        &mut self,
        edge0: Edge<P, C>,
        status: ShapesOpStatus,
        [a, b]: [Option<(usize, usize)>; 2],
    ) {
        if let Some((wire_index0, edge_index0)) = a {
            self[wire_index0].rotate_left(edge_index0);
            self[wire_index0].push_front(edge0.clone());
            self[wire_index0].push_back(edge0.inverse());
        }
        match (a, b) {
            (Some((wire_index0, edge_index0)), Some((wire_index1, edge_index1))) => {
                if wire_index0 == wire_index1 {
                    let len = self[wire_index0].len() - 2;
                    let edge_index1 = (len + edge_index1 - edge_index0) % len + 1;
                    let new_wire = self[wire_index0].split_off(edge_index1);
                    let prev = self[wire_index0].status;
                    self[wire_index0].status = status;
                    self.push(BoundaryWire::new(new_wire, status.across(prev)));
                } else {
                    let mut new_wire0 = self[wire_index1].clone();
                    let mut new_wire1 = new_wire0.split_off(edge_index1);
                    new_wire0.append(&mut self[wire_index0]);
                    new_wire0.append(&mut new_wire1);
                    self[wire_index0] = new_wire0;
                    self.swap_remove(wire_index1);
                }
            }
            (None, Some((wire_index1, edge_index1))) => {
                self[wire_index1].rotate_left(edge_index1);
                self[wire_index1].push_front(edge0.inverse());
                self[wire_index1].push_back(edge0);
            }
            (None, None) => self.push(BoundaryWire::new(
                vec![edge0.inverse(), edge0].into(),
                ShapesOpStatus::Unknown,
            )),
            _ => {}
        }
    }
}

impl<P: Copy + Tolerance + MetricSpace<Metric = f64>, C: Clone> LoopsStore<P, C> {
    #[inline(always)]
    fn change_vertex(
        &mut self,
        old_vertex: &Vertex<P>,
        new_vertex: &Vertex<P>,
        emap: &mut HashMap<EdgeID<C>, Edge<P, C>>,
    ) -> Option<()> {
        self.iter_mut()
            .try_for_each(|loops| loops.change_vertex(old_vertex, new_vertex, emap))
    }

    #[inline(always)]
    fn swap_edge_into_wire(&mut self, edge_id: EdgeID<C>, new_wire: &Wire<P, C>) {
        self.iter_mut()
            .for_each(|loops| loops.swap_edge_into_wire(edge_id, new_wire))
    }

    fn add_polygon_vertex_at(
        &mut self,
        loops_index: usize,
        v: &Vertex<P>,
        (wire_index, edge_index, kind): (usize, usize, ParameterKind),
        emap: &mut HashMap<EdgeID<C>, Edge<P, C>>,
    ) -> Option<(usize, usize, ParameterKind)>
    where
        C: Cut<Point = P> + SearchParameter<D1, Point = P> + SearchNearestParameter<D1, Point = P>,
    {
        match kind {
            ParameterKind::Front => {
                let old_vertex = self[loops_index][wire_index][edge_index]
                    .absolute_front()
                    .clone();
                self.change_vertex(&old_vertex, v, emap)?;
            }
            ParameterKind::Back => {
                let old_vertex = self[loops_index][wire_index][edge_index]
                    .absolute_back()
                    .clone();
                self.change_vertex(&old_vertex, v, emap)?;
            }
            ParameterKind::Inner(t) => {
                let edge = self[loops_index][wire_index][edge_index].absolute_clone();
                let edge_id = edge.id();
                let (edge0, edge1) = edge.cut_with_parameter(v, t)?;
                let new_wire: Wire<_, _> = vec![edge0, edge1].into();
                self.swap_edge_into_wire(edge_id, &new_wire);
            }
        }
        Some((wire_index, edge_index, kind))
    }
}

impl<C> LoopsStore<Point3, C> {
    /// Puts `v` on the edge at the given indices, where `kind` came from the polyline
    /// counterpart. `locate` gives the parameter of `v` on the curve of that edge and may move
    /// `v` onto the curve.
    fn add_geom_vertex(
        &mut self,
        (loops_index, wire_index, edge_index): (usize, usize, usize),
        v: &Vertex<Point3>,
        kind: ParameterKind,
        locate: impl FnOnce(&C) -> Option<f64>,
        emap: &mut HashMap<EdgeID<C>, Edge<Point3, C>>,
    ) -> Option<()>
    where
        C: Cut<Point = Point3, Vector = Vector3>,
    {
        match kind {
            ParameterKind::Front => {
                let old_vertex = self[loops_index][wire_index][edge_index]
                    .absolute_front()
                    .clone();
                v.set_point(old_vertex.point());
                self.change_vertex(&old_vertex, v, emap)?;
            }
            ParameterKind::Back => {
                let old_vertex = self[loops_index][wire_index][edge_index]
                    .absolute_back()
                    .clone();
                v.set_point(old_vertex.point());
                self.change_vertex(&old_vertex, v, emap)?;
            }
            ParameterKind::Inner(_) => {
                let edge = self[loops_index][wire_index][edge_index].absolute_clone();
                let t = locate(&edge.curve())?;
                let (edge0, edge1) = edge.cut_with_parameter(v, t)?;
                let new_wire: Wire<_, _> = vec![edge0, edge1].into();
                self.swap_edge_into_wire(edge.id(), &new_wire);
            }
        }
        Some(())
    }
}

/// The parameter on `curve` of the point of `curve` on `surface` closest to `v`, moving `v`
/// onto it.
fn projected_parameter<C, S>(curve: &C, surface: &S, v: &Vertex<Point3>) -> Option<f64>
where
    C: ParametricCurve3D + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>, {
    let (pt, t, _) = curve_surface_projection(curve, surface, v.point(), 100)?;
    v.set_point(pt);
    Some(t)
}

/// The point of `curve` on `surface` that Newton steps reach from `point`, with its parameters.
/// Steps continue within tolerance, and the closest point wins, the earliest one in a tie.
fn curve_surface_projection<C, S>(
    curve: &C,
    surface: &S,
    mut point: Point3,
    trials: usize,
) -> Option<(Point3, f64, Point2)>
where
    C: ParametricCurve3D + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let (mut curve_hint, mut surface_hint) = (None, None);
    let mut closest: Option<(f64, (Point3, f64, Point2))> = None;
    let mut keep = |gap: f64, found| {
        if closest.is_none_or(|(least, _)| gap < least) {
            closest = Some((gap, found));
        }
    };
    for trials in (1..=trials).rev() {
        let Some(t) = curve.search_nearest_parameter(point, curve_hint, 10) else {
            break;
        };
        let Some(pt0) = curve.try_subs(t) else {
            break;
        };
        // A seam may lie entirely on the other surface. Project onto the exact curve
        // first so the Newton step does not divide by a zero normal derivative.
        let Some((cu, cv)) = surface.search_nearest_parameter(pt0, surface_hint, 10) else {
            break;
        };
        let foot = surface.subs(cu, cv);
        if pt0.near(&foot) {
            // A split vertex is shared by curves on both supports, so being within
            // tolerance of one is not enough.
            let gap = pt0.distance(foot);
            keep(gap, (pt0, t, Point2::new(cu, cv)));
            let step =
                (foot - pt0).dot(surface.normal(cu, cv)) / curve.der(t).dot(surface.normal(cu, cv));
            if gap <= TOLERANCE2 || trials == 1 || !step.is_finite() {
                break;
            }
            point = pt0 + step * curve.der(t);
            (curve_hint, surface_hint) = (Some(t), Some((cu, cv)));
            continue;
        }
        let Some((u, v)) = surface.search_nearest_parameter(point, surface_hint, 10) else {
            break;
        };
        let pt1 = surface.subs(u, v);
        if point.near(&pt0) && point.near(&pt1) && pt0.near(&pt1) {
            keep(point.distance(pt1), (point, t, Point2::new(u, v)));
            break;
        }
        let l = curve.der(t);
        let n = surface.normal(u, v);
        let t0 = (pt1 - pt0).dot(n) / l.dot(n);
        point = pt0 + t0 * l;
        (curve_hint, surface_hint) = (Some(t), Some((u, v)));
    }
    closest.map(|(_, found)| found)
}

fn create_independent_loop<P, C, D>(mut poly_curve0: C) -> Wire<P, D>
where
    C: Cut<Point = P>,
    D: From<C>, {
    let (t0, t1) = poly_curve0.range_tuple();
    let t = (t0 + t1) / 2.0;
    let poly_curve1 = poly_curve0.cut(t);
    let v0 = Vertex::new(poly_curve0.front());
    let v1 = Vertex::new(poly_curve1.front());
    let edge0 = Edge::new(&v0, &v1, poly_curve0.into());
    let edge1 = Edge::new(&v1, &v0, poly_curve1.into());
    wire![edge0, edge1]
}

#[allow(dead_code)]
pub struct LoopsStoreQuadruple<C> {
    pub crosses_seam: bool,
    pub geom_loops_store0: LoopsStore<Point3, C>,
    pub poly_loops_store0: LoopsStore<Point3, PolylineCurve>,
    pub geom_loops_store1: LoopsStore<Point3, C>,
    pub poly_loops_store1: LoopsStore<Point3, PolylineCurve>,
}

#[cfg(test)]
pub fn create_loops_stores<C, S>(
    geom_shell0: &Shell<Point3, C, S>,
    poly_shell0: &Shell<Point3, PolylineCurve, Option<PolygonMesh>>,
    geom_shell1: &Shell<Point3, C, S>,
    poly_shell1: &Shell<Point3, PolylineCurve, Option<PolygonMesh>>,
    tol: f64,
) -> Option<LoopsStoreQuadruple<C>>
where
    C: SearchNearestParameter<D1, Point = Point3>
        + SearchParameter<D1, Point = Point3>
        + Cut<Point = Point3, Vector = Vector3>
        + From<IntersectionCurve<PolylineCurve, S, S>>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    try_create_loops_stores(geom_shell0, poly_shell0, geom_shell1, poly_shell1, tol).ok()
}

/// `tol` is the chord error the polygonal shells were built at. The intersection polylines
/// inherit it, so it is also how far a projected sample may sit from its polyline vertex.
pub fn try_create_loops_stores<C, S>(
    geom_shell0: &Shell<Point3, C, S>,
    poly_shell0: &Shell<Point3, PolylineCurve, Option<PolygonMesh>>,
    geom_shell1: &Shell<Point3, C, S>,
    poly_shell1: &Shell<Point3, PolylineCurve, Option<PolygonMesh>>,
    tol: f64,
) -> Result<LoopsStoreQuadruple<C>, Diagnostic>
where
    C: SearchNearestParameter<D1, Point = Point3>
        + SearchParameter<D1, Point = Point3>
        + Cut<Point = Point3, Vector = Vector3>
        + From<IntersectionCurve<PolylineCurve, S, S>>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let pair_error = |code, i, j| {
        let mut error = Diagnostic::new(code, "boolean", "intersect_faces")
            .operand(0)
            .face(i)
            .related(j);
        error.context.related_operand = Some(1);
        error
    };
    let mut geom_loops_store0: LoopsStore<_, _> = geom_shell0.face_iter().collect();
    let mut crosses_seam = false;
    let mut poly_loops_store0: LoopsStore<_, _> = poly_shell0.face_iter().collect();
    let mut geom_loops_store1: LoopsStore<_, _> = geom_shell1.face_iter().collect();
    let mut poly_loops_store1: LoopsStore<_, _> = poly_shell1.face_iter().collect();
    let store0_len = geom_loops_store0.len();
    let store1_len = geom_loops_store1.len();
    let polygons0: Vec<_> = poly_shell0.iter().map(Face::surface).collect();
    let polygons1: Vec<_> = poly_shell1.iter().map(Face::surface).collect();
    let bounding_box = |mesh: &Option<PolygonMesh>| mesh.as_ref().map(PolygonMesh::bounding_box);
    let bboxes0: Vec<_> = polygons0.iter().map(bounding_box).collect();
    let bboxes1: Vec<_> = polygons1.iter().map(bounding_box).collect();
    let boundaries = |face: &Face<Point3, PolylineCurve, Option<PolygonMesh>>| {
        face.absolute_boundaries()
            .iter()
            .flat_map(|wire| wire.iter())
            .map(|edge| BoundaryPolyline::new(edge.curve()))
            .collect::<Vec<_>>()
    };
    let boundaries0: Vec<_> = poly_shell0.iter().map(boundaries).collect();
    let boundaries1: Vec<_> = poly_shell1.iter().map(boundaries).collect();
    let mut overlapping = 0;
    (0..store0_len)
        .flat_map(move |i| (0..store1_len).map(move |j| (i, j)))
        .try_for_each(|(face_index0, face_index1)| {
            let (Some(bbox0), Some(bbox1)) = (&bboxes0[face_index0], &bboxes1[face_index1]) else {
                return Err(Diagnostic::new(
                    Code::TessellationFailed,
                    "boolean",
                    "intersect_faces",
                )
                .face(face_index0)
                .related(face_index1));
            };
            if !bounding_boxes_overlap(bbox0, bbox1) {
                return Ok(());
            }
            overlapping += 1;
            let start = profile::now();
            let result = (|| {
                let ori0 = geom_shell0[face_index0].orientation();
                let ori1 = geom_shell1[face_index1].orientation();
                let surface0 = geom_shell0[face_index0].surface();
                let surface1 = geom_shell1[face_index1].surface();
                let polygon0 = polygons0[face_index0].as_ref()?;
                let polygon1 = polygons1[face_index1].as_ref()?;
                if let Some((same_normal, precision)) =
                    coincident::coincidence(&surface0, polygon0, &surface1, polygon1)
                {
                    let overlap0 = match same_normal == (ori0 == ori1) {
                        true => ShapesOpStatus::Both,
                        false => ShapesOpStatus::Neither,
                    };
                    let mut a = coincident::FaceLoops {
                        chord_error: tol,
                        geom: &mut geom_loops_store0,
                        poly: &mut poly_loops_store0,
                        index: face_index0,
                    };
                    let mut b = coincident::FaceLoops {
                        chord_error: tol,
                        geom: &mut geom_loops_store1,
                        poly: &mut poly_loops_store1,
                        index: face_index1,
                    };
                    return coincident::cut(
                        &mut a,
                        &mut b,
                        &surface0,
                        [&poly_shell0[face_index0], &poly_shell1[face_index1]],
                        same_normal,
                        [overlap0, ShapesOpStatus::Neither],
                        precision,
                    );
                }
                let intersections = intersection_curve::intersection_curves(
                    surface0.clone(),
                    polygon0,
                    surface1.clone(),
                    polygon1,
                    tol,
                )?;
                intersections
                    .into_iter()
                    .flat_map(|(mut polyline, mut curve)| {
                        let mut pieces = Vec::new();
                        {
                            let cuts: Vec<_> = (1..polyline.len() - 1)
                                .filter(|&i| {
                                    boundaries0[face_index0]
                                        .iter()
                                        .chain(&boundaries1[face_index1])
                                        .any(|edge| {
                                            edge.splits_at(
                                                polyline[i - 1],
                                                polyline[i],
                                                polyline[i + 1],
                                            )
                                        })
                                })
                                .collect();
                            for i in cuts.into_iter().rev() {
                                pieces.push((polyline.cut(i as f64), curve.cut(i as f64)));
                            }
                        }
                        pieces.push((polyline, curve));
                        pieces.reverse();
                        pieces
                    })
                    .filter(|(_, curve)| curve.leader().windows(2).any(|p| !p[0].near2(&p[1])))
                    .filter(|(polyline, curve)| {
                        let periodic = |s: &S| s.u_period().is_some() || s.v_period().is_some();
                        let (a, b) = curve.range_tuple();
                        // The cut that needs this point reports that it is missing.
                        let Some(point) = curve.try_subs((a + b) * 0.5) else {
                            return true;
                        };
                        if (periodic(&surface1)
                            && runs_along_geometric_boundary(curve, &geom_shell0[face_index0])
                            && !crosses_geometric_boundary(
                                point,
                                face_index0,
                                geom_shell0,
                                &surface1,
                            ))
                            || (periodic(&surface0)
                                && runs_along_geometric_boundary(curve, &geom_shell1[face_index1])
                                && !crosses_geometric_boundary(
                                    point,
                                    face_index1,
                                    geom_shell1,
                                    &surface0,
                                ))
                        {
                            return false;
                        }

                        // A boundary cuts the other face when both adjacent supports cross it
                        // in the same direction. Opposite directions only touch it.
                        let on0 = runs_along_boundary(
                            polyline,
                            &boundaries0[face_index0],
                            BOOLEAN_IDENTITY,
                        );
                        let on1 = runs_along_boundary(
                            polyline,
                            &boundaries1[face_index1],
                            BOOLEAN_IDENTITY,
                        );
                        !(on0 && on1)
                            && (!on0
                                || crosses_boundary(
                                    polyline,
                                    face_index0,
                                    geom_shell0,
                                    poly_shell0,
                                    &surface1,
                                ))
                            && (!on1
                                || crosses_boundary(
                                    polyline,
                                    face_index1,
                                    geom_shell1,
                                    poly_shell1,
                                    &surface0,
                                ))
                    })
                    .try_for_each(|(polyline, intersection_curve)| {
                        let already_shared = geom_loops_store0[face_index0]
                            .iter()
                            .flat_map(|w| w.iter())
                            .filter(|edge| {
                                geom_loops_store1[face_index1]
                                    .iter()
                                    .flat_map(|w| w.iter())
                                    .any(|other| edge.id() == other.id())
                            })
                            .any(|edge| {
                                let boundary = edge.curve();
                                let (a, b) = intersection_curve.range_tuple();
                                [0., 0.25, 0.5, 0.75, 1.].into_iter().all(|f| {
                                    let Some(p) = intersection_curve.try_subs(a + (b - a) * f)
                                    else {
                                        return false;
                                    };
                                    curve_parameter_with_tolerance(
                                        &boundary,
                                        p,
                                        BOOLEAN_IDENTITY * (1. + p.to_vec().magnitude()),
                                    )
                                    .is_some()
                                })
                            });
                        if already_shared {
                            return Some(());
                        }
                        let on0 = runs_along_boundary(
                            &polyline,
                            &boundaries0[face_index0],
                            BOOLEAN_IDENTITY,
                        );
                        let on1 = runs_along_boundary(
                            &polyline,
                            &boundaries1[face_index1],
                            BOOLEAN_IDENTITY,
                        );
                        crosses_seam |= on0 || on1;
                        let mut intersection_curve = intersection_curve.into();
                        let status = ShapesOpStatus::from_is_curve(&intersection_curve)?;
                        let (status0, status1) = match (ori0, ori1) {
                            (true, true) => (status, status.not()),
                            (true, false) => (status.not(), status.not()),
                            (false, true) => (status, status),
                            (false, false) => (status.not(), status),
                        };
                        if polyline.front().near2(&polyline.back()) {
                            let poly_wire = create_independent_loop(polyline);
                            poly_loops_store0[face_index0].add_independent_loop(BoundaryWire::new(
                                poly_wire.clone(),
                                status0,
                            ));
                            poly_loops_store1[face_index1]
                                .add_independent_loop(BoundaryWire::new(poly_wire, status1));
                            let geom_wire = create_independent_loop(intersection_curve);
                            geom_loops_store0[face_index0].add_independent_loop(BoundaryWire::new(
                                geom_wire.clone(),
                                status0,
                            ));
                            geom_loops_store1[face_index1]
                                .add_independent_loop(BoundaryWire::new(geom_wire, status1));
                        } else {
                            let pv0 = Vertex::new(polyline.front());
                            let pv1 = Vertex::new(polyline.back());
                            let gv0 = Vertex::new(polyline.front());
                            let gv1 = Vertex::new(polyline.back());
                            for (pv, gv) in [(&pv0, &gv0), (&pv1, &gv1)] {
                                // Solve the transverse boundary first: projecting the rim onto
                                // a face containing it cannot locate the endpoint along the rim.
                                if on0 {
                                    if let Some((w, e, _)) =
                                        poly_loops_store1[face_index1].search_parameter(pv.point())
                                    {
                                        projected_parameter(
                                            &geom_loops_store1[face_index1][w][e].curve(),
                                            &surface0,
                                            gv,
                                        )?;
                                    }
                                } else if on1 {
                                    if let Some((w, e, _)) =
                                        poly_loops_store0[face_index0].search_parameter(pv.point())
                                    {
                                        projected_parameter(
                                            &geom_loops_store0[face_index0][w][e].curve(),
                                            &surface1,
                                            gv,
                                        )?;
                                    }
                                }
                                let mut pemap = HashMap::default();
                                let mut gemap = HashMap::default();
                                insert_intersection_vertex(
                                    coincident::FaceLoops {
                                        chord_error: tol,
                                        geom: &mut geom_loops_store0,
                                        poly: &mut poly_loops_store0,
                                        index: face_index0,
                                    },
                                    pv,
                                    gv,
                                    &surface1,
                                    &mut pemap,
                                    &mut gemap,
                                )?;
                                insert_intersection_vertex(
                                    coincident::FaceLoops {
                                        chord_error: tol,
                                        geom: &mut geom_loops_store1,
                                        poly: &mut poly_loops_store1,
                                        index: face_index1,
                                    },
                                    pv,
                                    gv,
                                    &surface0,
                                    &mut pemap,
                                    &mut gemap,
                                )?;
                            }
                            *intersection_curve.leader_mut().first_mut().unwrap() = gv0.point();
                            *intersection_curve.leader_mut().last_mut().unwrap() = gv1.point();
                            let mut polyline = polyline;
                            *polyline.first_mut().unwrap() = pv0.point();
                            *polyline.last_mut().unwrap() = pv1.point();
                            let (pedge, gedge) = if on0 {
                                boundary_pair(
                                    &poly_loops_store0[face_index0],
                                    &geom_loops_store0[face_index0],
                                    &pv0,
                                    &pv1,
                                )?
                            } else if on1 {
                                boundary_pair(
                                    &poly_loops_store1[face_index1],
                                    &geom_loops_store1[face_index1],
                                    &pv0,
                                    &pv1,
                                )?
                            } else {
                                (
                                    Edge::new(&pv0, &pv1, polyline),
                                    Edge::new(&gv0, &gv1, intersection_curve.into()),
                                )
                            };
                            if !on0
                                && !poly_loops_store0[face_index0]
                                    .iter()
                                    .any(|wire| wire.iter().any(|edge| edge.id() == pedge.id()))
                            {
                                let positions = poly_loops_store0[face_index0].add_edge(
                                    pedge.clone(),
                                    status0,
                                    normal_at(&surface0),
                                )?;
                                geom_loops_store0[face_index0].add_edge_at(
                                    gedge.clone(),
                                    status0,
                                    positions,
                                );
                            }
                            if !on1
                                && !poly_loops_store1[face_index1]
                                    .iter()
                                    .any(|wire| wire.iter().any(|edge| edge.id() == pedge.id()))
                            {
                                let positions = poly_loops_store1[face_index1].add_edge(
                                    pedge,
                                    status1,
                                    normal_at(&surface1),
                                )?;
                                geom_loops_store1[face_index1]
                                    .add_edge_at(gedge, status1, positions);
                            }
                        }
                        Some(())
                    })
            })();
            profile::lap(Stage::Interference, start);
            result.ok_or_else(|| pair_error(Code::IntersectionFailed, face_index0, face_index1))
        })?;
    profile::pairs(store0_len * store1_len, overlapping);
    Ok(LoopsStoreQuadruple {
        crosses_seam,
        geom_loops_store0,
        poly_loops_store0,
        geom_loops_store1,
        poly_loops_store1,
    })
}

mod coincident;
pub(super) use coincident::curve_parameter_with_tolerance;

#[cfg(test)]
mod tests;

/// Whether two bounding boxes overlap, with a margin of `TOLERANCE`.
fn bounding_boxes_overlap(bbox0: &BoundingBox<Point3>, bbox1: &BoundingBox<Point3>) -> bool {
    (0..3).all(|i| {
        bbox0.min()[i] <= bbox1.max()[i] + TOLERANCE && bbox1.min()[i] <= bbox0.max()[i] + TOLERANCE
    })
}

struct BoundaryPolyline {
    curve: PolylineCurve,
    bounds: BoundingBox<Point3>,
}

impl BoundaryPolyline {
    fn new(curve: PolylineCurve) -> Self {
        let bounds: BoundingBox<Point3> = curve.iter().collect();
        let padding = Vector3::new(TOLERANCE, TOLERANCE, TOLERANCE);
        let bounds = BoundingBox::from_iter([bounds.min() - padding, bounds.max() + padding]);
        Self { curve, bounds }
    }

    fn splits_at(&self, before: Point3, point: Point3, after: Point3) -> bool {
        let contains = |p| {
            self.bounds.contains(p)
                && self.curve.windows(2).any(|segment| {
                    distance_to_segment(p, segment[0], segment[1]) < BOOLEAN_IDENTITY
                })
        };
        // Samples along one boundary edge are not new vertices. Keep its endpoints and
        // contacts where the intersection enters, leaves or crosses that edge.
        contains(point)
            && (point.near2(&self.curve.front())
                || point.near2(&self.curve.back())
                || !contains(before.midpoint(point))
                || !contains(point.midpoint(after)))
    }
}

/// Check contact on the exact boundary when periodic faces discretize a shared rim differently.
fn runs_along_geometric_boundary<C, S>(
    curve: &IntersectionCurve<PolylineCurve, S, S>,
    face: &Face<Point3, C, S>,
) -> bool
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let (a, b) = curve.range_tuple();
    let curves: Vec<_> = face.edge_iter().map(|edge| edge.curve()).collect();
    let mut parameters = vec![a, a + (b - a) * 0.25, a.midpoint(b), a + (b - a) * 0.75, b];
    parameters.extend(((a.floor() as usize + 1)..=(b.floor() as usize)).map(|i| i as f64));
    parameters.into_iter().all(|t| {
        curve.try_subs(t).is_some_and(|p| {
            curves
                .iter()
                .any(|boundary| coincident::curve_parameter(boundary, p).is_some())
        })
    })
}

fn runs_along_boundary(
    polyline: &PolylineCurve,
    boundary: &[BoundaryPolyline],
    precision: f64,
) -> bool {
    let on_boundary = |p: Point3| {
        boundary.iter().any(|edge| {
            edge.bounds.contains(p)
                && edge
                    .curve
                    .windows(2)
                    .any(|seg| distance_to_segment(p, seg[0], seg[1]) < precision)
        })
    };
    polyline
        .windows(2)
        .all(|seg| on_boundary(seg[0].midpoint(seg[1])))
}

fn distance_to_segment(p: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let t = (p - a).dot(ab) / ab.magnitude2().max(f64::MIN_POSITIVE);
    p.distance(a + ab * t.clamp(0.0, 1.0))
}

fn normal_at<S>(surface: &S) -> impl Fn(Point3) -> Option<Vector3> + '_
where S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3> {
    move |p| {
        let (u, v) = surface.search_nearest_parameter(p, None, 100)?;
        let normal = surface.normal(u, v);
        (normal.magnitude2().is_finite() && normal.magnitude2() > 0.0).then(|| normal.normalize())
    }
}

fn insert_intersection_vertex<C, S>(
    mut face: coincident::FaceLoops<'_, C>,
    pv: &Vertex<Point3>,
    gv: &Vertex<Point3>,
    other: &S,
    pemap: &mut HashMap<EdgeID<PolylineCurve>, Edge<Point3, PolylineCurve>>,
    gemap: &mut HashMap<EdgeID<C>, Edge<Point3, C>>,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let Some((w, e, mut kind)) = face.poly[face.index].search_parameter(pv.point()) else {
        return coincident::insert_vertex(
            &mut face,
            pv,
            gv,
            BOOLEAN_IDENTITY * (1. + gv.point().to_vec().magnitude()),
        );
    };
    let coincident::FaceLoops {
        geom, poly, index, ..
    } = face;
    let mut parameter = None;
    if matches!(kind, ParameterKind::Inner(_)) {
        let curve = geom[index][w][e].curve();
        let t = projected_parameter(&curve, other, gv)?;
        parameter = Some(t);
        let geometric_kind = ParameterKind::try_new(t, curve.range_tuple())?;
        match geometric_kind {
            ParameterKind::Front => pv.set_point(poly[index][w][e].absolute_front().point()),
            ParameterKind::Back => pv.set_point(poly[index][w][e].absolute_back().point()),
            ParameterKind::Inner(_) => {}
        }
        if !matches!(geometric_kind, ParameterKind::Inner(_)) {
            kind = geometric_kind;
        }
    }
    poly.add_polygon_vertex_at(index, pv, (w, e, kind), pemap)?;
    geom.add_geom_vertex(
        (index, w, e),
        gv,
        kind,
        |curve| parameter.or_else(|| projected_parameter(curve, other, gv)),
        gemap,
    )
}

fn boundary_pair<C: Clone>(
    poly: &Loops<Point3, PolylineCurve>,
    geom: &Loops<Point3, C>,
    front: &Vertex<Point3>,
    back: &Vertex<Point3>,
) -> Option<(Edge<Point3, PolylineCurve>, Edge<Point3, C>)> {
    poly.iter().enumerate().find_map(|(w, wire)| {
        wire.iter().enumerate().find_map(|(e, edge)| {
            if edge.front() == front && edge.back() == back {
                Some((edge.clone(), geom[w][e].clone()))
            } else if edge.back() == front && edge.front() == back {
                Some((edge.inverse(), geom[w][e].inverse()))
            } else {
                None
            }
        })
    })
}

fn crosses_boundary<C, S>(
    curve: &PolylineCurve,
    index: usize,
    geom: &Shell<Point3, C, S>,
    poly: &Shell<Point3, PolylineCurve, Option<PolygonMesh>>,
    other: &S,
) -> bool
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let point = curve.subs((curve.range_tuple().0 + curve.range_tuple().1) * 0.5);
    let edge = poly[index]
        .edge_iter()
        .zip(geom[index].edge_iter())
        .find_map(|(p, g)| p.curve().search_parameter(point, None, 1).map(|_| g.id()));
    let Some(edge) = edge else {
        return false;
    };
    crosses_edge(point, index, edge, geom, other)
}

fn crosses_geometric_boundary<C, S>(
    point: Point3,
    index: usize,
    geom: &Shell<Point3, C, S>,
    other: &S,
) -> bool
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let edge = geom[index]
        .edge_iter()
        .find_map(|g| coincident::curve_parameter(&g.curve(), point).map(|_| g.id()));
    let Some(edge) = edge else {
        return false;
    };
    crosses_edge(point, index, edge, geom, other)
}

fn crosses_edge<C, S>(
    point: Point3,
    index: usize,
    edge: EdgeID<C>,
    geom: &Shell<Point3, C, S>,
    other: &S,
) -> bool
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let normal = |face: &Face<Point3, C, S>| {
        let surface = face.surface();
        let uv = surface.search_nearest_parameter(point, None, 100)?;
        Some(surface.normal(uv.0, uv.1) * if face.orientation() { 1.0 } else { -1.0 })
    };
    let Some(own) = normal(&geom[index]) else {
        return false;
    };
    let Some((u, v)) = other.search_nearest_parameter(point, None, 100) else {
        return false;
    };
    let other_normal = other.normal(u, v);
    let own_tangent = own.cross(other_normal);
    geom.iter().enumerate().any(|(i, face)| {
        i != index
            && face.edge_iter().any(|e| e.id() == edge)
            && normal(face).is_some_and(|n| {
                let tangent = n.cross(other_normal);
                !own_tangent.so_small() && !tangent.so_small() && own_tangent.dot(tangent) > 0.0
            })
    })
}
