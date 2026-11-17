//! Cutting two faces that lie on the same surface along each other's boundaries.
//!
//! Faces meeting along a common edge and faces overlapping in a region look alike here: the
//! vertices and crossings of each boundary are put on the other, pieces of boundary the faces
//! share become one edge, and pieces of one boundary inside the other face cut it. A wire whose
//! region lies under the other face gets the overlap status. Everything else stays `Unknown`.
//!
//! Boundary identity is checked on the curves; polylines only seed crossing searches.

use super::*;
use rustc_hash::FxHashMap as HashMap;

type PolyFace = Face<Point3, PolylineCurve, Option<PolygonMesh>>;
type Boundary2D = truck_meshalgo::prelude::PolylineCurve<Point2>;

/// The loops of one face in both representations.
pub(super) struct FaceLoops<'a, C> {
    pub geom: &'a mut LoopsStore<Point3, C>,
    pub poly: &'a mut LoopsStore<Point3, PolylineCurve>,
    pub index: usize,
}

// Continue periodic supports beyond their face trims, keeping every loop in one chart.
fn parameter<S>(surface: &S, p: Point3, hint: Option<(f64, f64)>) -> Option<(f64, f64)>
where S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3> {
    let ranges = surface.try_range_tuple();
    let reference = hint.unwrap_or_else(|| {
        (
            ranges.0.map_or(0., |(a, b)| a.midpoint(b)),
            ranges.1.map_or(0., |(a, b)| a.midpoint(b)),
        )
    });
    let direct = surface.search_nearest_parameter(p, hint, 100);
    let uv = direct
        .filter(|&(u, v)| surface.subs(u, v).near(&p))
        .or_else(|| {
            if surface.u_period().is_none() && surface.v_period().is_none() {
                return direct;
            }
            let (urange, vrange) = (ranges.0?, ranges.1?);
            let urange = surface.u_period().map_or(urange, |period| {
                (reference.0 - period / 2., reference.0 + period / 2.)
            });
            let vrange = surface.v_period().map_or(vrange, |period| {
                (reference.1 - period / 2., reference.1 + period / 2.)
            });
            let seed = algo::surface::presearch(surface, p, (urange, vrange), 20);
            algo::surface::search_nearest_parameter(surface, p, seed, 100)
        })
        .or(direct)?;
    let wrap = |t: f64, r: f64, period: Option<f64>| {
        period.map_or(t, |period| t + ((r - t) / period).round() * period)
    };
    Some((
        wrap(uv.0, reference.0, surface.u_period()),
        wrap(uv.1, reference.1, surface.v_period()),
    ))
}

/// Whether every mesh vertex of each face lies on the other's surface with a parallel normal,
/// and if so whether the normals point the same way.
pub(super) fn coincidence<S>(
    surface0: &S,
    polygon0: &PolygonMesh,
    surface1: &S,
    polygon1: &PolygonMesh,
) -> Option<bool>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let sense = |p: Point3, own: &S, other: &S| -> Option<bool> {
        let (u1, v1) = parameter(other, p, None)?;
        if !other.subs(u1, v1).near(&p) {
            return None;
        }
        let (u0, v0) = parameter(own, p, None)?;
        let (n0, n1) = (own.normal(u0, v0), other.normal(u1, v1));
        n0.cross(n1).so_small().then(|| n0.dot(n1) > 0.0)
    };
    let mut senses = polygon0
        .positions()
        .iter()
        .map(|&p| sense(p, surface0, surface1))
        .chain(
            polygon1
                .positions()
                .iter()
                .map(|&p| sense(p, surface1, surface0)),
        );
    let first = senses.next()??;
    senses.all(|sense| sense == Some(first)).then_some(first)
}

/// Cuts the faces along each other's boundaries and marks their overlap.
///
/// `same_normal`: the surface normals agree. `overlap`: the status of the overlap on each face.
pub(super) fn cut<C, S>(
    a: &mut FaceLoops<'_, C>,
    b: &mut FaceLoops<'_, C>,
    surface: &S,
    poly_faces: [&PolyFace; 2],
    same_normal: bool,
    overlap: [ShapesOpStatus; 2],
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let periodic = surface.u_period().is_some() || surface.v_period().is_some();
    if periodic {
        unify_vertices(a, b)?;
        unify_vertices(b, a)?;
        add_chart_crossings(a, b, surface)?;
    } else {
        unify_sampled_vertices(a, b)?;
        unify_sampled_vertices(b, a)?;
        add_spatial_crossings(a, b)?;
    }
    merge_shared_pieces(a, b, same_normal, periodic);
    let region_a = parameter_boundaries(poly_faces[0], surface, true)?;
    let region_b = parameter_boundaries(poly_faces[1], surface, same_normal)?;
    // A partial cut can enclose more than the overlap. Classify only after every boundary
    // piece has been inserted, so a later cut cannot inherit a premature overlap status.
    add_cut_edges(a, b, surface, &region_a, same_normal, normal_at(surface))?;
    add_cut_edges(b, a, surface, &region_b, same_normal, |p| {
        normal_at(surface)(p).map(|n| if same_normal || !periodic { n } else { -n })
    })?;
    mark_overlap(a, b, same_normal, overlap[0]);
    mark_overlap(b, a, same_normal, overlap[1]);

    Some(())
}

fn unify_sampled_vertices<C>(from: &FaceLoops<'_, C>, into: &mut FaceLoops<'_, C>) -> Option<()>
where C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3> {
    let mut vertices: Vec<(Vertex<Point3>, Vertex<Point3>)> = Vec::new();
    for (w, wire) in from.poly[from.index].iter().enumerate() {
        for (e, edge) in wire.iter().enumerate() {
            if !vertices.iter().any(|(pv, _)| pv == edge.front()) {
                let gv = from.geom[from.index][w][e].front().clone();
                vertices.push((edge.front().clone(), gv));
            }
        }
    }
    for (pv, gv) in vertices {
        let mut pemap = HashMap::default();
        let Some((w, e, kind)) = into.poly.add_polygon_vertex(into.index, &pv, &mut pemap) else {
            insert_vertex(into, &pv, &gv)?;
            continue;
        };
        into.geom.add_geom_vertex(
            (into.index, w, e),
            &gv,
            kind,
            |curve| curve.search_nearest_parameter(gv.point(), None, 100),
            &mut HashMap::default(),
        )?;
    }
    Some(())
}

/// Puts a vertex on both boundaries where they cross.
fn add_spatial_crossings<C>(a: &mut FaceLoops<'_, C>, b: &mut FaceLoops<'_, C>) -> Option<()>
where C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3> {
    let mut points: Vec<Point3> = Vec::new();
    for (wa, wire_a) in a.poly[a.index].iter().enumerate() {
        for (ea, edge_a) in wire_a.iter().enumerate() {
            for (wb, wire_b) in b.poly[b.index].iter().enumerate() {
                for (eb, edge_b) in wire_b.iter().enumerate() {
                    // Shared curves meet at every tessellation vertex. Their overlap is handled by
                    // merge_shared_pieces; an intersection solve between them is singular.
                    let same_ends = (edge_a.front() == edge_b.front()
                        && edge_a.back() == edge_b.back())
                        || (edge_a.front() == edge_b.back() && edge_a.back() == edge_b.front());
                    if same_ends
                        && contains_curve(
                            &a.geom[a.index][wa][ea].curve(),
                            &b.geom[b.index][wb][eb].curve(),
                        )
                    {
                        continue;
                    }
                    if same_ends {
                        let (a, b) = (edge_a.oriented_curve(), edge_b.oriented_curve());
                        if a.len() == b.len()
                            && (a.iter().zip(b.iter()).all(|(p, q)| p.near(q))
                                || a.iter().zip(b.iter().rev()).all(|(p, q)| p.near(q)))
                        {
                            continue;
                        }
                    }
                    let ends = [edge_a.front(), edge_a.back(), edge_b.front(), edge_b.back()];
                    for seg_a in edge_a.curve().windows(2) {
                        for seg_b in edge_b.curve().windows(2) {
                            let Some(p) =
                                segments_cross([seg_a[0], seg_a[1]], [seg_b[0], seg_b[1]])
                            else {
                                continue;
                            };
                            if ends.iter().any(|v| v.point().near(&p))
                                || points.iter().any(|q| q.near(&p))
                            {
                                continue;
                            }
                            points.push(p);
                        }
                    }
                }
            }
        }
    }
    for p in points {
        let (pv, gv) = (Vertex::new(p), Vertex::new(p));
        let mut pemap = HashMap::default();
        let (wa, ea, kind_a) = a.poly.add_polygon_vertex(a.index, &pv, &mut pemap)?;
        let (wb, eb, kind_b) = b.poly.add_polygon_vertex(b.index, &pv, &mut pemap)?;
        let curve_a = a.geom[a.index][wa][ea].curve();
        let curve_b = b.geom[b.index][wb][eb].curve();
        let s = curve_a.search_nearest_parameter(p, None, 100)?;
        let t = curve_b.search_nearest_parameter(p, None, 100)?;
        let (s, t) = algo::curve::search_intersection_parameter(&curve_a, &curve_b, (s, t), 100)?;
        gv.set_point(curve_a.subs(s));
        let mut gemap = HashMap::default();
        a.geom
            .add_geom_vertex((a.index, wa, ea), &gv, kind_a, |_| Some(s), &mut gemap)?;
        b.geom
            .add_geom_vertex((b.index, wb, eb), &gv, kind_b, |_| Some(t), &mut gemap)?;
    }
    Some(())
}

/// Puts the vertices of `from` that lie on the boundary of `into` onto that boundary, so both
/// faces use the same vertex there.
fn unify_vertices<C>(from: &FaceLoops<'_, C>, into: &mut FaceLoops<'_, C>) -> Option<()>
where C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3> {
    let mut vertices: Vec<(Vertex<Point3>, Vertex<Point3>)> = Vec::new();
    for (w, wire) in from.poly[from.index].iter().enumerate() {
        for (e, edge) in wire.iter().enumerate() {
            if !vertices.iter().any(|(pv, _)| pv == edge.front()) {
                let gv = from.geom[from.index][w][e].front().clone();
                vertices.push((edge.front().clone(), gv));
            }
        }
    }
    for (pv, gv) in vertices {
        insert_vertex(into, &pv, &gv)?;
    }
    Some(())
}

fn insert_vertex<C>(
    into: &mut FaceLoops<'_, C>,
    pv: &Vertex<Point3>,
    gv: &Vertex<Point3>,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let position = into.geom[into.index]
        .iter()
        .enumerate()
        .find_map(|(w, wire)| {
            wire.iter().enumerate().find_map(|(e, edge)| {
                let curve = edge.curve();
                let t = curve_parameter(&curve, gv.point())?;
                let kind = ParameterKind::try_new(t, curve.range_tuple())?;
                Some((w, e, kind, t))
            })
        });
    let Some((w, e, kind, t)) = position else {
        return Some(());
    };
    match kind {
        ParameterKind::Inner(_) => {
            let edge = into.poly[into.index][w][e].absolute_clone();
            let mut first = edge.curve();
            let t = first.search_nearest_parameter(pv.point(), None, 100)?;
            let mut second = first.cut(t);
            // The exact match is established above; the polyline may have different samples.
            *first.last_mut()? = pv.point();
            *second.first_mut()? = pv.point();
            let wire = wire![
                Edge::new(edge.front(), pv, first),
                Edge::new(pv, edge.back(), second)
            ];
            into.poly.swap_edge_into_wire(edge.id(), &wire);
        }
        _ => {
            into.poly.add_polygon_vertex_at(
                into.index,
                pv,
                (w, e, kind),
                &mut HashMap::default(),
            )?;
        }
    }
    into.geom.add_geom_vertex(
        (into.index, w, e),
        gv,
        kind,
        |_| Some(t),
        &mut HashMap::default(),
    )?;
    Some(())
}

/// Puts a vertex on both boundaries where they cross.
fn add_chart_crossings<C, S>(
    a: &mut FaceLoops<'_, C>,
    b: &mut FaceLoops<'_, C>,
    surface: &S,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let mut points: Vec<(Point3, C, C)> = Vec::new();
    let chart = |curve: PolylineCurve| -> Option<Vec<Point3>> {
        let mut hint = None;
        curve
            .iter()
            .map(|&p| {
                let uv = parameter(surface, p, hint)?;
                hint = Some(uv);
                Some(Point3::new(uv.0, uv.1, 0.))
            })
            .collect()
    };
    for (wa, wire_a) in a.poly[a.index].iter().enumerate() {
        for (ea, edge_a) in wire_a.iter().enumerate() {
            let curve_a = a.geom[a.index][wa][ea].curve();
            let chart_a = chart(edge_a.curve())?;
            for (wb, wire_b) in b.poly[b.index].iter().enumerate() {
                for (eb, edge_b) in wire_b.iter().enumerate() {
                    let curve_b = b.geom[b.index][wb][eb].curve();
                    let same_ends = (edge_a.front() == edge_b.front()
                        && edge_a.back() == edge_b.back())
                        || (edge_a.front() == edge_b.back() && edge_a.back() == edge_b.front());
                    if same_ends && contains_curve(&curve_a, &curve_b) {
                        continue;
                    }
                    let chart_b = chart(edge_b.curve())?;
                    let ends = [
                        a.geom[a.index][wa][ea].front(),
                        a.geom[a.index][wa][ea].back(),
                        b.geom[b.index][wb][eb].front(),
                        b.geom[b.index][wb][eb].back(),
                    ];
                    for seg_a in chart_a.windows(2) {
                        for seg_b in chart_b.windows(2) {
                            let Some(uv) =
                                segments_cross([seg_a[0], seg_a[1]], [seg_b[0], seg_b[1]])
                            else {
                                continue;
                            };
                            let p = surface.subs(uv.x, uv.y);
                            if ends.iter().any(|v| v.point().near(&p))
                                || points.iter().any(|(q, _, _)| q.near(&p))
                            {
                                continue;
                            }
                            if let (Some(s), Some(t)) =
                                (curve_parameter(&curve_a, p), curve_parameter(&curve_b, p))
                            {
                                if curve_a
                                    .der(s)
                                    .normalize()
                                    .cross(curve_b.der(t).normalize())
                                    .so_small()
                                {
                                    continue;
                                }
                            }
                            points.push((p, curve_a.clone(), curve_b.clone()));
                        }
                    }
                }
            }
        }
    }
    for (p, curve_a, curve_b) in points {
        let s = curve_a.search_nearest_parameter(p, None, 100)?;
        let t = curve_b.search_nearest_parameter(p, None, 100)?;
        let (s, t) = algo::curve::search_intersection_parameter(&curve_a, &curve_b, (s, t), 100)?;
        let p = curve_a.subs(s);
        ParameterKind::try_new(s, curve_a.range_tuple())?;
        ParameterKind::try_new(t, curve_b.range_tuple())?;
        if !p.near(&curve_b.subs(t)) {
            return None;
        }
        let (pv, gv) = (Vertex::new(p), Vertex::new(p));
        insert_vertex(a, &pv, &gv)?;
        insert_vertex(b, &pv, &gv)?;
    }
    Some(())
}

/// Where two segments cross, if they do.
fn segments_cross([a0, a1]: [Point3; 2], [b0, b1]: [Point3; 2]) -> Option<Point3> {
    let (da, db, r) = (a1 - a0, b1 - b0, a0 - b0);
    let (aa, bb, ab) = (da.dot(da), db.dot(db), da.dot(db));
    let denom = aa * bb - ab * ab;
    if denom <= TOLERANCE2 * aa * bb {
        return None;
    }
    let s = (ab * db.dot(r) - bb * da.dot(r)) / denom;
    let t = (aa * db.dot(r) - ab * da.dot(r)) / denom;
    if !(0.0..=1.0).contains(&s) || !(0.0..=1.0).contains(&t) {
        return None;
    }
    let (p, q) = (a0 + da * s, b0 + db * t);
    p.near(&q).then(|| p.midpoint(q))
}

pub(super) fn curve_parameter<C>(curve: &C, point: Point3) -> Option<f64>
where C: BoundedCurve<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>
{
    let (a, b) = curve.range_tuple();
    let mut t = curve
        .search_nearest_parameter(point, None, 100)?
        .clamp(a, b);
    // Intersection-curve searches return a leader parameter. Refine it on the exact curve.
    for _ in 0..20 {
        let delta = point - curve.subs(t);
        if delta.so_small() {
            return Some(t);
        }
        let tangent = curve.der(t);
        let next = (t + delta.dot(tangent) / tangent.magnitude2()).clamp(a, b);
        if !next.is_finite() || next == t {
            return None;
        }
        t = next;
    }
    curve.subs(t).near(&point).then_some(t)
}

fn contains_curve<C>(a: &C, b: &C) -> bool
where C: BoundedCurve<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>
{
    let (t0, t1) = a.range_tuple();
    [0.25, 0.5, 0.75]
        .into_iter()
        .all(|f| curve_parameter(b, a.subs(t0 + (t1 - t0) * f)).is_some())
}

/// Replaces each piece of the boundary of `b` that coincides with a piece of the boundary of
/// `a` by that piece, in every loop of the shell of `b`.
///
/// Two faces with opposite normals whose regions lie on opposite sides of the piece fold onto
/// each other there; their solids touch only along the piece, and a merged edge would make the
/// result non-manifold. Their pieces stay apart. Faces running the piece the same way relative
/// to their normals have their regions on the same side.
fn merge_shared_pieces<C>(
    a: &FaceLoops<'_, C>,
    b: &mut FaceLoops<'_, C>,
    same_normal: bool,
    periodic: bool,
) where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let poly_a = &a.poly[a.index];
    let mut pairs = Vec::new();
    for (wb, wire) in b.poly[b.index].iter().enumerate() {
        for (eb, edge_b) in wire.iter().enumerate() {
            let found = poly_a.iter().enumerate().find_map(|(wa, wire)| {
                wire.iter().enumerate().find_map(|(ea, edge_a)| {
                    let same_direction =
                        edge_a.front() == edge_b.front() && edge_a.back() == edge_b.back();
                    let same_ends = same_direction
                        || (edge_a.front() == edge_b.back() && edge_a.back() == edge_b.front());
                    let curve_a = a.geom[a.index][wa][ea].curve();
                    let curve_b = b.geom[b.index][wb][eb].curve();
                    let same_middle = if periodic {
                        contains_curve(&curve_a, &curve_b)
                    } else {
                        midpoint(&edge_a.curve()).near(&midpoint(&edge_b.curve()))
                            || contains_curve(&curve_a, &curve_b)
                    };
                    let merge = edge_a.id() != edge_b.id()
                        && same_ends
                        && same_middle
                        && (same_normal || !same_direction);
                    merge.then_some((wa, ea))
                })
            });
            if let Some((wa, ea)) = found {
                pairs.push(((wa, ea), (wb, eb)));
            }
        }
    }
    for ((wa, ea), (wb, eb)) in pairs {
        let poly_b = b.poly[b.index][wb][eb].absolute_clone();
        let mut poly_a = a.poly[a.index][wa][ea].absolute_clone();
        let mut geom_a = a.geom[a.index][wa][ea].absolute_clone();
        if poly_a.front() != poly_b.front() {
            poly_a.invert();
            geom_a.invert();
        }
        let geom_id = b.geom[b.index][wb][eb].id();
        b.poly.swap_edge_into_wire(poly_b.id(), &wire![poly_a]);
        b.geom.swap_edge_into_wire(geom_id, &wire![geom_a]);
    }
}

fn midpoint(polyline: &PolylineCurve) -> Point3 {
    let (a, b) = polyline.range_tuple();
    polyline.subs(a.midpoint(b))
}

/// The boundaries of `face` in the parameter space of `surface`, counterclockwise.
fn parameter_boundaries<S>(
    face: &PolyFace,
    surface: &S,
    counterclockwise: bool,
) -> Option<Vec<Boundary2D>>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    face.absolute_boundaries()
        .iter()
        .map(|wire| {
            let mut hint = None;
            let mut boundary = Vec::new();
            for edge in wire.iter() {
                let polyline = edge.oriented_curve();
                for &p in &polyline[..polyline.len() - 1] {
                    let uv = parameter(surface, p, hint)?;
                    hint = Some(uv);
                    boundary.push(Point2::from(uv));
                }
            }
            let mut boundary = Boundary2D::from(boundary);
            if !counterclockwise {
                boundary.invert();
            }
            Some(boundary)
        })
        .collect()
}

/// Adds the pieces of the boundary of `from` inside the face of `into` as cut edges of `into`,
/// oriented so that the region of `from` is on their left.
fn add_cut_edges<C, S>(
    into: &mut FaceLoops<'_, C>,
    from: &FaceLoops<'_, C>,
    surface: &S,
    region: &[Boundary2D],
    same_normal: bool,
    normal: impl Fn(Point3) -> Option<Vector3>,
) -> Option<()>
where
    C: BoundedCurve<Point = Point3, Vector = Vector3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let present: Vec<_> = into.poly[into.index]
        .iter()
        .flat_map(|wire| wire.iter().map(|edge| edge.id()))
        .collect();
    let inside = |curve: C, poly: PolylineCurve| {
        let (a, b) = curve.range_tuple();
        let p = if surface.u_period().is_some() || surface.v_period().is_some() {
            curve.subs(a.midpoint(b))
        } else {
            let (a, b) = poly.range_tuple();
            poly.subs(a.midpoint(b))
        };
        parameter(surface, p, None)
            .is_some_and(|uv| polyline_curve::include(region, Point2::from(uv)))
    };
    let mut pieces = Vec::new();
    for (w, wire) in from.poly[from.index].iter().enumerate() {
        for (e, edge) in wire.iter().enumerate() {
            if !present.contains(&edge.id())
                && inside(from.geom[from.index][w][e].curve(), edge.curve())
            {
                pieces.push((w, e));
            }
        }
    }
    for (w, e) in pieces {
        let mut poly = from.poly[from.index][w][e].clone();
        let mut geom = from.geom[from.index][w][e].clone();
        if !same_normal {
            poly.invert();
            geom.invert();
        }
        if surface.u_period().is_some() || surface.v_period().is_some() {
            let positions =
                into.geom[into.index].add_edge(geom, ShapesOpStatus::Unknown, &normal)?;
            into.poly[into.index].add_edge_at(poly, ShapesOpStatus::Unknown, positions);
        } else {
            let positions =
                into.poly[into.index].add_edge(poly, ShapesOpStatus::Unknown, &normal)?;
            into.geom[into.index].add_edge_at(geom, ShapesOpStatus::Unknown, positions);
        }
    }
    Some(())
}

/// Gives `overlap` to every wire of `a` whose region lies under the face of `b`.
///
/// A piece of the boundary of `a` decides it: a piece missing from the loops of `b` lies
/// outside `b`; a piece present once is boundary of `b`, which lies on its left if the two
/// faces run it the same way relative to their normals; a piece present twice cuts `b`, so it
/// is inside.
fn mark_overlap<C>(
    a: &mut FaceLoops<'_, C>,
    b: &FaceLoops<'_, C>,
    same_normal: bool,
    overlap: ShapesOpStatus,
) {
    let poly_b = &b.poly[b.index];
    let mut wires = Vec::new();
    for (w, wire) in a.poly[a.index].iter().enumerate() {
        for edge in wire.iter() {
            let in_b: Vec<bool> = poly_b
                .iter()
                .flat_map(|wire| wire.iter())
                .filter(|other| other.id() == edge.id())
                .map(|other| other.orientation())
                .collect();
            let b_on_left = match in_b[..] {
                [] => false,
                [orientation] => (orientation == edge.orientation()) == same_normal,
                _ => true,
            };
            if b_on_left && !wires.contains(&w) {
                wires.push(w);
            }
        }
    }
    for w in wires {
        a.poly[a.index][w].status = overlap;
        a.geom[a.index][w].status = overlap;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{
        atomic::{AtomicUsize, Ordering},
        Arc,
    };
    #[derive(Clone, Debug)]
    struct CountedPlane {
        plane: Plane,
        nearest: Arc<AtomicUsize>,
    }

    impl ParametricSurface for CountedPlane {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, u: f64, v: f64) -> Point3 { self.plane.subs(u, v) }
        fn uder(&self, u: f64, v: f64) -> Vector3 { self.plane.uder(u, v) }
        fn vder(&self, u: f64, v: f64) -> Vector3 { self.plane.vder(u, v) }
        fn uuder(&self, u: f64, v: f64) -> Vector3 { self.plane.uuder(u, v) }
        fn uvder(&self, u: f64, v: f64) -> Vector3 { self.plane.uvder(u, v) }
        fn vvder(&self, u: f64, v: f64) -> Vector3 { self.plane.vvder(u, v) }
        fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Vector3 {
            self.plane.der_mn(m, n, u, v)
        }
    }
    impl ParametricSurface3D for CountedPlane {}
    impl SearchNearestParameter<D2> for CountedPlane {
        type Point = Point3;
        fn search_nearest_parameter<H: Into<SPHint2D>>(
            &self,
            point: Point3,
            hint: H,
            trials: usize,
        ) -> Option<(f64, f64)> {
            self.nearest.fetch_add(1, Ordering::Relaxed);
            self.plane.search_nearest_parameter(point, hint, trials)
        }
    }

    #[test]
    fn noncoincident_pairs_skip_own_surface_projection() {
        let own = CountedPlane {
            plane: Plane::xy(),
            nearest: Arc::default(),
        };
        let other = CountedPlane {
            plane: Plane::xy().transformed(Matrix4::from_translation(Vector3::unit_z())),
            nearest: Arc::default(),
        };
        let mesh = PolygonMesh::new(
            StandardAttributes {
                positions: vec![Point3::new(0.2, 0.3, 0.)],
                ..Default::default()
            },
            Faces::default(),
        );
        assert_eq!(coincidence(&own, &mesh, &other, &mesh), None);
        assert_eq!(own.nearest.load(Ordering::Relaxed), 0);
        assert_eq!(other.nearest.load(Ordering::Relaxed), 1);
    }
}
