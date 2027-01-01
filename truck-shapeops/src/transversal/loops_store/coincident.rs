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
    pub chord_error: f64,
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
) -> Option<(bool, f64)>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let sense = |p: Point3, own: &S, other: &S| -> Option<(bool, f64)> {
        let (u1, v1) = parameter(other, p, None)?;
        let point = other.subs(u1, v1);
        if !point.near(&p) {
            return None;
        }
        let (u0, v0) = parameter(own, p, None)?;
        let flat = |s: &S, u, v| {
            let n = s.normal(u, v);
            [s.uuder(u, v), s.uvder(u, v), s.vvder(u, v)]
                .into_iter()
                .all(|d| n.dot(d).abs() <= TOLERANCE2)
        };
        let precision = if flat(own, u0, v0) && flat(other, u1, v1) {
            let scale = 1.
                + p.to_vec().magnitude()
                + own.uder(u0, v0).magnitude()
                + own.vder(u0, v0).magnitude()
                + other.uder(u1, v1).magnitude()
                + other.vder(u1, v1).magnitude();
            (BOOLEAN_IDENTITY * scale).min(TOLERANCE)
        } else {
            TOLERANCE
        };
        let n = other.normal(u1, v1);
        if n.dot(p - point).abs() > precision * n.magnitude() {
            return None;
        }
        let (n0, n1) = (own.normal(u0, v0), other.normal(u1, v1));
        n0.cross(n1)
            .so_small()
            .then(|| (n0.dot(n1) > 0.0, precision))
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
    let (first, mut precision) = senses.next()??;
    for sense in senses {
        let (same, tolerance) = sense?;
        if same != first {
            return None;
        }
        precision = precision.max(tolerance);
    }
    Some((first, precision))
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
    precision: f64,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let periodic = surface.u_period().is_some() || surface.v_period().is_some();
    unify_vertices(a, b, precision)?;
    unify_vertices(b, a, precision)?;
    if periodic {
        add_chart_crossings(a, b, surface)?;
    } else {
        add_spatial_crossings(a, b, precision)?;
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

/// Puts a vertex on both boundaries where they cross.
fn add_spatial_crossings<C>(
    a: &mut FaceLoops<'_, C>,
    b: &mut FaceLoops<'_, C>,
    precision: f64,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let mut points: Vec<Point3> = Vec::new();
    for (wa, wire_a) in a.poly[a.index].iter().enumerate() {
        for (ea, edge_a) in wire_a.iter().enumerate() {
            let curve_a = edge_a.curve();
            let bounds_a: BoundingBox<Point3> = curve_a.iter().collect();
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
                            && (a.iter().zip(b.iter()).all(|(p, q)| p.near2(q))
                                || a.iter().zip(b.iter().rev()).all(|(p, q)| p.near2(q)))
                        {
                            continue;
                        }
                    }
                    let ends = [edge_a.front(), edge_a.back(), edge_b.front(), edge_b.back()];
                    let curve_b = edge_b.curve();
                    let bounds_b: BoundingBox<Point3> = curve_b.iter().collect();
                    if (0..3).any(|i| {
                        bounds_a.max()[i] + precision < bounds_b.min()[i]
                            || bounds_b.max()[i] + precision < bounds_a.min()[i]
                    }) {
                        continue;
                    }
                    for seg_a in curve_a.windows(2) {
                        for seg_b in curve_b.windows(2) {
                            let Some(p) = segments_cross(
                                [seg_a[0], seg_a[1]],
                                [seg_b[0], seg_b[1]],
                                precision,
                            ) else {
                                continue;
                            };
                            if ends.iter().any(|v| v.point().distance(p) <= precision)
                                || points.iter().any(|q| q.distance(p) <= precision)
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
        let (wa, ea, _) = a.poly[a.index].search_parameter_with_tolerance(p, precision)?;
        let (wb, eb, _) = b.poly[b.index].search_parameter_with_tolerance(p, precision)?;
        let curve_a = a.geom[a.index][wa][ea].curve();
        let curve_b = b.geom[b.index][wb][eb].curve();
        let s = curve_a.search_nearest_parameter(p, None, 100)?;
        let t = curve_b.search_nearest_parameter(p, None, 100)?;
        let Some((s, t)) =
            algo::curve::search_intersection_parameter(&curve_a, &curve_b, (s, t), 100)
        else {
            continue;
        };
        if s < curve_a.range_tuple().0
            || s > curve_a.range_tuple().1
            || t < curve_b.range_tuple().0
            || t > curve_b.range_tuple().1
        {
            continue;
        }
        let (point, _) = (curve_a.try_subs(s)?, curve_b.try_subs(t)?);
        let (da, db) = (curve_a.der(s), curve_b.der(t));
        if da.cross(db).magnitude2() <= TOLERANCE2 * da.magnitude2() * db.magnitude2() {
            continue;
        }
        let (pv, gv) = (Vertex::new(p), Vertex::new(point));
        insert_vertex(a, &pv, &gv, precision)?;
        insert_vertex(b, &pv, &gv, precision)?;
    }
    Some(())
}

/// Puts the vertices of `from` that lie on the boundary of `into` onto that boundary, so both
/// faces use the same vertex there.
fn unify_vertices<C>(
    from: &FaceLoops<'_, C>,
    into: &mut FaceLoops<'_, C>,
    tolerance: f64,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let mut vertices = Vec::new();
    let mut seen = rustc_hash::FxHashSet::default();
    for (w, wire) in from.poly[from.index].iter().enumerate() {
        for (e, edge) in wire.iter().enumerate() {
            if seen.insert(edge.front().id()) {
                let gv = from.geom[from.index][w][e].front().clone();
                vertices.push((edge.front().clone(), gv));
            }
        }
    }
    for (pv, gv) in vertices {
        insert_vertex(into, &pv, &gv, tolerance)?;
    }
    Some(())
}

pub(super) fn insert_vertex<C>(
    into: &mut FaceLoops<'_, C>,
    pv: &Vertex<Point3>,
    gv: &Vertex<Point3>,
    tolerance: f64,
) -> Option<()>
where
    C: Cut<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let point = gv.point();
    let margin = into.chord_error + tolerance;
    let position = into.geom[into.index]
        .iter()
        .enumerate()
        .find_map(|(w, wire)| {
            wire.iter().enumerate().find_map(|(e, edge)| {
                // A plate can already contain hundreds of earlier cuts. Only
                // project onto curves within the chord error of their polylines.
                let polyline = into.poly[into.index][w][e].curve();
                let bounds: BoundingBox<Point3> = polyline.iter().collect();
                if (0..3).any(|i| {
                    point[i] < bounds.min()[i] - margin || point[i] > bounds.max()[i] + margin
                }) {
                    return None;
                }
                let curve = edge.curve();
                let t = curve_parameter_with_tolerance(&curve, point, tolerance)?;
                let kind = if point.distance(edge.absolute_front().point()) <= tolerance {
                    ParameterKind::Front
                } else if point.distance(edge.absolute_back().point()) <= tolerance {
                    ParameterKind::Back
                } else {
                    ParameterKind::try_new(t, curve.range_tuple())?
                };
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
                Edge::try_new(edge.front(), pv, first).ok()?,
                Edge::try_new(pv, edge.back(), second).ok()?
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
                            let Some(uv) = segments_cross(
                                [seg_a[0], seg_a[1]],
                                [seg_b[0], seg_b[1]],
                                BOOLEAN_IDENTITY,
                            ) else {
                                continue;
                            };
                            let p = surface.try_subs(uv.x, uv.y)?;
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
        let p = curve_a.try_subs(s)?;
        ParameterKind::try_new(s, curve_a.range_tuple())?;
        ParameterKind::try_new(t, curve_b.range_tuple())?;
        if !p.near(&curve_b.try_subs(t)?) {
            return None;
        }
        let (pv, gv) = (Vertex::new(p), Vertex::new(p));
        insert_vertex(a, &pv, &gv, TOLERANCE)?;
        insert_vertex(b, &pv, &gv, TOLERANCE)?;
    }
    Some(())
}

/// Where two segments cross, if they do.
fn segments_cross([a0, a1]: [Point3; 2], [b0, b1]: [Point3; 2], precision: f64) -> Option<Point3> {
    let (da, db, r) = (a1 - a0, b1 - b0, b0 - a0);
    let normal = da.cross(db);
    let denom = normal.magnitude2();
    if denom <= TOLERANCE2 * da.magnitude2() * db.magnitude2() {
        return None;
    }
    let s = r.cross(db).dot(normal) / denom;
    let t = r.cross(da).dot(normal) / denom;
    if !(0.0..=1.0).contains(&s) || !(0.0..=1.0).contains(&t) {
        return None;
    }
    let (p, q) = (a0 + da * s, b0 + db * t);
    (p.distance(q) <= precision).then(|| p.midpoint(q))
}

pub(super) fn curve_parameter<C>(curve: &C, point: Point3) -> Option<f64>
where C: BoundedCurve<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>
{
    curve_parameter_with_tolerance(curve, point, TOLERANCE)
}

pub(in crate::transversal) fn curve_parameter_with_tolerance<C>(
    curve: &C,
    point: Point3,
    tolerance: f64,
) -> Option<f64>
where
    C: BoundedCurve<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>,
{
    let (a, b) = curve.range_tuple();
    for t in [a, b] {
        if curve.try_subs(t)?.distance2(point) <= tolerance * tolerance {
            return Some(t);
        }
    }
    let mut t = curve
        .search_nearest_parameter(point, None, 100)?
        .clamp(a, b);
    // Intersection-curve searches return a leader parameter. Refine it on the exact curve.
    for _ in 0..20 {
        let delta = point - curve.try_subs(t)?;
        if delta.magnitude2() <= tolerance * tolerance {
            return Some(t);
        }
        let tangent = curve.der(t);
        let next = (t + delta.dot(tangent) / tangent.magnitude2()).clamp(a, b);
        if !next.is_finite() || next == t {
            return None;
        }
        t = next;
    }
    (curve.try_subs(t)?.distance2(point) <= tolerance * tolerance).then_some(t)
}

fn contains_curve<C>(a: &C, b: &C) -> bool
where C: BoundedCurve<Point = Point3, Vector = Vector3> + SearchNearestParameter<D1, Point = Point3>
{
    let (t0, t1) = a.range_tuple();
    [0.25, 0.5, 0.75].into_iter().all(|f| {
        let point = a.try_subs(t0 + (t1 - t0) * f);
        point.is_some_and(|p| curve_parameter(b, p).is_some())
    })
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
                        midpoint(&edge_a.curve()).near2(&midpoint(&edge_b.curve()))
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
            curve.try_subs(a.midpoint(b))?
        } else {
            let (a, b) = poly.range_tuple();
            poly.subs(a.midpoint(b))
        };
        Some(parameter(surface, p, None).is_some_and(|uv| {
            polyline_curve::include_with_tolerance(region, Point2::from(uv), BOOLEAN_IDENTITY)
        }))
    };
    let mut pieces = Vec::new();
    for (w, wire) in from.poly[from.index].iter().enumerate() {
        for (e, edge) in wire.iter().enumerate() {
            if !present.contains(&edge.id())
                && inside(from.geom[from.index][w][e].curve(), edge.curve())?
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
    #[derive(Clone, Debug)]
    struct CountedLine {
        line: Line<Point3>,
        searches: Arc<AtomicUsize>,
    }
    impl ParametricCurve for CountedLine {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, t: f64) -> Point3 { self.line.subs(t) }
        fn der(&self, t: f64) -> Vector3 { self.line.der(t) }
        fn der2(&self, t: f64) -> Vector3 { self.line.der2(t) }
        fn der_n(&self, n: usize, t: f64) -> Vector3 { self.line.der_n(n, t) }
        fn parameter_range(&self) -> ParameterRange { self.line.parameter_range() }
    }
    impl BoundedCurve for CountedLine {}
    impl SearchNearestParameter<D1> for CountedLine {
        type Point = Point3;
        fn search_nearest_parameter<H: Into<SPHint1D>>(
            &self,
            p: Point3,
            hint: H,
            trials: usize,
        ) -> Option<f64> {
            self.searches.fetch_add(1, Ordering::Relaxed);
            self.line.search_nearest_parameter(p, hint, trials)
        }
    }

    #[test]
    fn exact_curve_endpoints_skip_inverse_search_without_expanding_identity() {
        let line = CountedLine {
            line: Line(Point3::origin(), Point3::new(1., 0., 0.)),
            searches: Arc::default(),
        };
        let tolerance = BOOLEAN_IDENTITY;
        for t in [0., 1.] {
            assert_eq!(
                curve_parameter_with_tolerance(&line, line.subs(t), tolerance),
                Some(t)
            );
        }
        assert_eq!(line.searches.load(Ordering::Relaxed), 0);
        assert_eq!(
            curve_parameter_with_tolerance(&line, Point3::new(0.5, 0., 0.), tolerance),
            Some(0.5)
        );
        for p in [
            Point3::new(0., 2. * tolerance, 0.),
            Point3::new(1. + 2. * tolerance, 0., 0.),
        ] {
            assert_eq!(curve_parameter_with_tolerance(&line, p, tolerance), None);
        }
        assert_eq!(line.searches.load(Ordering::Relaxed), 3);
        let circle = truck_modeling::Curve::Conic(Processor::new(TrimmedCurve::new(
            UnitCircle::<Point3>::new(),
            (0., std::f64::consts::TAU),
        )));
        assert_eq!(
            curve_parameter_with_tolerance(&circle, circle.subs(0.), tolerance),
            Some(0.)
        );
        let reversed = circle.inverse();
        assert_eq!(
            curve_parameter_with_tolerance(&reversed, reversed.subs(0.), tolerance),
            Some(0.)
        );
    }
}
