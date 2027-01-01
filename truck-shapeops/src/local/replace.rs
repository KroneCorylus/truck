//! Replacing the surfaces of faces and re-intersecting them with their neighbours.

use super::{
    intersect::{domain_on, project},
    LocalOpError,
};
use super::{locate_failure, Failure};
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_geometry::prelude::*;
use truck_modeling::*;

/// How far, as a fraction of its diagonal, the parameter rectangle of a face is extended when
/// its surface is intersected with a neighbour's.
pub(super) const MARGIN: f64 = 10.0;

/// The faces of a solid in order, with the faces across every edge and the edges at every vertex.
pub(super) struct Incidence {
    pub faces: Vec<Face>,
    pub index: HashMap<FaceID, usize>,
    pub faces_of_edge: HashMap<EdgeID, Vec<usize>>,
    /// absolute edges
    pub edges_of_vertex: HashMap<VertexID, Vec<Edge>>,
}

impl Incidence {
    pub fn new(solid: &Solid) -> Self {
        let faces: Vec<Face> = solid.face_iter().cloned().collect();
        let index = faces.iter().enumerate().map(|(i, f)| (f.id(), i)).collect();
        let mut faces_of_edge: HashMap<EdgeID, Vec<usize>> = HashMap::default();
        let mut edges_of_vertex: HashMap<VertexID, Vec<Edge>> = HashMap::default();
        for (i, face) in faces.iter().enumerate() {
            for edge in face.edge_iter() {
                faces_of_edge.entry(edge.id()).or_default().push(i);
                for vertex in [edge.front(), edge.back()] {
                    let edges = edges_of_vertex.entry(vertex.id()).or_default();
                    if edges.iter().all(|e| e.id() != edge.id()) {
                        edges.push(edge.absolute_clone());
                    }
                }
            }
        }
        Self {
            faces,
            index,
            faces_of_edge,
            edges_of_vertex,
        }
    }
}

/// `face` with its loops mapped through `new_edges`: an edge mapped to `None` is left out, one
/// mapped to a new edge takes it with the loop's orientation, and the others stay. The loops are
/// the face's oriented loops, so `surface` must be its oriented surface. `source` is the input
/// face a failure is reported against, and `stage` where the new loops do not make a face.
pub(super) fn rebuild_face(
    face: &Face,
    new_edges: &HashMap<EdgeID, Option<Edge>>,
    surface: Surface,
    source: FaceID,
    stage: &'static str,
) -> Result<Face, Failure> {
    let loops: Vec<Wire> = face
        .boundaries()
        .into_iter()
        .map(|wire| {
            wire.iter()
                .filter_map(|edge| match new_edges.get(&edge.id()) {
                    Some(Some(new)) if edge.orientation() => Some(new.clone()),
                    Some(Some(new)) => Some(new.inverse()),
                    Some(None) => None,
                    None => Some(edge.clone()),
                })
                .collect()
        })
        .collect();
    let surface = match &surface {
        Surface::RevolutedCurve(processor)
            if processor.transform().invert().is_some()
                && matches!(
                    surface.elementary(),
                    Some((Elementary::Cylinder { .. } | Elementary::Cone { .. }, _))
                ) =>
        {
            let revolution = processor.entity();
            let axis = revolution.axis();
            let origin = revolution.origin();
            let inverse = processor.transform().invert().unwrap();
            let radial = |p: Point3| {
                let v = p - origin;
                v - axis * v.dot(axis)
            };
            let middle = loops
                .iter()
                .flat_map(|w| w.vertex_iter())
                .map(|v| radial(inverse.transform_point(v.point())))
                .sum::<Vector3>();
            if middle.so_small() {
                surface
            } else {
                let generator = revolution.entity_curve();
                let (a, b) = generator.range_tuple();
                let from = radial(generator.subs((a + b) / 2.)).normalize();
                let to = -middle.normalize();
                let angle = Rad(axis.dot(from.cross(to)).atan2(from.dot(to)));
                let rotation = Matrix4::from_translation(origin.to_vec())
                    * Matrix4::from_axis_angle(axis, angle)
                    * Matrix4::from_translation(-origin.to_vec());
                Surface::RevolutedCurve(processor.map_ref(|r| {
                    RevolutedCurve::by_revolution(
                        r.entity_curve().transformed(rotation),
                        origin,
                        axis,
                    )
                }))
            }
        }
        Surface::Extruded(extruded)
            if matches!(surface.elementary(), Some((Elementary::Cylinder { .. }, _))) =>
        {
            let vector = extruded.extruding_vector();
            let origin = extruded.entity_curve().front();
            let mut span = (0.0_f64, 1.0_f64);
            for edge in loops.iter().flat_map(|wire| wire.iter()) {
                if let Some(curve) = edge.curve().try_lift_up() {
                    // Positive rational weights put the boundary within its control hull.
                    if curve.control_points().iter().all(|p| p.w > 0.0) {
                        for point in curve.control_points() {
                            let t = (point.to_point() - origin).dot(vector) / vector.magnitude2();
                            span = (span.0.min(t), span.1.max(t));
                        }
                    }
                }
            }
            let points = loops
                .iter()
                .flat_map(|w| w.iter())
                .flat_map(|e| {
                    let c = e.oriented_curve();
                    let (a, b) = c.range_tuple();
                    (0..=16).map(move |i| c.try_subs(a + (b - a) * i as f64 / 16.))
                })
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| Failure::unsampled(source))?;
            let generator =
                super::intersect::extend_conic(extruded.entity_curve(), points.into_iter())
                    .transformed(Matrix4::from_translation(span.0 * vector));
            ExtrudedCurve::by_extrusion(generator, (span.1 - span.0) * vector).into()
        }
        _ => surface,
    };
    Face::try_new(loops, surface).map_err(|e| {
        Failure::new(
            LocalOpError::Unsupported { face: source },
            Code::InvalidOutputTopology,
            stage,
        )
        .source(e)
    })
}

/// `solid` with the faces in `rebuilt` replaced by index and the faces in `dropped` left out.
pub(super) fn rebuild_solid(
    solid: &Solid,
    rebuilt: &HashMap<usize, Face>,
    dropped: &HashSet<usize>,
) -> Result<Solid, truck_topology::errors::Error> {
    let mut next = 0;
    let shells: Vec<Shell> = solid
        .boundaries()
        .iter()
        .map(|shell| {
            shell
                .iter()
                .filter_map(|face| {
                    let i = next;
                    next += 1;
                    match rebuilt.get(&i) {
                        Some(face) => Some(face.clone()),
                        None if dropped.contains(&i) => None,
                        None => Some(face.clone()),
                    }
                })
                .collect()
        })
        .collect();
    Solid::try_new(shells)
}

/// Gives each face in `replacements` its new surface and rebuilds its boundary as the
/// intersection of that surface with the surfaces of its neighbours, with new vertices where the
/// new edges meet; the neighbours' loops follow, and their edges leaving the replaced face are
/// trimmed to the new vertices. Faces replaced together meet each other's new surfaces. The
/// input is not modified; the result shares with it whatever did not change.
///
/// The surfaces involved, new and old, must be planes, cylinders or cones as `elementary`
/// reports them, and exactly three faces must meet at every vertex of a replaced face; anything
/// else is [`LocalOpError::Unsupported`]. An edge between two faces neither of which is replaced
/// keeps its curve, trimmed or extended to its new vertex. A line or a conic is extended as it
/// is, an intersection curve by intersecting its faces again, and any other curve cannot be. A neighbour whose surface no longer meets the new one, or two new
/// edges that no longer meet at a vertex, is [`LocalOpError::NoIntersection`].
/// # Examples
/// ```
/// use truck_modeling::*;
/// use truck_shapeops::local::replace_surfaces;
/// let cube: Solid = primitive::cuboid(BoundingBox::from_iter([Point3::origin(), Point3::new(1.0, 1.0, 1.0)]));
/// let top = cube
///     .face_iter()
///     .find(|face| face.surface().subs(0.0, 0.0).z > 0.5)
///     .unwrap()
///     .id();
/// let higher = Surface::Plane(Plane::new(
///     Point3::new(0.0, 0.0, 2.0),
///     Point3::new(1.0, 0.0, 2.0),
///     Point3::new(0.0, 1.0, 2.0),
/// ));
/// let taller = replace_surfaces(&cube, &[(top, higher)]).unwrap();
/// assert_eq!(taller.face_iter().count(), 6);
/// assert!(taller.vertex_iter().any(|v| v.point().z == 2.0));
/// ```
pub fn replace_surfaces(
    solid: &Solid,
    replacements: &[(FaceID, Surface)],
) -> Result<Solid, LocalOpError<Surface>> {
    replace_surfaces_impl(solid, replacements).map_err(|e| e.legacy)
}

/// Diagnostic variant of [`super::replace_surfaces`], with input-relative locations and retained causes.
pub fn try_replace_surfaces(
    solid: &Solid,
    replacements: &[(FaceID, Surface)],
) -> Result<Solid, Diagnostic> {
    super::validate_solid(solid, "replace_surfaces")?;
    replace_surfaces_impl(solid, replacements).map_err(|e| {
        locate_failure(
            solid.face_iter(),
            &replacements.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            "replace_surfaces",
            e,
        )
    })
}

pub(super) fn replace_surfaces_impl(
    solid: &Solid,
    replacements: &[(FaceID, Surface)],
) -> Result<Solid, Failure> {
    replace_surfaces_with_curves(solid, replacements, &HashMap::default())
}

pub(super) fn replace_surfaces_with_curves(
    solid: &Solid,
    replacements: &[(FaceID, Surface)],
    contact_curves: &HashMap<EdgeID, Curve>,
) -> Result<Solid, Failure> {
    let Incidence {
        faces,
        index,
        faces_of_edge,
        edges_of_vertex,
    } = Incidence::new(solid);
    let mut new_surface: HashMap<usize, &Surface> = HashMap::default();
    for (face, surface) in replacements {
        let &i = index
            .get(face)
            .ok_or(LocalOpError::UnknownFace { face: *face })?;
        new_surface.insert(i, surface);
    }
    let effective = |i: usize| -> Surface {
        match new_surface.get(&i) {
            Some(&surface) => surface.clone(),
            None => faces[i].surface(),
        }
    };

    // the vertices of the replaced faces, the edges at them, and the faces across those edges
    let touched_vertices: Vec<Vertex> = {
        let mut seen = HashSet::default();
        new_surface
            .keys()
            .flat_map(|&i| faces[i].boundaries())
            .flat_map(|wire| wire.vertex_iter().collect::<Vec<_>>())
            .filter(|v| seen.insert(v.id()))
            .collect()
    };
    let touched_edges: Vec<Edge> = {
        let mut seen = HashSet::default();
        touched_vertices
            .iter()
            .flat_map(|v| edges_of_vertex[&v.id()].iter().cloned())
            .filter(|e| seen.insert(e.id()))
            .collect()
    };
    let touched_faces: HashSet<usize> = touched_edges
        .iter()
        .flat_map(|e| faces_of_edge[&e.id()].iter().copied())
        .collect();
    // the replaced face an offending face or edge is reported against
    let replaced_at = |edge: &Edge| -> usize {
        let across = &faces_of_edge[&edge.id()];
        across
            .iter()
            .copied()
            .find(|i| new_surface.contains_key(i))
            .unwrap_or(across[0])
    };
    let unsupported = |i: usize| LocalOpError::Unsupported {
        face: faces[i].id(),
    };
    let supported = |surface: &Surface| {
        matches!(
            surface.elementary(),
            Some((
                Elementary::Plane(_) | Elementary::Cylinder { .. } | Elementary::Cone { .. },
                _
            ))
        )
    };
    for &i in &touched_faces {
        if !supported(&effective(i))
            && (contact_curves.is_empty() || effective(i).elementary().is_none())
        {
            // reported against a replaced face next to it, or the first one
            let next_to = faces[i]
                .edge_iter()
                .flat_map(|e| faces_of_edge[&e.id()].clone())
                .find(|j| new_surface.contains_key(j));
            let first = index[&replacements[0].0];
            let mut failure = Failure::new(
                unsupported(next_to.unwrap_or(first)),
                Code::UnsupportedGeometry,
                "validate_surfaces",
            );
            failure.diagnostic.context.face_index = Some(i);
            return Err(failure);
        }
    }

    // the curve where the effective surfaces of two faces meet, nearest to the edge between them
    let intersect = |edge: &Edge, f0: usize, f1: usize| -> Result<Curve, Failure> {
        let (s0, s1) = (effective(f0), effective(f1));
        let domain = |i: usize, s: &Surface| {
            domain_on(s, &faces[i], MARGIN).ok_or_else(|| {
                Failure::new(
                    unsupported(i),
                    Code::ProjectionFailed,
                    "parameterize_boundary",
                )
            })
        };
        let curves =
            super::try_intersect_surfaces(&s0, domain(f0, &s0)?, &s1, domain(f1, &s1)?, 0.01);
        let (face, neighbour) = match new_surface.contains_key(&f0) {
            true => (f0, f1),
            false => (f1, f0),
        };
        let no_intersection = LocalOpError::NoIntersection {
            face: faces[face].id(),
            neighbour: faces[neighbour].id(),
        };
        match curves {
            Ok(curves) if curves.len() == 1 => Ok(curves[0].clone()),
            Ok(curves) if curves.is_empty() => Err(no_intersection.into()),
            Err(diagnostic) => Err(Failure {
                legacy: no_intersection,
                diagnostic,
            }),
            Ok(curves) => {
                let original = edge.curve();
                let (a, b) = original.range_tuple();
                let unsampled = || Failure::unsampled(faces[face].id());
                let point = original.try_subs((a + b) / 2.).ok_or_else(unsampled)?;
                let nearest = curves
                    .into_iter()
                    .filter_map(|curve| {
                        let t = curve.search_nearest_parameter(point, None, 100)?;
                        let found = curve.try_subs(t).ok_or_else(unsampled);
                        Some(found.map(|found| (found.distance2(point), curve)))
                    })
                    .collect::<Result<Vec<_>, Failure>>()?
                    .into_iter()
                    .min_by(|(a, _), (b, _)| a.total_cmp(b))
                    .ok_or(no_intersection)?;
                Ok(nearest.1)
            }
        }
    };

    // an edge between two faces neither of which is replaced keeps its curve; one between
    // faces whose effective surfaces coincide, like the seams of a drafted boss, is not an
    // intersection and takes its old line projected onto the new surface
    let mut new_curves: HashMap<EdgeID, Curve> = HashMap::default();
    for edge in &touched_edges {
        let across = &faces_of_edge[&edge.id()];
        let [f0, f1] = across[..] else {
            return Err(Failure::new(
                unsupported(replaced_at(edge)),
                Code::UnsupportedTopology,
                "validate_incidence",
            ));
        };
        if !new_surface.contains_key(&f0) && !new_surface.contains_key(&f1) {
            new_curves.insert(edge.id(), edge.curve());
            continue;
        }
        if let Some(curve) = contact_curves.get(&edge.id()) {
            new_curves.insert(edge.id(), curve.clone());
            continue;
        }
        let (s0, s1) = (effective(f0), effective(f1));
        if coincide(&s0, &s1) {
            let Curve::Line(Line(p, q)) = edge.curve() else {
                return Err(Failure::new(
                    unsupported(replaced_at(edge)),
                    Code::UnsupportedGeometry,
                    "rebuild_seam",
                ));
            };
            let (p, q) = (project(&s0, p), project(&s0, q));
            let (Some(p), Some(q)) = (p, q) else {
                return Err(Failure::new(
                    unsupported(replaced_at(edge)),
                    Code::ProjectionFailed,
                    "rebuild_seam",
                ));
            };
            new_curves.insert(edge.id(), Curve::Line(Line(p, q)));
            continue;
        }
        new_curves.insert(edge.id(), intersect(edge, f0, f1)?);
    }

    let mut new_vertices: HashMap<VertexID, Vertex> = HashMap::default();
    for vertex in &touched_vertices {
        let edges = &edges_of_vertex[&vertex.id()];
        let faces_here: HashSet<usize> = edges
            .iter()
            .flat_map(|e| faces_of_edge[&e.id()].iter().copied())
            .collect();
        if (faces_here.len() != 3 || edges.len() != 3) && contact_curves.is_empty() {
            return Err(Failure::new(
                unsupported(replaced_at(&edges[0])),
                Code::UnsupportedTopology,
                "validate_incidence",
            ));
        }
        // the pair of new curves crossing most squarely at the old vertex: two arcs of one
        // circle, as at the seam of a cylinder, meet in no isolated point
        let point = vertex.point();
        let tangent = |e: &Edge| -> Option<Vector3> {
            let curve = &new_curves[&e.id()];
            let t = curve.search_nearest_parameter(point, None, 100)?;
            curve.is_resolved(t).then(|| curve.der(t).normalize())
        };
        let tangents: Vec<Option<Vector3>> = edges.iter().map(tangent).collect();
        let mut best = None;
        for i in 0..edges.len() {
            for j in i + 1..edges.len() {
                if let (Some(a), Some(b)) = (tangents[i], tangents[j]) {
                    let crossing = a.cross(b).magnitude();
                    if best.is_none_or(|(_, _, c)| crossing > c) {
                        best = Some((i, j, crossing));
                    }
                }
            }
        }
        let Some((i, j, _)) = best else {
            return Err(Failure::new(
                unsupported(replaced_at(&edges[0])),
                Code::ProjectionFailed,
                "find_vertex",
            ));
        };
        let (e0, e1) = (&edges[i], &edges[j]);
        let (c0, c1) = (&new_curves[&e0.id()], &new_curves[&e1.id()]);
        let hint = (
            c0.search_nearest_parameter(point, None, 100),
            c1.search_nearest_parameter(point, None, 100),
        );
        let met = match hint {
            (Some(t0), Some(t1)) => {
                algo::curve::search_intersection_parameter(c0, c1, (t0, t1), 100)
            }
            _ => None,
        };
        let meeting = met.and_then(|(t0, t1)| {
            let (p, q) = (c0.try_subs(t0)?, c1.try_subs(t1)?);
            p.near(&q).then_some(p)
        });
        let Some(point) = meeting else {
            let across = &faces_of_edge[&e1.id()];
            let face = replaced_at(e0);
            let neighbour = across
                .iter()
                .copied()
                .find(|&i| i != face)
                .unwrap_or(across[0]);
            return Err(Failure::new(
                LocalOpError::NoIntersection {
                    face: faces[face].id(),
                    neighbour: faces[neighbour].id(),
                },
                Code::IntersectionFailed,
                "find_vertex",
            ));
        };
        // a vertex that does not move stays the same object, bit for bit
        if !contact_curves.is_empty()
            && edges.iter().any(|edge| {
                let curve = &new_curves[&edge.id()];
                curve
                    .search_nearest_parameter(point, None, 100)
                    .and_then(|t| curve.try_subs(t))
                    .is_none_or(|p| !p.near(&point))
            })
        {
            return Err(Failure::new(
                unsupported(replaced_at(&edges[0])),
                Code::IntersectionFailed,
                "find_vertex",
            ));
        }
        let new = match point.near(&vertex.point()) {
            true => vertex.clone(),
            false => Vertex::new(point),
        };
        new_vertices.insert(vertex.id(), new);
    }

    let new_edges: HashMap<EdgeID, Option<Edge>> = touched_edges
        .iter()
        .map(|edge| {
            let end = |v: &Vertex| {
                new_vertices
                    .get(&v.id())
                    .cloned()
                    .unwrap_or_else(|| v.clone())
            };
            let (front, back) = (end(edge.front()), end(edge.back()));
            let trim = |curve: &Curve| trimmed(curve, front.point(), back.point());
            let old = &new_curves[&edge.id()];
            let mut curve = trim(old);
            let across = &faces_of_edge[&edge.id()];
            let kept = across.iter().all(|i| !new_surface.contains_key(i));
            if curve.is_none() && kept && matches!(old, Curve::IntersectionCurve(_)) {
                curve = trim(&intersect(edge, across[0], across[1])?);
            }
            let curve = curve.ok_or_else(|| {
                Failure::new(
                    unsupported(replaced_at(edge)),
                    Code::ProjectionFailed,
                    "trim_edges",
                )
            })?;
            Ok((edge.id(), Some(Edge::new(&front, &back, curve))))
        })
        .collect::<Result<_, Failure>>()?;

    let orientation: HashMap<usize, bool> = new_surface
        .iter()
        .map(|(&i, surface)| {
            let old = faces[i].oriented_surface();
            let (u, v) = old.try_range_tuple();
            let mid = |r: Option<(f64, f64)>| r.map_or(0.5, |(a, b)| (a + b) / 2.0);
            let outward = old.normal(mid(u), mid(v));
            let point = old.subs(mid(u), mid(v));
            let (u, v) = surface
                .search_nearest_parameter(point, None, 100)
                .ok_or_else(|| {
                    Failure::new(unsupported(i), Code::ProjectionFailed, "orient_face")
                })?;
            Ok((i, surface.normal(u, v).dot(outward) > 0.0))
        })
        .collect::<Result<_, Failure>>()?;
    let rebuilt = |i: usize| -> Result<Face, Failure> {
        let (surface, flip) = match new_surface.get(&i) {
            None => (faces[i].oriented_surface(), false),
            Some(&surface) => (surface.clone(), !orientation[&i]),
        };
        let stage = "validate_output";
        let face = rebuild_face(&faces[i], &new_edges, surface, faces[i].id(), stage)?;
        if !flip {
            return Ok(face);
        }
        let loops = face.boundaries().iter().map(Wire::inverse).collect();
        Face::try_new(loops, face.surface())
            .map(|face| face.inverse())
            .map_err(|e| Failure::new(unsupported(i), Code::InvalidOutputTopology, stage).source(e))
    };
    let rebuilt: HashMap<usize, Face> = touched_faces
        .iter()
        .map(|&i| Ok((i, rebuilt(i)?)))
        .collect::<Result<_, Failure>>()?;
    let first = replacements.first().map(|(face, _)| *face);
    rebuild_solid(solid, &rebuilt, &HashSet::default()).map_err(|e| {
        Failure::new(
            LocalOpError::Unsupported {
                face: first.unwrap_or_else(|| faces[0].id()),
            },
            Code::InvalidOutputTopology,
            "validate_output",
        )
        .source(e)
    })
}

/// `curve` between `front` and `back`, running from the one to the other: a line is remade
/// between them, a conic is extended to them, and anything else is cut at their parameters and
/// must contain them. `None` also when they are one point, which leaves nothing of the curve.
fn trimmed(curve: &Curve, front: Point3, back: Point3) -> Option<Curve> {
    if let Curve::Line(_) = curve {
        return Some(Curve::Line(Line(front, back)));
    }
    if front.near(&back) {
        return None;
    }
    let param = |c: &Curve, p: Point3| {
        let (a, b) = c.range_tuple();
        for mut t in c
            .search_nearest_parameter(p, None, 100)
            .into_iter()
            .chain((0..=16).map(|i| a + (b - a) * i as f64 / 16.))
        {
            t = t.clamp(a, b);
            for _ in 0..30 {
                let Some(found) = c.try_subs(t) else {
                    break;
                };
                let delta = found - p;
                let derivative = c.der(t);
                if delta.so_small() {
                    return Some(t);
                }
                if !t.is_finite() || derivative.so_small() {
                    break;
                }
                t = (t - delta.dot(derivative) / derivative.magnitude2()).clamp(a, b);
            }
        }
        None
    };
    let mut curve = super::intersect::extend_conic(curve, [front, back].into_iter());
    let (mut t0, t1) = (param(&curve, front)?, param(&curve, back)?);
    if t0 > t1 {
        curve.invert();
        t0 = param(&curve, front)?;
    }
    let mut tail = curve.cut(t0);
    // Reversed processors rebase their parameter mapping when the range is cut.
    let end = param(&tail, back)?;
    tail.cut(end);
    let (a, b) = tail.range_tuple();
    let ends = (tail.try_subs(a)?, tail.try_subs(b)?);
    (ends.0.near(&front) && ends.1.near(&back)).then_some(tail)
}

/// Whether two surfaces are the same plane, cylinder or cone.
fn coincide(a: &Surface, b: &Surface) -> bool {
    use Elementary::*;
    let (Some((a, _)), Some((b, _))) = (a.elementary(), b.elementary()) else {
        return false;
    };
    match (a, b) {
        (Plane(p), Plane(q)) => {
            p.normal().cross(q.normal()).so_small()
                && (q.subs(0.0, 0.0) - p.subs(0.0, 0.0))
                    .dot(p.normal())
                    .so_small()
        }
        (
            Cylinder {
                origin: o0,
                axis: a0,
                radius: r0,
            },
            Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
            },
        ) => {
            a0.cross(a1).so_small()
                && r0.near(&r1)
                && super::intersect::radial(o1, o0, a0).so_small()
        }
        (
            Cone {
                apex: p0,
                axis: a0,
                half_angle: h0,
            },
            Cone {
                apex: p1,
                axis: a1,
                half_angle: h1,
            },
        ) => p0.near(&p1) && (a0 - a1).so_small() && h0.0.near(&h1.0),
        _ => false,
    }
}
