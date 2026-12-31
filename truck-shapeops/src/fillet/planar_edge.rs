#[path = "unequal_box.rs"]
mod unequal_box;
use super::planar::{trim_error, try_sample_wire, valid_boundaries};
use rustc_hash::FxHashMap as HashMap;
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_modeling::*;
pub(super) use unequal_box::{admits_crease, build as unequal_box, crease};

#[derive(Clone, Copy)]
pub(super) enum Blend {
    Fillet(f64),
    Chamfer([f64; 2]),
}

pub(super) fn blend_edges(
    shell: &Shell,
    selected: &[(EdgeID, Blend)],
    tol: f64,
) -> Result<Shell, Diagnostic> {
    blend_sequence(shell, selected, tol, false).map(|sequence| sequence.shell)
}

struct Cut {
    id: EdgeID,
    kind: Blend,
    sides: [usize; 2],
    index: usize,
    ends: [VertexID; 2],
    point: Point3,
    axis: Vector3,
}

impl Cut {
    fn is_parallel(&self, other: &Self) -> bool {
        self.axis.cross(other.axis).magnitude() <= TOLERANCE
    }

    fn shares_support(&self, other: &Self) -> bool {
        self.sides.iter().any(|side| other.sides.contains(side))
    }

    /// Whether no parallel cut shares a support with this one.
    fn is_crossing(&self, work: &[Self]) -> bool {
        !work
            .iter()
            .any(|c| c.id != self.id && c.is_parallel(self) && c.shares_support(self))
    }
}

/// The result of [`blend_sequence`].
pub(super) struct Sequence {
    /// Replacements of the retained input faces, then the generated faces.
    pub shell: Shell,
    /// Input faces that survive, by index.
    pub retained: Vec<usize>,
    /// The selected edge behind each generated face.
    pub sources: Vec<EdgeID>,
}

/// Applies the blends in face order, whatever the selection order. With `consume`,
/// parallel cuts may remove the supports they exhaust exactly.
pub(super) fn blend_sequence(
    shell: &Shell,
    selected: &[(EdgeID, Blend)],
    tol: f64,
    consume: bool,
) -> Result<Sequence, Diagnostic> {
    let error = |code| Diagnostic::new(code, "blend", "intersect_straight_blends");
    let mut work = Vec::new();
    for &(id, kind) in selected {
        let faces: Vec<_> = shell
            .iter()
            .enumerate()
            .filter(|(_, f)| f.edge_iter().any(|e| e.id() == id))
            .map(|(i, _)| i)
            .collect();
        let [a, b] = *faces.as_slice() else {
            return Err(error(Code::UnsupportedTopology));
        };
        let (index, edge) = shell[a]
            .edge_iter()
            .enumerate()
            .find(|(_, e)| e.id() == id)
            .unwrap();
        let axis = (edge.back().point() - edge.front().point()).normalize();
        if !edge
            .curve()
            .parameter_division(edge.curve().range_tuple(), tol)
            .1
            .iter()
            .all(|p| (*p - edge.front().point()).cross(axis).magnitude() <= TOLERANCE)
        {
            return Err(error(Code::UnsupportedGeometry));
        }
        work.push(Cut {
            id,
            kind,
            sides: [a, b],
            index,
            ends: [edge.front().id(), edge.back().id()],
            point: edge.front().point() + (edge.back().point() - edge.front().point()) / 2.,
            axis,
        });
    }
    let planar = |cut: &Cut| {
        cut.sides.iter().all(|&i| {
            matches!(
                shell[i].surface().elementary(),
                Some((Elementary::Plane(_), _))
            )
        })
    };
    if consume && !separable(shell, &work) {
        return Err(error(Code::UnsupportedTopology));
    }
    // A consuming cut needs flat caps, so crossing cuts come last.
    let mut order: Vec<_> = work.iter().collect();
    order.sort_by_key(|cut| {
        let crossing = consume && cut.is_crossing(&work);
        (crossing, planar(cut), cut.sides, cut.index)
    });
    // Rounds may crease against each other only where a sharp edge leaves the corner. On every
    // edge of a corner they have to close in a ball, which this construction does not build.
    let creases = |cut: &Cut| {
        cut.ends.map(|end| {
            shell.edge_iter().any(|e| {
                (e.front().id() == end || e.back().id() == end)
                    && !work.iter().any(|other| other.id == e.id())
            })
        })
    };
    let mut result = shell.clone();
    let mut retained: Vec<_> = (0..shell.len()).collect();
    let mut sources = Vec::new();
    for cut in order {
        let slot = |face| {
            retained
                .iter()
                .position(|&i| i == face)
                .ok_or_else(|| error(Code::OutsideNeighbour))
        };
        let (a, b) = (slot(cut.sides[0])?, slot(cut.sides[1])?);
        let (point, axis) = (cut.point, cut.axis);
        let candidates: Vec<_> = result[a]
            .edge_iter()
            .filter(|e| {
                result[b].edge_iter().any(|other| e.id() == other.id())
                    && [e.front().point(), e.back().point()]
                        .iter()
                        .all(|p| (*p - point).cross(axis).magnitude() <= TOLERANCE)
            })
            .collect();
        let edge = candidates
            .into_iter()
            .min_by(|a, b| {
                let distance = |e: &Edge| {
                    let p = e.front().point();
                    let d = e.back().point() - p;
                    let t = ((point - p).dot(d) / d.magnitude2()).clamp(0., 1.);
                    (p + t * d).distance2(point)
                };
                distance(a).total_cmp(&distance(b))
            })
            .ok_or_else(|| error(Code::UnsupportedTopology))?;
        let creases = creases(cut);
        result = match blend_one(&result, edge.id(), cut.kind, tol, creases, None) {
            Err(e) if consume && e.code == Code::OutsideNeighbour => {
                let leading = Some(retained.len());
                let (next, consumed) =
                    blend_one(&result, edge.id(), cut.kind, tol, creases, leading)?;
                for face in consumed.into_iter().rev() {
                    retained.remove(face);
                }
                next
            }
            next => next?.0,
        };
        sources.resize(result.len() - retained.len(), cut.id);
    }
    Ok(Sequence {
        shell: result,
        retained,
        sources,
    })
}

/// Whether successive cuts build a simultaneous selection, whatever the face order.
///
/// Some cuts must share supports, all in one direction, and the cuts crossing them must
/// have separate supports. The two kinds may meet only in pairs of equal convex rounds whose
/// common face is perpendicular to the other two, where the cylinders share a planar miter.
fn separable(shell: &Shell, work: &[Cut]) -> bool {
    let normal = |face: usize| match shell[face].oriented_surface() {
        Surface::Plane(plane) => Some(plane.normal()),
        _ => None,
    };
    let miter = |c: &Cut, d: &Cut, vertex: VertexID| {
        let Some(&common) = c.sides.iter().find(|side| d.sides.contains(side)) else {
            return false;
        };
        let convex = |cut: &Cut| {
            let [a, b] = cut.sides.map(normal);
            a.zip(b)
                .is_some_and(|(a, b)| a.cross(b).dot(cut.axis) > TOLERANCE)
        };
        let valence = shell
            .iter()
            .filter(|f| f.vertex_iter().any(|v| v.id() == vertex))
            .count();
        matches!((c.kind, d.kind), (Blend::Fillet(r), Blend::Fillet(s)) if r == s)
            && valence == 3
            && convex(c)
            && convex(d)
            && c.sides
                .iter()
                .chain(&d.sides)
                .filter(|&&side| side != common)
                .all(|&side| {
                    normal(common)
                        .zip(normal(side))
                        .is_some_and(|(n, m)| n.dot(m).abs() <= TOLERANCE)
                })
    };
    let compatible = |c: &Cut, d: &Cut| match (c.is_crossing(work), d.is_crossing(work)) {
        (true, true) => !c.shares_support(d),
        (false, false) => c.is_parallel(d),
        _ => true,
    };
    let corners = |c: &Cut, d: &Cut| {
        let mut shared = c.ends.iter().filter(|v| d.ends.contains(v));
        shared.all(|&vertex| miter(c, d, vertex))
    };
    (work.len() == 1 || !work.iter().all(|c| c.is_crossing(work)))
        && work
            .iter()
            .enumerate()
            .all(|(i, c)| work[..i].iter().all(|d| compatible(c, d) && corners(c, d)))
}

pub(super) fn blend(
    shell: &Shell,
    id: EdgeID,
    blend: Blend,
    tol: f64,
) -> Result<Shell, Diagnostic> {
    blend_one(shell, id, blend, tol, [false; 2], None).map(|(shell, _)| shell)
}

/// `creases` admits, per end of the edge, a curved wall edge that crosses the round there.
/// `consume` requires the cut to exhaust a support, returned by its index. It holds the
/// number of leading faces that come from the input; blends of the same selection follow.
fn blend_one(
    shell: &Shell,
    id: EdgeID,
    blend: Blend,
    tol: f64,
    creases: [bool; 2],
    consume: Option<usize>,
) -> Result<(Shell, Vec<usize>), Diagnostic> {
    let operation = match blend {
        Blend::Fillet(_) => "fillet_solid_edges",
        Blend::Chamfer(_) => "chamfer_solid_edge",
    };
    let error = |code| Diagnostic::new(code, operation, "intersect_end_faces");
    let sides: Vec<_> = shell
        .iter()
        .enumerate()
        .filter(|(_, f)| f.edge_iter().any(|e| e.id() == id))
        .map(|(f, _)| f)
        .collect();
    let [a, b] = *sides.as_slice() else {
        return Err(error(Code::UnsupportedTopology));
    };
    let edge = shell[a].edge_iter().find(|e| e.id() == id).unwrap();
    if consume.is_some() {
        for face in [&shell[a], &shell[b]] {
            if !matches!(face.surface(), Surface::Plane(_))
                || face.absolute_boundaries().len() != 1
                || face.absolute_boundaries()[0].len() != 4
                || !face
                    .edge_iter()
                    .all(|e| matches!(e.curve(), Curve::Line(_)))
            {
                return Err(error(Code::OutsideNeighbour));
            }
        }
    }
    let (start, finish) = (edge.front(), edge.back());
    let delta = finish.point() - start.point();
    let length = delta.magnitude();
    if length <= TOLERANCE {
        return Err(error(Code::DegenerateCurve));
    }
    let axis = delta / length;
    let surfaces = [shell[a].oriented_surface(), shell[b].oriented_surface()];
    let ([n, m], [p, q], center) = section(&surfaces, start.point(), axis, blend)
        .ok_or_else(|| error(Code::UnsupportedGeometry))?;
    if !p.to_vec().magnitude2().is_finite()
        || !q.to_vec().magnitude2().is_finite()
        || p.distance(q) <= TOLERANCE
    {
        return Err(error(Code::OutsideNeighbour));
    }
    let mut contact: Vec<[Vertex; 2]> = Vec::new();
    let mut end_faces = Vec::new();
    let mut replacements = HashMap::default();
    let mut removed = rustc_hash::FxHashSet::default();
    let mut transitions = Vec::new();
    let mut range = (0_f64, length);
    for vertex in [start, finish] {
        let (end, last, walk) =
            end_walk(shell, [a, b], id, vertex).ok_or_else(|| error(Code::UnsupportedTopology))?;
        let mut points = Vec::new();
        let mut paths = Vec::new();
        for (side, origin, end) in [(a, p, end), (b, q, last)] {
            let line = Line(origin, origin + axis);
            let (point, path) = trim_contact(
                shell,
                side,
                id,
                vertex,
                end,
                &line,
                tol,
                matches!(blend, Blend::Chamfer(_)),
                &mut replacements,
                &mut removed,
            )
            .ok_or_else(|| error(Code::OutsideNeighbour))?;
            let t = (point.point() - origin).dot(axis);
            range.0 = range.0.min(t);
            range.1 = range.1.max(t);
            points.push(point);
            paths.push(path);
        }
        transitions.push((paths, walk));
        contact.push([points[0].clone(), points[1].clone()]);
        end_faces.push(end);
    }
    for (front, back) in contact[0].iter().zip(&contact[1]) {
        if (back.point() - front.point()).dot(axis) <= TOLERANCE {
            return Err(error(Code::OutsideNeighbour));
        }
    }
    let section_start = p + range.0 * axis;
    let section_end = q + range.0 * axis;
    let mut surface: Surface = if let Some(center) = center {
        let center = center + range.0 * axis;
        let middle = center
            + ((section_start - center) + (section_end - center)).normalize()
                * (section_start - center).magnitude();
        let section: Edge = builder::circle_arc(
            &Vertex::new(section_start),
            &Vertex::new(section_end),
            middle,
        );
        ExtrudedCurve::by_extrusion(section.oriented_curve(), axis * (range.1 - range.0)).into()
    } else {
        Plane::new(
            section_start,
            section_end,
            section_start + axis * (range.1 - range.0),
        )
        .into()
    };
    if surface.normal(0.5, 0.5).dot(n + m) < 0. {
        surface.invert();
    }
    let mut lines = [
        builder::line(&contact[0][0], &contact[1][0]),
        builder::line(&contact[0][1], &contact[1][1]),
    ];
    let mut consumed = Vec::new();
    if let Some(sources) = consume {
        let outside = || error(Code::OutsideNeighbour);
        // Only a through cut on a prism can be certified from its two cap trims.
        if n.cross(m).dot(axis) <= 0.
            || transitions
                .iter()
                .any(|(paths, walk)| !walk.is_empty() || paths.iter().any(|path| !path.is_empty()))
            || !shell.iter().enumerate().all(|(i, face)| {
                if end_faces.contains(&i) {
                    return matches!(face.surface(), Surface::Plane(plane)
                        if plane.normal().cross(axis).magnitude() <= TOLERANCE);
                }
                match face.surface().elementary() {
                    Some((Elementary::Plane(plane), _)) => {
                        plane.normal().dot(axis).abs() <= TOLERANCE
                    }
                    Some((Elementary::Cylinder { axis: dir, .. }, _)) => {
                        dir.cross(axis).magnitude() <= TOLERANCE
                    }
                    _ => false,
                }
            })
        {
            return Err(outside());
        }
        let mut between_blends = true;
        for (i, side) in [a, b].into_iter().enumerate() {
            let face = &shell[side];
            let (v, w) = (&contact[0][i], &contact[1][i]);
            let origin = [p, q][i];
            // Endpoint snapping in trim_contact must never swallow a narrow strip
            // or accept an overshoot. Require agreement up to evaluation roundoff.
            let eps = (64.
                * f64::EPSILON
                * (1. + length + origin.to_vec().magnitude() + start.point().to_vec().magnitude()))
            .min(TOLERANCE);
            if origin.distance(v.point()) > eps || (origin + delta).distance(w.point()) > eps {
                return Err(outside());
            }
            if let Some(existing) = face
                .edge_iter()
                .find(|e| (e.front() == v && e.back() == w) || (e.front() == w && e.back() == v))
            {
                if existing.id() == id {
                    return Err(outside());
                }
                between_blends &= shell
                    .iter()
                    .skip(sources)
                    .any(|f| f.edge_iter().any(|e| e.id() == existing.id()));
                consumed.push(side);
                lines[i] = if existing.front() == v {
                    existing
                } else {
                    existing.inverse()
                };
            }
        }
        // Both supports may vanish only where the cut closes a gap between two blends.
        if consumed.is_empty()
            || removed.len() != 2 * consumed.len()
            || (consumed.len() == 2 && !between_blends)
        {
            return Err(outside());
        }
    }
    let mut cross = Vec::new();
    let mut connectors = HashMap::default();
    let mut cap_patches = Vec::new();
    for end in 0..2 {
        let mut points = vec![contact[end][0].clone()];
        let (paths, walk) = &transitions[end];
        let initial = end_faces[end];
        let cap = shell[initial].oriented_surface();
        let corner = if end == 0 { start } else { finish };
        let local_normal = |surface: &Surface, point: Point3| {
            let (elementary, forward) = surface.elementary()?;
            let normal = match elementary {
                Elementary::Plane(plane) => plane.normal(),
                Elementary::Cylinder { origin, axis, .. } => {
                    let delta = point - origin;
                    (delta - axis * delta.dot(axis)).normalize()
                }
                _ => return None,
            };
            Some(normal * if forward { 1. } else { -1. })
        };
        let cap_normal = local_normal(&cap, corner.point());
        let coincident_fan = cap_normal.is_some()
            && walk.iter().all(|(_, _, next)| {
                let other = shell[*next].oriented_surface();
                if local_normal(&other, corner.point())
                    .zip(cap_normal)
                    .is_none_or(|(a, b)| a.dot(b) < 1. - TOLERANCE)
                {
                    return false;
                }
                match (cap.elementary(), other.elementary()) {
                    (Some((Elementary::Plane(a), _)), Some((Elementary::Plane(b), _))) => {
                        (a.subs(0., 0.) - b.subs(0., 0.)).dot(a.normal()).abs() <= TOLERANCE
                    }
                    (
                        Some((
                            Elementary::Cylinder {
                                origin: a,
                                axis: u,
                                radius: r,
                            },
                            _,
                        )),
                        Some((
                            Elementary::Cylinder {
                                origin: b,
                                axis: v,
                                radius: s,
                            },
                            _,
                        )),
                    ) => {
                        (r - s).abs() <= TOLERANCE
                            && u.cross(v).magnitude() <= TOLERANCE
                            && (a - b).cross(u).magnitude() <= TOLERANCE
                    }
                    _ => false,
                }
            });
        if matches!(blend, Blend::Chamfer(_))
            && n.cross(m).dot(axis) < 0.
            && paths.iter().all(Vec::is_empty)
            && !walk.is_empty()
            && coincident_fan
        {
            // Keep coincident terminal seams at the old corner; add only the missing patch.
            let mut pieces = Vec::new();
            for (side, point) in [a, b].into_iter().zip(&contact[end]) {
                let old = shell[side]
                    .edge_iter()
                    .find(|edge| {
                        edge.id() != id
                            && replacements.contains_key(&edge.id())
                            && (edge.front() == corner || edge.back() == corner)
                    })
                    .ok_or_else(|| error(Code::UnsupportedTopology))?;
                let absolute = old.absolute_clone();
                let curve = absolute.curve();
                let front = absolute.front() == corner;
                let (t0, t1) = curve.range_tuple();
                let parameter = curve
                    .search_parameter(point.point(), if front { t0 } else { t1 }, 100)
                    .ok_or_else(|| error(Code::OutsideNeighbour))?;
                let (left, right) = absolute
                    .cut_with_parameter(point, parameter)
                    .ok_or_else(|| error(Code::OutsideNeighbour))?;
                let piece = if front { left } else { right.inverse() };
                connectors.insert((piece.front().id(), piece.back().id()), piece.clone());
                connectors.insert((piece.back().id(), piece.front().id()), piece.inverse());
                pieces.push(piece);
            }
            let curve = match (cap.elementary(), surface.elementary()) {
                (Some((Elementary::Plane(_), _)), _) => {
                    Curve::Line(Line(contact[end][0].point(), contact[end][1].point()))
                }
                (_, Some((Elementary::Plane(plane), _))) => {
                    super::projected_section::projected_section(
                        &cap,
                        plane,
                        contact[end][0].point(),
                        contact[end][1].point(),
                    )
                    .ok_or_else(|| error(Code::UnsupportedGeometry))?
                }
                _ => return Err(error(Code::UnsupportedGeometry)),
            };
            let edge = Edge::new(&contact[end][0], &contact[end][1], curve);
            let mut boundary =
                Wire::from(vec![edge.clone(), pieces[1].inverse(), pieces[0].clone()]);
            if end == 0 {
                boundary.invert();
            }
            // The visible half of a cylinder projects injectively onto its tangent plane.
            let samples =
                try_sample_wire(&boundary, tol).ok_or_else(|| error(Code::ProjectionFailed))?;
            let normal = cap_normal.unwrap();
            if !samples
                .iter()
                .all(|p| local_normal(&cap, *p).is_some_and(|n| n.dot(normal) > TOLERANCE))
                || !super::planar::valid_polygon(&samples, normal, tol)
            {
                return Err(error(Code::OutsideNeighbour));
            }
            cap_patches.push(
                Face::try_new(
                    vec![boundary.clone()],
                    extend_surface(cap, &[boundary], tol)
                        .ok_or_else(|| error(Code::ProjectionFailed))?,
                )
                .map_err(|e| error(Code::InvalidOutputTopology).with_coded_source(e))?,
            );
            cross.push(Wire::from(vec![edge]));
            continue;
        }
        let mut walls = Vec::new();
        let mut current = paths[0]
            .last()
            .map_or(initial, |step: &(Edge, Vertex, usize)| step.2);
        for (edge, vertex, next) in paths[0]
            .iter()
            .enumerate()
            .rev()
            .map(|(i, (e, v, _))| (e, v, if i == 0 { initial } else { paths[0][i - 1].2 }))
            .chain(walk.iter().map(|(e, v, f)| (e, v, *f)))
            .chain(paths[1].iter().map(|(e, v, f)| (e, v, *f)))
        {
            let direction = edge.back().point() - edge.front().point();
            let curve = edge.curve();
            let line = (edge.front().point(), direction.normalize());
            let straight = is_straight(&curve, line, tol)
                .ok_or_else(|| error(Code::ProjectionFailed).stage("sample_boundary"))?;
            let position = if straight {
                let line = Line(vertex.point(), vertex.point() + direction.normalize());
                line_intersection(&surface, &line, vertex.point())
                    .ok_or_else(|| error(Code::BlendConstructionFailed))?
            } else if matches!(surface.elementary(), Some((Elementary::Plane(_), _))) {
                let hint = surface
                    .search_nearest_parameter(vertex.point(), None, 100)
                    .ok_or_else(|| error(Code::BlendConstructionFailed))?;
                let parameter = curve
                    .search_parameter(vertex.point(), None, 100)
                    .ok_or_else(|| error(Code::BlendConstructionFailed))?;
                let (_, parameter) = algo::surface::search_intersection_parameter(
                    &surface, hint, &curve, parameter, 100,
                )
                .ok_or_else(|| error(Code::BlendConstructionFailed))?;
                let range = curve.range_tuple();
                if !(range.0..=range.1).contains(&parameter) {
                    return Err(error(Code::OutsideNeighbour));
                }
                curve.subs(parameter)
            } else {
                creases[end]
                    .then(|| cylinder_crossing(&surface, edge, vertex, tol))
                    .flatten()
                    .ok_or_else(|| error(Code::UnsupportedGeometry))?
            };
            let other = if edge.front() == vertex {
                edge.back()
            } else {
                edge.front()
            };
            let point = if position.near(&other.point()) {
                removed.insert(edge.id());
                other.clone()
            } else {
                let point = contact
                    .iter()
                    .flatten()
                    .find(|v| v.point().near(&position))
                    .cloned()
                    .or_else(|| shell.vertex_iter().find(|v| v.point().near(&position)))
                    .unwrap_or_else(|| Vertex::new(position));
                let piece = trim_edge(edge, vertex, &point, tol, false)
                    .ok_or_else(|| error(Code::OutsideNeighbour))?;
                replacements.insert(edge.id(), piece);
                point
            };
            points.push(point);
            walls.push(current);
            current = next;
        }
        points.push(contact[end][1].clone());
        walls.push(current);
        let mut boundary = Wire::new();
        for (vertices, wall) in points.windows(2).zip(walls) {
            let wall = shell[wall].oriented_surface();
            let [v0, v1] = [&vertices[0], &vertices[1]];
            if v0 == v1 {
                continue;
            }
            let direction = v1.point() - v0.point();
            let exact = match (wall.elementary(), surface.elementary()) {
                (Some((Elementary::Plane(_), _)), Some((Elementary::Plane(_), _))) => {
                    Some(Curve::Line(Line(v0.point(), v1.point())))
                }
                (Some((Elementary::Plane(plane), _)), _) => {
                    super::projected_section::projected_section(
                        &surface,
                        plane,
                        v0.point(),
                        v1.point(),
                    )
                }
                (_, Some((Elementary::Plane(plane), _))) => {
                    super::projected_section::projected_section(
                        &wall,
                        plane,
                        v0.point(),
                        v1.point(),
                    )
                }
                _ => cylinder_miter(&wall, &surface, [v0.point(), v1.point()])
                    .and_then(|plane| {
                        super::projected_section::projected_section(
                            &surface,
                            plane,
                            v0.point(),
                            v1.point(),
                        )
                    })
                    .or_else(|| crease(&wall, &surface, [v0.point(), v1.point()], tol)),
            };
            let edge = if let Some(curve) = exact {
                Edge::new(v0, v1, curve)
            } else {
                let parameters = |v: &Vertex| {
                    surface
                        .search_parameter(v.point(), None, 100)
                        .ok_or_else(|| error(Code::BlendConstructionFailed))
                };
                let [uv0, uv1] = [parameters(v0)?, parameters(v1)?];
                let tangent = |v: &Vertex, (u, w): (f64, f64)| {
                    let (a, b) = wall.search_parameter(v.point(), None, 100)?;
                    let normal = surface.normal(u, w).normalize();
                    let mut tangent = normal.cross(wall.normal(a, b));
                    if tangent.so_small() {
                        tangent = direction - normal * direction.dot(normal);
                    }
                    if tangent.dot(direction) < 0. {
                        tangent = -tangent;
                    }
                    (!tangent.so_small()).then_some(tangent)
                };
                let edge: Edge = super::create_pcurve_edge(
                    (
                        v0,
                        uv0,
                        tangent(v0, uv0).ok_or_else(|| error(Code::UnsupportedGeometry))?,
                    ),
                    (
                        v1,
                        uv1,
                        tangent(v1, uv1).ok_or_else(|| error(Code::UnsupportedGeometry))?,
                    ),
                    surface.clone(),
                )
                .ok_or_else(|| {
                    Diagnostic::new(Code::BlendConstructionFailed, operation, "leader")
                })?;
                let leader = edge.curve();
                // The cubic guides intersection searches; the two exact surfaces define the curve.
                let mut curve = IntersectionCurve::new(
                    Box::new(wall),
                    Box::new(surface.clone()),
                    Box::new(leader),
                );
                // The two faces sample it in opposite directions, and expect to succeed.
                for _ in 0..2 {
                    curve
                        .try_parameter_division(curve.range_tuple(), tol)
                        .ok_or_else(|| error(Code::BlendConstructionFailed))?;
                    curve.invert();
                }
                edge.set_curve(Curve::IntersectionCurve(curve));
                edge
            };
            connectors.insert((v0.id(), v1.id()), edge.clone());
            connectors.insert((v1.id(), v0.id()), edge.inverse());
            boundary.push_back(edge);
        }
        cross.push(boundary);
    }
    let mut result = Shell::new();
    for (f, face) in shell.iter().enumerate() {
        if consumed.contains(&f) {
            continue;
        }
        let mut boundaries = Vec::new();
        for boundary in face.boundaries() {
            let mut pieces = Vec::new();
            for old in boundary {
                if removed.contains(&old.id()) {
                    continue;
                }
                let piece = if old.id() == id {
                    if f == a {
                        lines[0].clone()
                    } else {
                        lines[1].inverse()
                    }
                } else if let Some(new) = replacements.get(&old.id()) {
                    if old.orientation() {
                        new.clone()
                    } else {
                        new.inverse()
                    }
                } else {
                    old.clone()
                };
                pieces.push(piece);
            }
            let mut wire = Wire::new();
            for i in 0..pieces.len() {
                wire.push_back(pieces[i].clone());
                let (a, b) = (pieces[i].back(), pieces[(i + 1) % pieces.len()].front());
                if a != b {
                    wire.push_back(
                        connectors
                            .get(&(a.id(), b.id()))
                            .ok_or_else(|| error(Code::InvalidOutputTopology))?
                            .clone(),
                    );
                }
            }
            boundaries.push(wire);
        }
        if boundaries == face.boundaries() {
            result.push(face.clone());
            continue;
        }
        if let Some((Elementary::Plane(plane), forward)) = face.oriented_surface().elementary() {
            let normal = plane.normal().normalize() * if forward { 1. } else { -1. };
            if !valid_boundaries(face, &boundaries, normal, tol) {
                let refused = error(Code::OutsideNeighbour).face(f);
                let wires = face.boundaries();
                return Err(trim_error(wires.iter().chain(&boundaries), tol, refused));
            }
        }
        result.push(
            Face::try_new(
                boundaries.clone(),
                extend_surface(face.oriented_surface(), &boundaries, tol)
                    .ok_or_else(|| error(Code::ProjectionFailed).face(f))?,
            )
            .map_err(|e| error(Code::InvalidOutputTopology).with_coded_source(e))?,
        );
    }
    let mut boundary = Wire::new();
    boundary.push_back(lines[0].inverse());
    boundary.extend(cross[0].clone());
    boundary.push_back(lines[1].clone());
    boundary.extend(cross[1].inverse());
    result.push(
        Face::try_new(
            vec![boundary.clone()],
            extend_surface(surface, &[boundary], tol)
                .ok_or_else(|| error(Code::ProjectionFailed))?,
        )
        .map_err(|e| error(Code::InvalidOutputTopology).with_coded_source(e))?,
    );
    result.extend(cap_patches);
    if result.shell_condition() != ShellCondition::Closed {
        return Err(error(Code::InvalidOutputTopology));
    }
    Ok((result, consumed))
}

#[allow(clippy::type_complexity)]
pub(super) fn end_walk(
    shell: &Shell,
    [a, b]: [usize; 2],
    selected: EdgeID,
    vertex: &Vertex,
) -> Option<(usize, usize, Vec<(Edge, Vertex, usize)>)> {
    let mut previous = shell[a]
        .edge_iter()
        .find(|edge| edge.id() != selected && (edge.front() == vertex || edge.back() == vertex))?;
    let mut current = shell
        .iter()
        .enumerate()
        .find(|(i, face)| *i != a && face.edge_iter().any(|e| e.id() == previous.id()))?
        .0;
    let initial = current;
    let mut walk = Vec::new();
    for _ in 0..shell.len() {
        if current == a || current == b {
            return None;
        }
        let other = shell[current].edge_iter().find(|edge| {
            edge.id() != previous.id() && (edge.front() == vertex || edge.back() == vertex)
        })?;
        let next = shell
            .iter()
            .enumerate()
            .find(|(i, face)| *i != current && face.edge_iter().any(|e| e.id() == other.id()))?
            .0;
        if next == b {
            return Some((initial, current, walk));
        }
        walk.push((other.clone(), vertex.clone(), next));
        previous = other;
        current = next;
    }
    None
}

fn cylinder_miter(a: &Surface, b: &Surface, endpoints: [Point3; 2]) -> Option<Plane> {
    let Elementary::Cylinder {
        origin: p,
        axis: u,
        radius: r,
    } = a.elementary()?.0
    else {
        return None;
    };
    let Elementary::Cylinder {
        origin: q,
        axis: v,
        radius: s,
    } = b.elementary()?.0
    else {
        return None;
    };
    if (r - s).abs() > TOLERANCE {
        return None;
    }
    let dot = u.dot(v);
    let denominator = 1. - dot * dot;
    if denominator <= TOLERANCE {
        return None;
    }
    let delta = q - p;
    let origin = p + u * ((delta.dot(u) - dot * delta.dot(v)) / denominator);
    if (origin - q).cross(v).magnitude() > TOLERANCE {
        return None;
    }
    // Equal-radius cylinders meeting at intersecting axes share two planar ellipse branches.
    let normal = [u + v, u - v]
        .into_iter()
        .map(|n| n.normalize())
        .find(|n| {
            endpoints
                .iter()
                .all(|point| (*point - origin).dot(*n).abs() <= TOLERANCE)
        })?;
    let x = u.cross(normal).normalize();
    Some(Plane::new(origin, origin + x, origin + normal.cross(x)))
}

/// Returns `None` if a boundary cannot be sampled.
pub(super) fn extend_surface(surface: Surface, boundaries: &[Wire], tol: f64) -> Option<Surface> {
    // Extend the parameter domain with the boundary, preserving the analytic cylinder.
    if !matches!(surface.elementary(), Some((Elementary::Cylinder { .. }, _))) {
        return Some(surface);
    }
    let samples = boundaries.iter().map(|w| try_sample_wire(w, tol));
    let samples = samples.collect::<Option<Vec<_>>>()?.concat();
    if let Surface::RevolutedCurve(ref processor) = surface {
        let revolution = processor.entity();
        let Curve::Line(line) = revolution.entity_curve() else {
            return Some(surface);
        };
        let Some(inverse) = processor.transform().invert() else {
            return Some(surface);
        };
        let direction = line.1 - line.0;
        let (mut start, mut end) = (0_f64, 1_f64);
        for point in samples {
            let t =
                (inverse.transform_point(point) - line.0).dot(direction) / direction.magnitude2();
            start = start.min(t);
            end = end.max(t);
        }
        if start == 0. && end == 1. {
            return Some(surface);
        }
        return Some(Surface::RevolutedCurve(processor.map_ref(|r| {
            RevolutedCurve::by_revolution(
                Curve::Line(Line(line.0 + start * direction, line.0 + end * direction)),
                r.origin(),
                r.axis(),
            )
        })));
    }
    let Surface::Extruded(ref extrusion) = surface else {
        return Some(surface);
    };
    let vector = extrusion.extruding_vector();
    let curve = crate::local::extend_conic(extrusion.entity_curve(), samples.iter().copied());
    let origin = curve.subs(curve.range_tuple().0);
    let (mut start, mut end) = (0_f64, 1_f64);
    for point in samples {
        let t = (point - origin).dot(vector) / vector.magnitude2();
        start = start.min(t);
        end = end.max(t);
    }
    // A fitted crease can bulge past a limit between two samples.
    let fitted = |edge: &Edge| matches!(edge.curve(), Curve::BSplineCurve(_));
    if start == 0. && end == 1. && !boundaries.iter().flatten().any(fitted) {
        return Some(
            if curve.range_tuple() == extrusion.entity_curve().range_tuple() {
                surface
            } else {
                ExtrudedCurve::by_extrusion(curve, vector).into()
            },
        );
    }
    // Boundary samples bound the analytic curve only up to their tessellation tolerance.
    let margin = tol / vector.magnitude();
    start -= margin;
    end += margin;
    let curve = curve.transformed(Matrix4::from_translation(vector * start));
    Some(ExtrudedCurve::by_extrusion(curve, vector * (end - start)).into())
}

fn section(
    surfaces: &[Surface; 2],
    start: Point3,
    axis: Vector3,
    blend: Blend,
) -> Option<([Vector3; 2], [Point3; 2], Option<Point3>)> {
    let mut normals = [Vector3::zero(); 2];
    let mut cylinders = [None; 2];
    for i in 0..2 {
        let uv = surfaces[i].search_parameter(start, None, 100)?;
        normals[i] = surfaces[i].normal(uv.0, uv.1).normalize();
        match surfaces[i].elementary()?.0 {
            Elementary::Plane(_) => {}
            Elementary::Cylinder {
                origin,
                axis: cylinder_axis,
                radius,
            } => {
                if cylinder_axis.cross(axis).magnitude() > TOLERANCE {
                    return None;
                }
                let center = origin + cylinder_axis * (start - origin).dot(cylinder_axis);
                cylinders[i] = Some((center, radius));
            }
            _ => return None,
        }
    }
    let [n, m] = normals;
    let sense = n.cross(m).dot(axis).signum();
    if (1. + n.dot(m)).abs() <= TOLERANCE || n.cross(m).magnitude() <= TOLERANCE {
        return None;
    }
    if let Blend::Chamfer(distances) = blend {
        let mut contacts = [
            start + distances[0] * n.cross(axis),
            start - distances[1] * m.cross(axis),
        ];
        for i in 0..2 {
            if let Some((center, radius)) = cylinders[i] {
                contacts[i] = center + (contacts[i] - center).normalize() * radius;
            }
        }
        return Some((normals, contacts, None));
    }
    let Blend::Fillet(radius) = blend else {
        unreachable!()
    };
    let center = match cylinders {
        [None, None] => start - sense * radius * (n + m) / (1. + n.dot(m)),
        [Some(_), Some(_)] => return None,
        _ => {
            let i = usize::from(cylinders[0].is_none());
            let (origin, cylinder_radius) = cylinders[i]?;
            let normal = normals[1 - i];
            let radial = start - origin;
            let offset_radius =
                cylinder_radius - sense * radius * normals[i].dot(radial.normalize());
            let height = radial.dot(normal) - sense * radius;
            let lateral = radial - normal * radial.dot(normal);
            let square = offset_radius * offset_radius - height * height;
            if offset_radius <= TOLERANCE || square <= TOLERANCE || lateral.so_small() {
                return None;
            }
            origin + normal * height + lateral.normalize() * square.sqrt()
        }
    };
    let mut contacts = [center + sense * radius * n, center + sense * radius * m];
    for i in 0..2 {
        if let Some((origin, radius)) = cylinders[i] {
            contacts[i] = origin + (center - origin).normalize() * radius;
        }
    }
    Some((normals, contacts, Some(center)))
}

pub(super) fn trim_edge(
    old: &Edge,
    vertex: &Vertex,
    point: &Vertex,
    tol: f64,
    extend_conics: bool,
) -> Option<Edge> {
    let absolute = old.absolute_clone();
    let curve = absolute.curve();
    let front = absolute.front() == vertex;
    let (t0, t1) = curve.range_tuple();
    if let Some((a, b)) = curve
        .search_parameter(point.point(), if front { t0 } else { t1 }, 100)
        .and_then(|t| absolute.cut_with_parameter(point, t))
    {
        return Some(if front { b } else { a });
    }
    if let (true, Curve::Conic(conic)) = (extend_conics, &curve) {
        let inverse = conic.transform().invert()?;
        let local = inverse.transform_point(point.point());
        let (mut a, mut b) = conic.entity().range_tuple();
        let lower = front == conic.orientation();
        let near = if lower { a } else { b };
        // Keep the continuation beside the moved endpoint across the periodic seam.
        let angle = local.y.atan2(local.x);
        let angle =
            angle + std::f64::consts::TAU * ((near - angle) / std::f64::consts::TAU).round();
        if lower {
            a = angle;
        } else {
            b = angle;
        }
        if !(b > a && b - a < std::f64::consts::TAU) {
            return None;
        }
        let extended = conic.map_ref(|_| TrimmedCurve::new(UnitCircle::<Point3>::new(), (a, b)));
        let (a, b) = extended.range_tuple();
        let (from, to) = if front {
            (point, absolute.back())
        } else {
            (absolute.front(), point)
        };
        if !extended.subs(a).near(&from.point()) || !extended.subs(b).near(&to.point()) {
            return None;
        }
        return Some(Edge::new(from, to, extended.into()));
    }
    let other = if front {
        absolute.back()
    } else {
        absolute.front()
    };
    let direction = (vertex.point() - other.point()).normalize();
    let straight = is_straight(&curve, (other.point(), direction), tol)?;
    if !straight
        || (point.point() - other.point()).dot(direction) <= TOLERANCE
        || (point.point() - other.point()).cross(direction).magnitude() > TOLERANCE
    {
        return None;
    }
    Some(if front {
        builder::line(point, other)
    } else {
        builder::line(other, point)
    })
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn trim_contact(
    shell: &Shell,
    side: usize,
    selected: EdgeID,
    vertex: &Vertex,
    end: usize,
    line: &Line<Point3>,
    tol: f64,
    extend_conics: bool,
    replacements: &mut HashMap<EdgeID, Edge>,
    removed: &mut rustc_hash::FxHashSet<EdgeID>,
) -> Option<(Vertex, Vec<(Edge, Vertex, usize)>)> {
    let mut current = vertex.clone();
    let mut previous = selected;
    let mut end = end;
    let mut path = Vec::new();
    for _ in 0..shell[side].edge_iter().count() {
        let adjacent: Vec<_> = shell[side]
            .edge_iter()
            .filter(|e| e.id() != previous && (e.front() == &current || e.back() == &current))
            .collect();
        let [old] = adjacent.as_slice() else {
            return None;
        };
        let surface = shell[end].oriented_surface();
        let other = if old.front() == &current {
            old.back()
        } else {
            old.front()
        };
        // A line can cross a curved end face twice; the crossing on this edge may be the far one.
        let roots = [current.point(), other.point()]
            .into_iter()
            .map_while(|near| line_intersection(&surface, line, near));
        for point in edge_crossing(&surface, line, old).into_iter().chain(roots) {
            if point.near(&other.point()) {
                removed.insert(old.id());
                return Some((other.clone(), path));
            }
            let point = Vertex::new(point);
            if let Some(piece) = trim_edge(old, &current, &point, tol, extend_conics) {
                replacements.insert(old.id(), piece);
                return Some((point, path));
            }
        }
        removed.insert(old.id());
        let next = if old.front() == &current {
            old.back()
        } else {
            old.front()
        };
        let boundary: Vec<_> = shell[side]
            .edge_iter()
            .filter(|e| e.id() != old.id() && (e.front() == next || e.back() == next))
            .collect();
        let [boundary] = boundary.as_slice() else {
            return None;
        };
        let next_face = shell
            .iter()
            .enumerate()
            .find(|(i, f)| *i != side && f.edge_iter().any(|e| e.id() == boundary.id()))?
            .0;
        let shared: Vec<_> = shell[end]
            .edge_iter()
            .filter(|e| {
                (e.front() == next || e.back() == next)
                    && shell[next_face]
                        .edge_iter()
                        .any(|other| other.id() == e.id())
            })
            .collect();
        let [shared] = shared.as_slice() else {
            return None;
        };
        path.push(((*shared).clone(), next.clone(), next_face));
        current = next.clone();
        previous = old.id();
        end = next_face;
    }
    None
}

/// Whether a curve follows the line through a point in a unit direction, or `None` if it is an
/// intersection curve without a point at some parameter.
fn is_straight(curve: &Curve, (origin, direction): (Point3, Vector3), tol: f64) -> Option<bool> {
    let range = curve.range_tuple();
    let (_, points) = match curve {
        Curve::IntersectionCurve(curve) => curve.try_parameter_division(range, tol)?,
        curve => curve.parameter_division(range, tol),
    };
    let offset = |p: &Point3| (*p - origin).cross(direction).magnitude();
    Some(points.iter().all(|p| offset(p) <= TOLERANCE))
}

/// Where a curved edge first enters a cylinder, coming from its end at `vertex`.
///
/// Rounds that meet at a corner cut the end curves of the ones built before them. `None` unless
/// the edge leaves the outside of the cylinder once.
fn cylinder_crossing(surface: &Surface, edge: &Edge, vertex: &Vertex, tol: f64) -> Option<Point3> {
    let Elementary::Cylinder {
        origin,
        axis,
        radius,
    } = surface.elementary()?.0
    else {
        return None;
    };
    let curve = edge.curve();
    let range = curve.range_tuple();
    let height = |t: f64| (curve.subs(t) - origin).cross(axis).magnitude() - radius;
    let mut stations = curve.parameter_division(range, tol.min(radius / 100.)).0;
    if edge.absolute_front() != vertex {
        stations.reverse();
    }
    let (first, last) = (*stations.first()?, *stations.last()?);
    if height(first) <= TOLERANCE {
        return None;
    }
    if height(last).abs() <= TOLERANCE {
        return stations[1..stations.len() - 1]
            .iter()
            .all(|&t| height(t) > 0.)
            .then(|| curve.subs(last));
    }
    let mut crossings = stations
        .windows(2)
        .filter(|w| (height(w[0]) > 0.) != (height(w[1]) > 0.));
    let span = crossings.next()?;
    if crossings.next().is_some() {
        return None;
    }
    let (mut outside, mut inside) = (span[0], span[1]);
    for _ in 0..64 {
        let middle = (outside + inside) / 2.;
        if height(middle) > 0. {
            outside = middle;
        } else {
            inside = middle;
        }
    }
    Some(curve.subs((outside + inside) / 2.))
}

/// Where a contact line leaves its face through a straight edge shared with a cylinder.
///
/// Contact lines of rounds on one plane touch each other's cylinder. Roundoff splits that double
/// root by far more than itself, but the two lines on the plane still cross at an angle.
fn edge_crossing(end: &Surface, line: &Line<Point3>, edge: &Edge) -> Option<Point3> {
    let (Some((Elementary::Cylinder { .. }, _)), Curve::Line(other)) =
        (end.elementary(), edge.curve())
    else {
        return None;
    };
    let [u, v] = [line, &other].map(|l| (l.1 - l.0).normalize());
    let normal = u.cross(v);
    if normal.magnitude() <= TOLERANCE {
        return None;
    }
    let delta = other.0 - line.0;
    let gap = delta.dot(normal) / normal.magnitude();
    let t = delta.cross(v).dot(normal) / normal.magnitude2();
    (gap.abs() <= TOLERANCE).then(|| line.0 + u * t)
}

pub(super) fn line_intersection(
    surface: &Surface,
    line: &Line<Point3>,
    near: Point3,
) -> Option<Point3> {
    let direction = line.1 - line.0;
    let numerical = || {
        let hint = surface.search_nearest_parameter(near, None, 100)?;
        let t = (near - line.0).dot(direction) / direction.magnitude2();
        let (_, t) = algo::surface::search_intersection_parameter(surface, hint, line, t, 100)?;
        t.is_finite().then(|| line.subs(t))
    };
    match surface.elementary().map(|(s, _)| s) {
        Some(Elementary::Plane(plane)) => {
            let n = plane.normal();
            let denominator = n.dot(direction);
            if denominator.abs() <= TOLERANCE {
                return None;
            }
            Some(line.subs(n.dot(plane.origin() - line.0) / denominator))
        }
        Some(Elementary::Cylinder {
            origin,
            axis,
            radius,
        }) => {
            let radial = line.0 - origin;
            let radial = radial - axis * radial.dot(axis);
            let transverse = direction - axis * direction.dot(axis);
            let a = transverse.magnitude2();
            if a <= TOLERANCE * TOLERANCE {
                return None;
            }
            let b = radial.dot(transverse);
            let c = radial.magnitude2() - radius * radius;
            let discriminant = b * b - a * c;
            if discriminant < -TOLERANCE * a {
                return None;
            }
            let root = if discriminant.abs() <= TOLERANCE * TOLERANCE * a {
                0.
            } else {
                discriminant.max(0.).sqrt()
            };
            let points = [line.subs((-b - root) / a), line.subs((-b + root) / a)];
            Some(if points[0].distance2(near) <= points[1].distance2(near) {
                points[0]
            } else {
                points[1]
            })
        }
        Some(Elementary::Sphere { center, radius }) => numerical().or_else(|| {
            // A polar parameterization has a singular Jacobian even for a transverse line.
            if !direction.magnitude2().is_finite() || direction.so_small() {
                return None;
            }
            let axis = direction.normalize();
            let foot = line.0 + axis * (center - line.0).dot(axis);
            let chord2 = radius * radius - foot.distance2(center);
            if !chord2.is_finite() || chord2 < 0. {
                return None;
            }
            let offset = axis * chord2.sqrt();
            let points = [foot - offset, foot + offset];
            Some(if points[0].distance2(near) <= points[1].distance2(near) {
                points[0]
            } else {
                points[1]
            })
        }),
        _ => numerical(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_lines_meet_the_edges_of_a_cylinder_wherever_they_lie() {
        let turn = Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
        for (scale, shift) in [(1., 0.), (1., 100.), (10., 500.), (30., 2000.)] {
            let place = Matrix4::from_translation(Vector3::new(shift, -shift, 0.7 * shift))
                * turn
                * Matrix4::from_scale(scale);
            let circle: Edge = builder::circle_arc(
                &Vertex::new(place.transform_point(Point3::new(2., 0., 0.))),
                &Vertex::new(place.transform_point(Point3::new(0., 2., 0.))),
                place.transform_point(Point3::new(2_f64.sqrt(), 2_f64.sqrt(), 0.)),
            );
            let axis = place.transform_vector(Vector3::unit_z());
            let surface: Surface = ExtrudedCurve::by_extrusion(circle.curve(), axis * 5.).into();
            // The steeper lines run at nine degrees to the axis.
            for (angle, rise) in (0..90).flat_map(|angle| [(angle, 0.3), (angle, 6.3)]) {
                let (y, x) = (angle as f64).to_radians().sin_cos();
                let along = Vector3::new(-y, x, rise);
                // Zero touches the cylinder. The others cross it twice, however close by.
                for inset in [0., 1e-12, 1e-10, 1e-8, 1e-3].map(|inset| inset / scale) {
                    let at = |t: f64| {
                        let foot = Point3::new((2. - inset) * x, (2. - inset) * y, 1.);
                        place.transform_point(foot + along * t)
                    };
                    let half = (inset * (4. - inset)).sqrt();
                    let line = Line(at(-3.), at(-2.));
                    for expected in [-half, half].map(at) {
                        let edge = builder::line(
                            &Vertex::new(expected - axis),
                            &Vertex::new(expected + axis),
                        );
                        let found = edge_crossing(&surface, &line, &edge).unwrap();
                        assert!(found.distance(expected) < 1e-9, "{inset} {found:?}");
                        if inset * scale >= 1e-10 {
                            let root = line_intersection(&surface, &line, expected).unwrap();
                            assert!(root.distance(expected) < 2e-5, "{inset} {root:?}");
                        }
                    }
                }
            }
        }
    }
}
