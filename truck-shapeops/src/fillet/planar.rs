use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_modeling::*;

fn crosses(a: Point3, b: Point3, c: Point3, d: Point3, normal: Vector3, epsilon: f64) -> bool {
    let side = |a: Point3, b: Point3, p: Point3| (b - a).normalize().cross(p - a).dot(normal);
    let opposite = |x: f64, y: f64| (x > epsilon && y < -epsilon) || (y > epsilon && x < -epsilon);
    opposite(side(a, b, c), side(a, b, d)) && opposite(side(c, d, a), side(c, d, b))
}

fn any_segment_pair(
    a: &[Point3],
    b: Option<&[Point3]>,
    normal: Vector3,
    clearance: f64,
    mut test: impl FnMut(usize, usize) -> bool,
) -> bool {
    if a.len() + b.map_or(0, <[_]>::len) <= 32
        || !normal.magnitude2().is_finite()
        || normal.so_small()
    {
        return (0..a.len()).any(|i| {
            let range = b.map_or(i + 1..a.len(), |b| 0..b.len());
            range.into_iter().any(|j| test(i, j))
        });
    }
    if a.is_empty() {
        return false;
    }
    let normal = normal.normalize();
    let axis = if normal.x.abs() < 0.9 {
        Vector3::unit_x()
    } else {
        Vector3::unit_y()
    };
    let x = normal.cross(axis).normalize();
    let y = normal.cross(x);
    let project = |p: Point3| [(p - a[0]).dot(x), (p - a[0]).dot(y)];
    let mut segments: Vec<_> = std::iter::once(a)
        .chain(b)
        .enumerate()
        .flat_map(|(group, points)| {
            (0..points.len()).map(move |i| {
                let (p, q) = (project(points[i]), project(points[(i + 1) % points.len()]));
                (
                    [p[0].min(q[0]), p[1].min(q[1])],
                    [p[0].max(q[0]), p[1].max(q[1])],
                    group,
                    i,
                )
            })
        })
        .collect();
    let extent = segments.iter().fold(0.0_f64, |extent, (min, max, _, _)| {
        min.iter().chain(max).fold(extent, |m, v| m.max(v.abs()))
    });
    // Projected bounds only discard distant pairs; the original predicates decide contact.
    let padding = clearance + 64.0 * f64::EPSILON * (1.0 + extent);
    segments.sort_unstable_by(|a, b| a.0[0].total_cmp(&b.0[0]));
    for (i, &(min_a, max_a, group_a, index_a)) in segments.iter().enumerate() {
        for &(min_b, max_b, group_b, index_b) in &segments[i + 1..] {
            if min_b[0] > max_a[0] + padding {
                break;
            }
            if (b.is_some() && group_a == group_b)
                || min_b[1] > max_a[1] + padding
                || min_a[1] > max_b[1] + padding
            {
                continue;
            }
            let (i, j) = if b.is_none() {
                (index_a.min(index_b), index_a.max(index_b))
            } else if group_a == 0 {
                (index_a, index_b)
            } else {
                (index_b, index_a)
            };
            if test(i, j) {
                return true;
            }
        }
    }
    false
}

pub(super) fn valid_polygon(points: &[Point3], normal: Vector3, epsilon: f64) -> bool {
    if points.len() < 3 {
        return false;
    }
    polygon_area(points).dot(normal) > epsilon * epsilon
        && (0..points.len()).all(|i| points[i].distance(points[(i + 1) % points.len()]) > epsilon)
        && !any_segment_pair(points, None, normal, epsilon, |i, j| {
            if j == i + 1 || (i == 0 && j == points.len() - 1) {
                return false;
            }
            let (a, b) = (points[i], points[(i + 1) % points.len()]);
            let (c, d) = (points[j], points[(j + 1) % points.len()]);
            crosses(a, b, c, d, normal, epsilon)
                || ![(a, c, d), (b, c, d), (c, a, b), (d, a, b)]
                    .iter()
                    .all(|&(p, q, r)| {
                        let axis = r - q;
                        let t = ((p - q).dot(axis) / axis.magnitude2()).clamp(0.0, 1.0);
                        p.distance(q + t * axis) > epsilon
                    })
        })
}

pub(super) fn polygon_area(points: &[Point3]) -> Vector3 {
    (0..points.len())
        .map(|i| (points[i] - points[0]).cross(points[(i + 1) % points.len()] - points[0]))
        .sum()
}

/// Points along the wire, or `None` where an intersection curve has no point on its supports.
pub(super) fn try_sample_wire(wire: &Wire, tolerance: f64) -> Option<Vec<Point3>> {
    let mut samples = Vec::new();
    for edge in wire {
        let curve = edge.oriented_curve();
        let range = curve.range_tuple();
        let (_, mut points) = match &curve {
            Curve::IntersectionCurve(curve) => curve.try_parameter_division(range, tolerance)?,
            curve => curve.parameter_division(range, tolerance),
        };
        points.pop();
        samples.append(&mut points);
    }
    Some(samples)
}

/// Replaces `error`, about refused trims, where one of these boundaries could not be sampled.
pub(super) fn trim_error<'a>(
    boundaries: impl IntoIterator<Item = &'a Wire>,
    tol: f64,
    error: Diagnostic,
) -> Diagnostic {
    let mut boundaries = boundaries.into_iter();
    if boundaries.all(|w| try_sample_wire(w, tol).is_some()) {
        return error;
    }
    let mut unsampled = Diagnostic::new(Code::ProjectionFailed, error.operation, "sample_boundary");
    unsampled.context = error.context;
    unsampled
}

fn loops_intersect(a: &[Point3], b: &[Point3], normal: Vector3, epsilon: f64) -> bool {
    any_segment_pair(a, Some(b), normal, epsilon, |i, j| {
        crosses(
            a[i],
            a[(i + 1) % a.len()],
            b[j],
            b[(j + 1) % b.len()],
            normal,
            epsilon,
        )
    })
}

pub(super) fn inside(p: Point3, original: &[Point3], normal: Vector3, epsilon: f64) -> bool {
    all_inside(std::iter::once(p), original, normal, epsilon)
}

fn all_inside(
    mut points: impl Iterator<Item = Point3>,
    original: &[Point3],
    normal: Vector3,
    epsilon: f64,
) -> bool {
    let x = (original[1] - original[0]).normalize();
    let y = normal.cross(x);
    let project = |p: Point3| Point2::new((p - original[0]).dot(x), (p - original[0]).dot(y));
    let original: Vec<_> = original.iter().map(|&p| project(p)).collect();
    let extent = original
        .iter()
        .fold(0.0_f64, |m, p| m.max(p.x.abs()).max(p.y.abs()));
    let padding = epsilon + 64.0 * f64::EPSILON * (1.0 + extent);
    points.all(|p| {
        let p = project(p);
        let mut winding = false;
        for j in 0..original.len() {
            let (a, b) = (original[j], original[(j + 1) % original.len()]);
            let axis = b - a;
            if p.x >= a.x.min(b.x) - padding
                && p.x <= a.x.max(b.x) + padding
                && p.y >= a.y.min(b.y) - padding
                && p.y <= a.y.max(b.y) + padding
            {
                let t = ((p - a).dot(axis) / axis.magnitude2()).clamp(0.0, 1.0);
                if p.distance(a + t * axis) <= epsilon {
                    return true;
                }
            }
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * axis.x / axis.y {
                winding = !winding;
            }
        }
        winding
    })
}

pub(super) fn contained(
    points: &[Point3],
    original: &[Point3],
    normal: Vector3,
    epsilon: f64,
) -> bool {
    if points.is_empty() {
        return true;
    }
    let samples = (0..points.len()).flat_map(|i| {
        [
            points[i],
            points[i] + (points[(i + 1) % points.len()] - points[i]) / 2.0,
        ]
    });
    all_inside(samples, original, normal, epsilon)
        && !loops_intersect(points, original, normal, epsilon)
}

pub(super) fn outer_loop(loops: &[Vec<Point3>], normal: Vector3) -> Option<usize> {
    // A valid planar face has one outer loop, larger in projected area than any hole.
    loops
        .iter()
        .map(|points| polygon_area(points).dot(normal).abs())
        .enumerate()
        .max_by(|(_, a), (_, b)| a.total_cmp(b))
        .filter(|(_, area)| area.is_finite() && *area > 0.0)
        .map(|(i, _)| i)
}

pub(super) fn contains_patch(face: &Face, points: &[Point3], normal: Vector3, tol: f64) -> bool {
    let boundaries = face.boundaries();
    let loops = boundaries.iter().map(|w| try_sample_wire(w, tol));
    let Some(loops) = loops.collect::<Option<Vec<_>>>() else {
        return false;
    };
    let Some(outer) = outer_loop(&loops, normal) else {
        return false;
    };
    contained(points, &loops[outer], normal, TOLERANCE)
        && loops
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != outer)
            .all(|(_, hole)| {
                !loops_touch(points, hole, normal, TOLERANCE)
                    && !inside(hole[0], points, normal, TOLERANCE)
                    && !inside(points[0], hole, normal, TOLERANCE)
            })
}

pub(super) struct Neighborhood {
    pub vertices: Vec<Vertex>,
    pub original_edges: Vec<Edge>,
    pub edge_index: HashMap<EdgeID, usize>,
    pub planes: Vec<Option<(Vector3, f64)>>,
    pub cylinders: Vec<Option<(Point3, Vector3, f64)>>,
    pub extrusion_supports: Vec<bool>,
    pub torus_supports: Vec<Option<(Point3, Vector3, f64, f64)>>,
    pub cone_supports: Vec<Option<(Point3, Vector3, Rad<f64>)>>,
    pub sphere_supports: Vec<Option<(Point3, f64)>>,
    pub incident: Vec<Vec<usize>>,
    pub sides: Vec<[usize; 2]>,
}

pub(super) fn neighborhood(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    operation: &'static str,
    curved_fillets: bool,
) -> Result<Neighborhood, Diagnostic> {
    let data = collect_neighborhood(shell, selected, operation, curved_fillets)?;
    validate_neighborhood(shell, selected, operation, curved_fillets, &data)?;
    Ok(data)
}

pub(super) fn collect_neighborhood(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    operation: &'static str,
    curved_fillets: bool,
) -> Result<Neighborhood, Diagnostic> {
    collect(shell, selected, operation, curved_fillets, false)
}

/// The same for a shell with a free boundary. An edge there has its only face on both sides.
pub(super) fn collect_open_neighborhood(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    operation: &'static str,
) -> Result<Neighborhood, Diagnostic> {
    collect(shell, selected, operation, false, true)
}

fn collect(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    operation: &'static str,
    curved_fillets: bool,
    open: bool,
) -> Result<Neighborhood, Diagnostic> {
    let error = |code| Diagnostic::new(code, operation, "validate_neighborhood");
    let mut vertices = Vec::new();
    let mut vertex_index = HashMap::default();
    let mut original_edges = Vec::new();
    let mut edge_index = HashMap::default();
    let mut edge_faces: Vec<Vec<(usize, bool)>> = Vec::new();
    let planes: Vec<_> = shell
        .iter()
        .map(|face| match face.oriented_surface() {
            Surface::Plane(plane) => {
                let normal = plane.normal().normalize();
                Some((normal, normal.dot(plane.origin().to_vec())))
            }
            _ => None,
        })
        .collect();
    for (f, face) in shell.iter().enumerate() {
        for edge in face.edge_iter() {
            for vertex in [edge.front(), edge.back()] {
                vertex_index.entry(vertex.id()).or_insert_with(|| {
                    let index = vertices.len();
                    vertices.push(vertex.clone());
                    index
                });
            }
            let k = *edge_index.entry(edge.id()).or_insert_with(|| {
                let index = original_edges.len();
                original_edges.push(edge.absolute_clone());
                edge_faces.push(Vec::new());
                index
            });
            edge_faces[k].push((f, edge.orientation()));
        }
    }
    if selected.iter().any(|id| !edge_index.contains_key(id)) {
        return Err(error(Code::UnknownEdge));
    }
    let mut incident = vec![Vec::new(); vertices.len()];
    let mut sides = Vec::new();
    for (k, edge) in original_edges.iter().enumerate() {
        sides.push(match edge_faces[k][..] {
            [(a, true), (b, false)] | [(b, false), (a, true)] => [a, b],
            [(a, _)] if open => [a, a],
            _ => return Err(error(Code::UnsupportedTopology)),
        });
        for v in [edge.front(), edge.back()] {
            incident[vertex_index[&v.id()]].push(k);
        }
    }
    let extrusion_supports: Vec<_> = shell
        .iter()
        .map(|f| {
            curved_fillets
                && matches!(f.surface(), Surface::Extruded(_))
                && f.oriented_surface().elementary().is_none()
        })
        .collect();
    let mut cylinders = vec![None; shell.len()];
    let mut sphere_supports = vec![None; shell.len()];
    let mut torus_supports = vec![None; shell.len()];
    let mut cone_supports = vec![None; shell.len()];
    if curved_fillets {
        for (f, face) in shell.iter().enumerate() {
            match face.oriented_surface().elementary() {
                Some((
                    Elementary::Cylinder {
                        origin,
                        axis,
                        radius,
                    },
                    true,
                )) => {
                    cylinders[f] = Some((origin, axis, radius));
                }
                Some((Elementary::Sphere { center, radius }, true)) => {
                    sphere_supports[f] = Some((center, radius));
                }
                Some((
                    Elementary::Cone {
                        apex,
                        axis,
                        half_angle,
                    },
                    true,
                )) => {
                    cone_supports[f] = Some((apex, axis, half_angle));
                }
                Some((
                    Elementary::Torus {
                        center,
                        axis,
                        major,
                        minor,
                    },
                    true,
                )) => {
                    torus_supports[f] = Some((center, axis, major, minor));
                }
                _ => {}
            }
        }
    }
    Ok(Neighborhood {
        vertices,
        original_edges,
        edge_index,
        planes,
        incident,
        sides,
        cylinders,
        sphere_supports,
        cone_supports,
        torus_supports,
        extrusion_supports,
    })
}

pub(super) fn validate_neighborhood(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    operation: &'static str,
    curved_fillets: bool,
    data: &Neighborhood,
) -> Result<(), Diagnostic> {
    let error = |code| Diagnostic::new(code, operation, "validate_neighborhood");
    let Neighborhood {
        original_edges,
        planes,
        cylinders,
        extrusion_supports,
        torus_supports,
        cone_supports,
        sphere_supports,
        incident,
        sides,
        ..
    } = data;
    let analytic_corner = selected.len() == 3
        && incident.iter().any(|edges| {
            if edges.len() != 3
                || !edges
                    .iter()
                    .all(|&k| selected.contains(&original_edges[k].id()))
            {
                return false;
            }
            let faces: HashSet<_> = edges.iter().flat_map(|&k| sides[k]).collect();
            faces.len() == 3
                && faces
                    .iter()
                    .filter(|&&f| {
                        cylinders[f].is_some()
                            || sphere_supports[f].is_some()
                            || cone_supports[f].is_some()
                            || (torus_supports[f].is_some() || extrusion_supports[f])
                    })
                    .count()
                    == 1
                && faces.iter().all(|&f| {
                    planes[f].is_some()
                        || cylinders[f].is_some()
                        || sphere_supports[f].is_some()
                        || cone_supports[f].is_some()
                        || (torus_supports[f].is_some() || extrusion_supports[f])
                })
        });
    for edges in incident {
        if !edges
            .iter()
            .any(|&k| selected.contains(&original_edges[k].id()))
        {
            continue;
        }
        if edges.len() != 3
            && edges
                .iter()
                .filter(|&&k| selected.contains(&original_edges[k].id()))
                .count()
                != 1
        {
            return Err(error(Code::UnsupportedTopology));
        }
        let chosen: Vec<_> = edges
            .iter()
            .copied()
            .filter(|&k| selected.contains(&original_edges[k].id()))
            .collect();
        let curved_terminal = curved_fillets
            && edges.len() == 3
            && chosen.len() == 1
            && sides[chosen[0]].iter().all(|&f| planes[f].is_some());
        let analytic_end = analytic_corner
            && edges.len() == 3
            && (chosen.len() == 1
                || chosen.len() == 3
                || (chosen.len() == 2
                    && edges
                        .iter()
                        .flat_map(|&k| sides[k])
                        .any(|f| extrusion_supports[f])))
            && edges.iter().flat_map(|&k| sides[k]).all(|f| {
                planes[f].is_some()
                    || cylinders[f].is_some()
                    || sphere_supports[f].is_some()
                    || cone_supports[f].is_some()
                    || (torus_supports[f].is_some() || extrusion_supports[f])
            });
        for &k in edges {
            for f in sides[k] {
                if planes[f].is_none() && !curved_terminal && !analytic_end {
                    return Err(error(Code::NonPlanarFace).face(f));
                }
            }
            let edge = &original_edges[k];
            if !matches!(edge.curve(), Curve::Line(_))
                && !analytic_end
                && (!curved_terminal || selected.contains(&edge.id()))
            {
                return Err(error(Code::UnsupportedGeometry));
            }
            let axis = edge.back().point() - edge.front().point();
            if axis.so_small() {
                return Err(error(Code::DegenerateCurve));
            }
            let [a, b] = sides[k];
            if selected.contains(&edge.id()) {
                let dihedral = if let (Some((n, _)), Some((m, _))) = (planes[a], planes[b]) {
                    n.cross(m).dot(axis.normalize())
                } else {
                    let curve = edge.curve();
                    let (lo, hi) = curve.range_tuple();
                    let t = (lo + hi) / 2.;
                    let normal = |f: usize| {
                        if let Some((n, _)) = planes[f] {
                            return n;
                        }
                        if let Some((center, _)) = sphere_supports[f] {
                            return (curve.subs(t) - center).normalize();
                        }
                        if let Some((apex, axis, angle)) = cone_supports[f] {
                            let delta = curve.subs(t) - apex;
                            return (delta - axis * delta.dot(axis)).normalize() * angle.0.cos()
                                - axis * angle.0.sin();
                        }
                        if let Some((origin, axis, major, _)) = torus_supports[f] {
                            let delta = curve.subs(t) - origin;
                            let radial = delta - axis * delta.dot(axis);
                            return (delta - radial.normalize() * major).normalize();
                        }
                        if extrusion_supports[f] {
                            let surface = shell[f].oriented_surface();
                            return surface
                                .search_parameter(curve.subs(t), None, 100)
                                .map(|(u, v)| surface.normal(u, v).normalize())
                                .unwrap_or(Vector3::new(f64::NAN, f64::NAN, f64::NAN));
                        }
                        let (origin, axis, _) = cylinders[f].unwrap();
                        let delta = curve.subs(t) - origin;
                        (delta - axis * delta.dot(axis)).normalize()
                    };
                    normal(a).cross(normal(b)).dot(curve.der(t).normalize())
                };
                if !dihedral.is_finite() || dihedral.abs() <= TOLERANCE {
                    return Err(error(Code::BlendConstructionFailed));
                }
                if analytic_end && dihedral < 0. {
                    return Err(error(Code::UnsupportedGeometry));
                }
            }
        }
    }
    Ok(())
}

fn loops_touch(a: &[Point3], b: &[Point3], normal: Vector3, clearance: f64) -> bool {
    let distance = |p: Point3, q: Point3, r: Point3| {
        let axis = r - q;
        let t = ((p - q).dot(axis) / axis.magnitude2()).clamp(0.0, 1.0);
        p.distance(q + t * axis)
    };
    any_segment_pair(a, Some(b), normal, clearance, |i, j| {
        let (a, b, c, d) = (a[i], a[(i + 1) % a.len()], b[j], b[(j + 1) % b.len()]);
        crosses(a, b, c, d, normal, TOLERANCE)
            || [(a, c, d), (b, c, d), (c, a, b), (d, a, b)]
                .iter()
                .any(|&(p, q, r)| distance(p, q, r) <= clearance)
    })
}

pub(crate) fn valid_boundaries(
    face: &Face,
    boundaries: &[Wire],
    normal: Vector3,
    tol: f64,
) -> bool {
    let epsilon = tol.min(TOLERANCE);
    let original = face.boundaries();
    let sample = |wires: &[Wire]| -> Option<Vec<_>> {
        wires.iter().map(|w| try_sample_wire(w, tol)).collect()
    };
    let (Some(original_loops), Some(loops)) = (sample(&original), sample(boundaries)) else {
        return false;
    };
    let Some(outer) = outer_loop(&original_loops, normal).filter(|&i| i < loops.len()) else {
        return false;
    };
    let changed = |i| original.get(i) != boundaries.get(i);
    for (i, points) in loops.iter().enumerate() {
        let orientation = original_loops
            .get(i)
            .map_or(if i == outer { 1. } else { -1. }, |points| {
                polygon_area(points).dot(normal).signum()
            });
        if changed(i) && !valid_polygon(points, normal * orientation, epsilon) {
            return false;
        }
    }
    for i in (0..loops.len()).filter(|&i| i != outer) {
        if (changed(i) || changed(outer))
            && (!contained(&loops[i], &loops[outer], normal, epsilon)
                || loops_touch(&loops[i], &loops[outer], normal, 2.0 * tol))
        {
            return false;
        }
        for j in (0..i).filter(|&j| j != outer) {
            if (changed(i) || changed(j))
                && (loops_touch(&loops[i], &loops[j], normal, 2.0 * tol)
                    || inside(loops[i][0], &loops[j], normal, epsilon)
                    || inside(loops[j][0], &loops[i], normal, epsilon))
            {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests;
