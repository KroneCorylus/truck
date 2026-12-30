use super::*;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic};

/// Fillets selected straight edges of a closed convex planar shell at a common radius.
/// All selected edges at a vertex receive an exact spherical corner when their supporting
/// planes share an inward offset center (always for three independent planes). One selected edge
/// ends on the remaining plane with an exact elliptical intersection. Two selected
/// right-angle edges sharing a plane meet along an exact elliptical miter, including
/// oblique outline corners: the rounds are tangent to their supporting planes,
/// but meet with a crease along the miter. The third edge is only shortened, never rounded.
/// Planar end faces trim the cylindrical patch; its radius may exceed the spine length
/// when the trimmed patch remains inside the original convex shell.
/// Collinear chain subdivisions are retained. Other junctions,
/// curved faces, concave shells and radii that collapse an edge return `None`. Input topology
/// and geometry are not modified. Planarity and straightness are checked at sampled points.
///
/// Planar contact faces, rational cylindrical fillets and spherical corner patches are exact.
/// `tol` is the geometric validation tolerance; the tessellated Steiner-volume error is
/// bounded separately by the tessellation tolerance times the curved area.
pub fn fillet_edges<C, S>(
    shell: &Shell<Point3, C, S>,
    edges: &[EdgeID<C>],
    radius: f64,
    tol: f64,
) -> Option<Shell<Point3, C, S>>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    Line<Point3>: ToSameGeometry<C>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
    NurbsSurface<Vector4>: ToSameGeometry<S>,
    Processor<Sphere, Matrix4>: ToSameGeometry<S>,
{
    try_fillet_edges(shell, edges, radius, tol).ok()
}

/// Equal-radius edge fillets with stable failure codes and face context.
/// Unsupported junction valence returns [`Code::UnsupportedTopology`], two-edge corners
/// without right-angle supports return [`Code::UnsupportedGeometry`], and radii that leave the
/// available faces or collapse trimmed edges return [`Code::OutsideNeighbour`].
pub fn try_fillet_edges<C, S>(
    shell: &Shell<Point3, C, S>,
    edges: &[EdgeID<C>],
    radius: f64,
    tol: f64,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    Line<Point3>: ToSameGeometry<C>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
    NurbsSurface<Vector4>: ToSameGeometry<S>,
    Processor<Sphere, Matrix4>: ToSameGeometry<S>,
{
    validate_tolerance(tol, "fillet_edges")?;
    if !radius.is_finite() || radius <= 0.0 {
        return Err(
            Diagnostic::new(Code::InvalidParameter, "fillet_edges", "validate_input")
                .parameter("radius", radius),
        );
    }
    fillet_convex_edges(shell, edges.iter().map(|&id| (id, radius)), tol)
}

/// Fillets each edge at its own radius. A fully selected corner of four edges whose
/// radii differ is closed by a patch tangent to the cylinders around it.
pub(super) fn fillet_convex_edges<C, S>(
    shell: &Shell<Point3, C, S>,
    edges: impl ExactSizeIterator<Item = (EdgeID<C>, f64)>,
    tol: f64,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    Line<Point3>: ToSameGeometry<C>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
    NurbsSurface<Vector4>: ToSameGeometry<S>,
    Processor<Sphere, Matrix4>: ToSameGeometry<S>,
{
    let error = |code| Diagnostic::new(code, "fillet_edges", "validate_input");
    let failed = || {
        Diagnostic::new(
            Code::BlendConstructionFailed,
            "fillet_edges",
            "construct_blend",
        )
    };
    if shell.shell_condition() != shell::ShellCondition::Closed {
        return Err(error(Code::InvalidInputTopology));
    }
    let count = edges.len();
    let radii: HashMap<_, _> = edges.collect();
    if radii.len() != count {
        return Err(error(Code::DuplicateSelection));
    }
    if radii.is_empty() {
        return Ok(shell.clone());
    }
    let selected: HashSet<_> = radii.keys().copied().collect();
    let convex::ConvexShell {
        vertex_index,
        vertices,
        edge_index,
        original_edges,
        planes,
        incident,
        sides,
    } = convex::validate(shell, &selected, tol, "fillet_edges")?;
    let mut centers = Vec::new();
    let mut contacts: Vec<HashMap<usize, Vertex<Point3>>> = Vec::new();
    let mut miters = vec![None; vertices.len()];
    let mut terminations = vec![None; vertices.len()];
    let mut patches: HashMap<usize, Vec<PatchSide<C>>> = HashMap::default();
    for (i, vertex) in vertices.iter().enumerate() {
        let chosen: Vec<_> = incident[i]
            .iter()
            .copied()
            .filter(|&k| selected.contains(&original_edges[k].id()))
            .collect();
        if chosen.is_empty() {
            centers.push(vertex.point());
            contacts.push(HashMap::default());
            continue;
        }
        let face_set: HashSet<_> = incident[i].iter().flat_map(|&k| sides[k]).collect();
        let mut faces: Vec<_> = face_set.into_iter().collect();
        faces.sort_unstable();
        let touched: HashSet<_> = chosen.iter().flat_map(|&k| sides[k]).collect();
        let radius = radii[&original_edges[chosen[0]].id()];
        if chosen
            .iter()
            .any(|&k| radii[&original_edges[k].id()] != radius)
        {
            let n = chosen.len();
            if n != 4 || n != incident[i].len() || n != faces.len() {
                return Err(error(Code::UnsupportedTopology));
            }
            let mut points = HashMap::default();
            for &f in &faces {
                // The contact lines of the two rounds that share this face meet here.
                let mut constraints = vec![planes[f]];
                for &k in chosen.iter().filter(|&&k| sides[k].contains(&f)) {
                    let (n, d) = planes[sides[k][usize::from(sides[k][0] == f)]];
                    let radius = radii[&original_edges[k].id()];
                    constraints.push((n, d - radius * (1.0 - n.dot(planes[f].0))));
                }
                let [p, q, r] = constraints[..] else {
                    return Err(error(Code::UnsupportedTopology));
                };
                let point = Matrix3::from_cols(p.0, q.0, r.0)
                    .transpose()
                    .invert()
                    .ok_or_else(failed)?
                    * Vector3::new(p.1, q.1, r.1);
                points.insert(f, Vertex::new(Point3::from_vec(point)));
            }
            patches.insert(i, Vec::new());
            contacts.push(points);
            centers.push(vertex.point());
            continue;
        }
        let mut equations: Vec<_> = faces
            .iter()
            .map(|&f| {
                let (n, d) = planes[f];
                (n, d - if touched.contains(&f) { radius } else { 0.0 })
            })
            .collect();
        match (chosen.len(), incident[i].len(), faces.len()) {
            (1, 3, 3) => {
                let face = *faces
                    .iter()
                    .find(|f| !touched.contains(f))
                    .ok_or_else(failed)?;
                terminations[i] = Some(planes[face]);
            }
            (n, edges, faces) if n >= 3 && n == edges && n == faces => {}
            (2, 3, 3) => {
                let shared = sides[chosen[0]]
                    .into_iter()
                    .find(|f| sides[chosen[1]].contains(f))
                    .ok_or_else(failed)?;
                if faces
                    .iter()
                    .any(|&f| f != shared && planes[f].0.dot(planes[shared].0).abs() > TOLERANCE)
                {
                    return Err(error(Code::UnsupportedGeometry));
                }
                let away = |k: usize| {
                    let e = &original_edges[k];
                    (if e.front() == vertex {
                        e.back().point() - vertex.point()
                    } else {
                        e.front().point() - vertex.point()
                    })
                    .normalize()
                };
                miters[i] = Some((away(chosen[0]) - away(chosen[1])).normalize());
            }
            (2, 2, 2) => {
                let away = |k: usize| {
                    let e = &original_edges[k];
                    if e.front() == vertex {
                        e.back().point() - vertex.point()
                    } else {
                        e.front().point() - vertex.point()
                    }
                };
                let axis = away(chosen[0]).normalize();
                if !axis.near(&(-away(chosen[1]).normalize())) {
                    return Err(error(Code::UnsupportedTopology));
                }
                equations.push((axis, axis.dot(vertex.point().to_vec())));
            }
            _ => return Err(error(Code::UnsupportedTopology)),
        }
        let center = if equations.len() > 3 {
            let mut matrix = Matrix3::zero();
            let mut rhs = Vector3::zero();
            for &(normal, distance) in &equations {
                matrix +=
                    Matrix3::from_cols(normal * normal.x, normal * normal.y, normal * normal.z);
                rhs += normal * (distance - normal.dot(vertex.point().to_vec()));
            }
            let center = vertex.point() + matrix.invert().ok_or_else(failed)? * rhs;
            if equations
                .iter()
                .any(|&(n, d)| (n.dot(center.to_vec()) - d).abs() > tol.min(TOLERANCE))
            {
                return Err(error(Code::UnsupportedGeometry));
            }
            center
        } else {
            Point3::from_vec(
                Matrix3::from_cols(equations[0].0, equations[1].0, equations[2].0)
                    .transpose()
                    .invert()
                    .ok_or_else(failed)?
                    * Vector3::new(equations[0].1, equations[1].1, equations[2].1),
            )
        };
        for (f, &(n, d)) in planes.iter().enumerate() {
            let offset =
                if terminations[i].is_some() || (faces.contains(&f) && !touched.contains(&f)) {
                    0.0
                } else {
                    radius
                };
            if n.dot(center.to_vec()) > d - offset + TOLERANCE {
                return Err(error(Code::OutsideNeighbour).parameter("radius", radius));
            }
        }
        contacts.push(
            touched
                .into_iter()
                .map(|f| {
                    let mut point = center + radius * planes[f].0;
                    if let Some((normal, distance)) = terminations[i] {
                        let edge = &original_edges[chosen[0]];
                        let axis = (edge.back().point() - edge.front().point()).normalize();
                        point -=
                            axis * ((normal.dot(point.to_vec()) - distance) / normal.dot(axis));
                    }
                    (f, Vertex::new(point))
                })
                .collect(),
        );
        if miters[i].is_some() {
            let shared = sides[chosen[0]]
                .into_iter()
                .find(|f| sides[chosen[1]].contains(f))
                .ok_or_else(failed)?;
            let tip = Vertex::new(vertex.point() - radius * planes[shared].0);
            for &f in &faces {
                if f != shared {
                    contacts[i].insert(f, tip.clone());
                }
            }
        }
        centers.push(center);
    }
    let mut trims: Vec<[Edge<Point3, C>; 2]> = Vec::new();
    let mut arcs: Vec<Option<[Edge<Point3, C>; 2]>> = Vec::new();
    let mut fillets = Vec::new();
    let mut arc_map = HashMap::default();
    for (k, edge) in original_edges.iter().enumerate() {
        let [a, b] = sides[k];
        let radius = radii.get(&edge.id()).copied();
        let [v0, v1] = [edge.front(), edge.back()].map(|v| vertex_index[&v.id()]);
        let point = |v: usize, face: usize, other: usize| {
            contacts[v]
                .get(&face)
                .or_else(|| contacts[v].get(&other))
                .unwrap_or(&vertices[v])
                .clone()
        };
        let make_line = |p: &Vertex<Point3>, q: &Vertex<Point3>| {
            let direction = q.point() - p.point();
            if direction.dot(edge.back().point() - edge.front().point()) <= TOLERANCE2 {
                let failure = error(Code::OutsideNeighbour);
                let mut values = radii.values().copied();
                let common = values.next().filter(|r| values.all(|v| v == *r));
                return Err(match radius.or(common) {
                    Some(r) => failure.parameter("radius", r),
                    None => failure,
                });
            }
            Ok(Edge::new(
                p,
                q,
                Line(p.point(), q.point()).to_same_geometry(),
            ))
        };
        let Some(radius) = radius else {
            let line = make_line(&point(v0, a, b), &point(v1, a, b))?;
            trims.push([line.clone(), line]);
            arcs.push(None);
            continue;
        };
        let [a0, b0, a1, b1] = [
            contacts[v0][&a].clone(),
            contacts[v0][&b].clone(),
            contacts[v1][&a].clone(),
            contacts[v1][&b].clone(),
        ];
        let line_a = make_line(&a0, &a1)?;
        let line_b = make_line(&b0, &b1)?;
        let arc_curve = |v: usize| {
            let center = centers[v];
            let (n, m) = (planes[a].0, planes[b].0);
            let w = ((1.0 + n.dot(m)) / 2.0).sqrt();
            let middle = center + radius * (n + m) / (1.0 + n.dot(m));
            let mut curve = NurbsCurve::new(BSplineCurve::new(
                KnotVec::bezier_knot(2),
                vec![
                    (center + radius * n).to_vec().extend(1.0),
                    middle.to_vec().extend(1.0) * w,
                    (center + radius * m).to_vec().extend(1.0),
                ],
            ));
            let end_plane = terminations[v]
                .or_else(|| miters[v].map(|n| (n, n.dot(vertices[v].point().to_vec()))));
            if let Some((normal, distance)) = end_plane {
                let axis = (edge.back().point() - edge.front().point()).normalize();
                // Axial projection gives the exact ellipse where a cylinder meets an end plane.
                for p in curve.control_points_mut() {
                    let offset = normal.dot(p.truncate()) - distance * p.w;
                    *p -= (axis * (offset / normal.dot(axis))).extend(0.0);
                }
            }
            curve
        };
        let [(curve0, rail0), (curve1, rail1)] = [v0, v1].map(|v| {
            if !patches.contains_key(&v) {
                let curve = arc_curve(v);
                return (curve.clone(), curve);
            }
            let toward = |k: usize| {
                let e = &original_edges[k];
                let direction = (e.back().point() - e.front().point()).normalize();
                if vertex_index[&e.back().id()] == v {
                    direction
                } else {
                    -direction
                }
            };
            let neighbours = [a, b].map(|f| {
                let other = incident[v]
                    .iter()
                    .find(|&&other| other != k && sides[other].contains(&f));
                toward(*other.unwrap())
            });
            corner_arc(
                [a, b].map(|f| (contacts[v][&f].point(), planes[f].0)),
                neighbours,
                toward(k),
                radius,
            )
        });
        // End planes trim the rolling ball. Bound the actual rational patch by its
        // positive-weight control hull instead of requiring the full ball to fit.
        if ![&curve0, &curve1].iter().all(|curve| {
            curve.control_points().iter().all(|p| {
                p.w > 0.0
                    && p.w.is_finite()
                    && planes.iter().all(|&(normal, distance)| {
                        normal.dot(p.truncate()) / p.w <= distance + TOLERANCE
                    })
            })
        }) {
            return Err(error(Code::OutsideNeighbour).parameter("radius", radius));
        }
        let mut make_arc = |v: usize,
                            front: &Vertex<Point3>,
                            back: &Vertex<Point3>,
                            curve: &NurbsCurve<Vector4>| {
            let pair = miters[v].is_none().then_some((a.min(b), a.max(b)));
            let edge = arc_map
                .entry((v, pair))
                .or_insert_with(|| Edge::new(front, back, curve.to_same_geometry()));
            if edge.front() == front {
                edge.clone()
            } else {
                edge.inverse()
            }
        };
        let arc0 = make_arc(v0, &a0, &b0, &curve0);
        let arc1 = make_arc(v1, &a1, &b1, &curve1);
        let surface = NurbsSurface::new(BSplineSurface::new(
            (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
            rail0
                .control_points()
                .iter()
                .zip(rail1.control_points())
                .map(|(&p, &q)| vec![p, q])
                .collect(),
        ));
        for (v, arc, curve) in [(v0, &arc0, &curve0), (v1, &arc1, &curve1)] {
            if let Some(sides) = patches.get_mut(&v) {
                let mut curve = curve.clone();
                if !arc.orientation() {
                    curve.invert();
                }
                sides.push(PatchSide {
                    arc: arc.id(),
                    curve,
                    support: surface.clone(),
                });
            }
        }
        fillets.push(Face::new(
            vec![wire![
                line_a.inverse(),
                arc0.clone(),
                line_b.clone(),
                arc1.inverse()
            ]],
            surface.to_same_geometry(),
        ));
        trims.push([line_a, line_b]);
        arcs.push(Some([arc0, arc1]));
    }
    let mut result = Shell::new();
    for (f, face) in shell.iter().enumerate() {
        let boundary = face.boundaries().pop().ok_or_else(failed)?;
        let lines: Vec<_> = boundary
            .iter()
            .map(|edge| {
                let k = edge_index[&edge.id()];
                let line = &trims[k][usize::from(sides[k][1] == f)];
                if edge.orientation() {
                    line.clone()
                } else {
                    line.inverse()
                }
            })
            .collect();
        let mut wire = Wire::new();
        for i in 0..lines.len() {
            wire.push_back(lines[i].clone());
            let next = &lines[(i + 1) % lines.len()];
            if lines[i].back() == next.front() {
                continue;
            }
            let v = vertex_index[&boundary[i].back().id()];
            let k = *incident[v]
                .iter()
                .find(|&&k| arcs[k].is_some())
                .ok_or_else(failed)?;
            let end = usize::from(original_edges[k].back() == &vertices[v]);
            let arc = &arcs[k].as_ref().ok_or_else(failed)?[end];
            let arc = if arc.front() == lines[i].back() {
                arc.clone()
            } else {
                arc.inverse()
            };
            if arc.back() != next.front() {
                return Err(failed());
            }
            wire.push_back(arc);
        }
        result.push(
            Face::try_new(vec![wire], face.oriented_surface()).map_err(|e| {
                Diagnostic::new(
                    Code::InvalidOutputTopology,
                    "fillet_edges",
                    "validate_output",
                )
                .face(f)
                .with_coded_source(e)
            })?,
        );
    }
    result.extend(fillets);
    for (v, vertex) in vertices.iter().enumerate() {
        if contacts[v].len() < 3 || miters[v].is_some() {
            continue;
        }
        let mut remaining: Vec<_> = incident[v]
            .iter()
            .map(|&k| {
                let end = usize::from(original_edges[k].back() == vertex);
                let arc = &arcs[k].as_ref().unwrap()[end];
                if end == 0 {
                    arc.inverse()
                } else {
                    arc.clone()
                }
            })
            .collect();
        let mut boundary = wire![remaining.pop().ok_or_else(failed)?];
        while !remaining.is_empty() {
            let i = remaining
                .iter()
                .position(|edge| Some(edge.front()) == boundary.back_vertex())
                .ok_or_else(failed)?;
            boundary.push_back(remaining.remove(i));
        }
        if let Some(sides) = patches.get(&v) {
            let surface = tangent_patch(&boundary, sides, tol)?;
            result.push(
                Face::try_new(vec![boundary], surface.to_same_geometry())
                    .map_err(|e| error(Code::InvalidOutputTopology).with_coded_source(e))?,
            );
            continue;
        }
        let normals: Vec<_> = contacts[v].keys().map(|&f| planes[f].0).collect();
        let y = if normals.len() > 3 {
            (vertex.point() - centers[v]).normalize()
        } else {
            (Matrix3::from_cols(normals[0], normals[1], normals[2])
                .transpose()
                .invert()
                .ok_or_else(failed)?
                * Vector3::new(1.0, 1.0, 1.0))
            .normalize()
        };
        let z = normals[0].cross(y).normalize();
        let x = y.cross(z);
        let transform = Matrix4::from_cols(
            x.extend(0.0),
            y.extend(0.0),
            z.extend(0.0),
            centers[v].to_vec().extend(1.0),
        );
        let sphere = Processor::new(Sphere::new(
            Point3::origin(),
            radii[&original_edges[incident[v][0]].id()],
        ))
        .transformed(transform);
        result.push(
            Face::try_new(vec![boundary], sphere.to_same_geometry()).map_err(|e| {
                Diagnostic::new(
                    Code::InvalidOutputTopology,
                    "fillet_edges",
                    "validate_output",
                )
                .with_coded_source(e)
            })?,
        );
    }
    (result.shell_condition() == shell::ShellCondition::Closed)
        .then_some(result)
        .ok_or_else(|| {
            Diagnostic::new(
                Code::InvalidOutputTopology,
                "fillet_edges",
                "validate_output",
            )
        })
}

/// The end of a round at an unequal corner, and the plain arc bounding it on the cylinder.
///
/// At each contact the curve leaves along the neighbouring contact line, given as a unit
/// vector toward the corner. Both rounds then ask the corner patch for the same twist, so it
/// can meet them tangentially. The curve is `arc(t) + z(t) axis` with cubic `z`, written as
/// one rational quintic lying exactly on the cylinder.
fn corner_arc(
    [(p, n), (q, m)]: [(Point3, Vector3); 2],
    neighbours: [Vector3; 2],
    axis: Vector3,
    radius: f64,
) -> (NurbsCurve<Vector4>, NurbsCurve<Vector4>) {
    let w = ((1.0 + n.dot(m)) / 2.0).sqrt();
    let center = p - radius * n;
    let arc = [
        p,
        center + radius * (n + m) / (1.0 + n.dot(m)),
        center + radius * m,
    ];
    let height = (q - arc[2]).dot(axis);
    let rise = |neighbour: Vector3, tangent: Vector3| {
        2.0 * w * tangent.magnitude2() * neighbour.dot(axis) / neighbour.dot(tangent)
    };
    let z = [
        0.0,
        rise(neighbours[0], arc[1] - arc[0]) / 3.0,
        height + rise(neighbours[1], arc[1] - arc[2]) / 3.0,
        height,
    ];
    let weights = [1.0, w, 1.0];
    let mut controls = vec![Vector4::zero(); 6];
    for (i, binomial) in [1.0, 2.0, 1.0].into_iter().enumerate() {
        for (j, other) in [1.0, 3.0, 3.0, 1.0].into_iter().enumerate() {
            let share = binomial * other / [1.0, 5.0, 10.0, 10.0, 5.0, 1.0][i + j];
            controls[i + j] += (arc[i] + axis * z[j]).to_vec().extend(1.0) * (weights[i] * share);
        }
    }
    let reach = axis * z.into_iter().fold(f64::NEG_INFINITY, f64::max);
    let rail = arc
        .iter()
        .zip(weights)
        .map(|(&point, w)| (point + reach).to_vec().extend(1.0) * w)
        .collect();
    (
        NurbsCurve::new(BSplineCurve::new(KnotVec::bezier_knot(5), controls)),
        NurbsCurve::new(BSplineCurve::new(KnotVec::bezier_knot(2), rail)),
    )
}

/// A cylinder arc around an unequal corner: `curve` follows the absolute arc on `support`.
struct PatchSide<C> {
    arc: EdgeID<C>,
    curve: NurbsCurve<Vector4>,
    support: NurbsSurface<Vector4>,
}

fn tangent_patch<C>(
    boundary: &Wire<Point3, C>,
    sides: &[PatchSide<C>],
    tol: f64,
) -> Result<NurbsSurface<Vector4>, Diagnostic> {
    use truck_modeling::{builder, Edge, Surface, Vertex, Wire};
    let failed = || {
        Diagnostic::new(
            Code::BlendConstructionFailed,
            "fillet_edges",
            "tangent_corner_patch",
        )
    };
    let corners: Vec<_> = boundary
        .iter()
        .map(|arc| Vertex::new(arc.front().point()))
        .collect();
    let mut wire = Wire::new();
    let mut supports = Vec::new();
    for (i, arc) in boundary.iter().enumerate() {
        let side = sides
            .iter()
            .find(|side| side.arc == arc.id())
            .ok_or_else(failed)?;
        let mut curve = side.curve.clone();
        if !arc.orientation() {
            curve.invert();
        }
        wire.push_back(Edge::new(
            &corners[i],
            &corners[(i + 1) % corners.len()],
            curve.into(),
        ));
        supports.push(Some(Surface::NurbsSurface(side.support.clone())));
    }
    let face = builder::try_fill_with_tangency(&wire, &supports, tol, CORNER_ANGLE)
        .map_err(|e| failed().with_source(e))?;
    let Surface::NurbsSurface(surface) = face.oriented_surface() else {
        return Err(failed());
    };
    // Aligning the fill's spans can repeat an interior knot once more than its degree allows.
    let excess = |knots: &KnotVec, degree: usize| {
        (degree + 1..knots.len() - 2 * degree - 1)
            .find(|&i| knots[i + degree] - knots[i] <= TOLERANCE)
    };
    let mut base = surface.non_rationalized().clone();
    while let Some(i) = excess(base.uknot_vec(), base.udegree()) {
        base.try_remove_uknot(i).map_err(|_| failed())?;
    }
    while let Some(i) = excess(base.vknot_vec(), base.vdegree()) {
        base.try_remove_vknot(i).map_err(|_| failed())?;
    }
    Ok(NurbsSurface::new(base))
}

/// Largest angle in radians between a corner patch and the rounds it joins.
const CORNER_ANGLE: f64 = 0.001;
