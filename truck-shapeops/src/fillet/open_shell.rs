//! Blends on shells that need not be closed.
use super::chain_guide::{continued_from, ChainGuide, GuideEdge, GuideEnd, Supports};
use super::chamfer::{interpolate, ContactExtent, DistanceMode};
use super::chamfer_miter::chamfer_spline_network::{self, Size};
use super::*;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::ops::Bound;
use std::result::Result;
use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic};
use truck_modeling::{Rad, Surface};
use truck_topology::shell::ShellCondition;

type Shell = truck_modeling::Shell;
type Wire = truck_modeling::Wire;

/// Boundary edges whose directions leave their common plane by less than this sine lie in it.
const PLANAR_END: f64 = 0.01;

/// Whether a chain between the faces `sides` ends at `vertex` on the free boundary of an open
/// shell, which leaves the chain through `edges`.
pub(super) fn ends_on_boundary<C, S>(
    shell: &truck_topology::Shell<Point3, C, S>,
    sides: [usize; 2],
    vertex: &Vertex<Point3>,
    edges: [&Edge<Point3, C>; 2],
) -> bool {
    let uses = |id| shell.edge_iter().filter(|edge| edge.id() == id).count();
    sides[0] != sides[1]
        && edges[0].id() != edges[1].id()
        && edges.iter().all(|edge| uses(edge.id()) == 1)
        && shell
            .iter()
            .enumerate()
            .all(|(i, face)| sides.contains(&i) || face.vertex_iter().all(|v| v != *vertex))
}

/// The vertex of a blend on a free boundary, its parameters on the blend and the boundary edge
/// kept there.
type FreeEnd<'a, C> = (&'a Vertex<Point3>, (f64, f64), &'a Edge<Point3, C>);

/// The edge that closes `blend` on a free boundary, from side 0 to side 1.
///
/// As in OCCT, a boundary that lies in a plane at both vertices stays in that plane. Otherwise the
/// new edge continues both boundary edges with their tangents, or is straight in the parameters
/// of the blend if that would leave it.
pub(super) fn free_end_edge<C, S>(blend: &S, ends: [FreeEnd<'_, C>; 2]) -> Option<Edge<Point3, C>>
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3> + Clone,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>, {
    let mut uvs = [Point2::origin(); 2];
    let mut tangents = [Vector3::zero(); 2];
    let chord = (ends[1].0.point() - ends[0].0.point()).normalize();
    for (side, (vertex, hint, edge)) in ends.into_iter().enumerate() {
        uvs[side] = blend
            .search_parameter(vertex.point(), Some(hint), 100)?
            .into();
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        let t = if edge.absolute_front() == vertex {
            a
        } else if edge.absolute_back() == vertex {
            b
        } else {
            return None;
        };
        tangents[side] = curve.der(t).normalize();
    }
    if !chord.is_finite() || !tangents.iter().all(|t| t.is_finite()) {
        return None;
    }
    let normals = tangents.map(|tangent| tangent.cross(chord));
    let (normal, other) = if normals[0].magnitude2() >= normals[1].magnitude2() {
        (normals[0], tangents[1])
    } else {
        (normals[1], tangents[0])
    };
    let planar = !normal.so_small() && normal.normalize().dot(other).abs() < PLANAR_END;
    let curve = planar
        .then(|| planar_section(blend, uvs, normal.normalize()))
        .flatten()
        .or_else(|| {
            let curve = tangent_curve(blend, uvs, tangents)?;
            let (us, vs) = blend.parameter_range();
            let inside = |p: &Point2| contains(us, p.x) && contains(vs, p.y);
            Some(match curve.control_points().iter().all(inside) {
                true => curve,
                false => BSplineCurve::new(KnotVec::bezier_knot(1), uvs.to_vec()),
            })
        })?;
    let curve = PCurve::new(curve, blend.clone()).to_same_geometry();
    Some(Edge::new(ends[0].0, ends[1].0, curve))
}

fn contains((start, end): ParameterRange, t: f64) -> bool {
    let from_start = match start {
        Bound::Included(a) | Bound::Excluded(a) => a - TOLERANCE <= t,
        Bound::Unbounded => true,
    };
    let to_end = match end {
        Bound::Included(b) | Bound::Excluded(b) => t <= b + TOLERANCE,
        Bound::Unbounded => true,
    };
    from_start && to_end
}

/// The section of `blend` through the points at `uvs` with a plane that contains both.
fn planar_section<S>(blend: &S, uvs: [Point2; 2], normal: Vector3) -> Option<BSplineCurve<Point2>>
where S: ParametricSurface3D {
    let origin = blend.subs(uvs[0].x, uvs[0].y);
    let height = |uv: Point2| (blend.subs(uv.x, uv.y) - origin).dot(normal);
    let station = |w: f64| {
        let mut uv = uvs[0] + (uvs[1] - uvs[0]) * w;
        for _ in 0..32 {
            let distance = height(uv);
            if !distance.is_finite() {
                return None;
            }
            if distance.abs() <= TOLERANCE2 {
                break;
            }
            let (du, dv) = (blend.uder(uv.x, uv.y), blend.vder(uv.x, uv.y));
            // The shortest step on the surface, measured along its parameter lines.
            let (a, b) = (du.dot(normal), dv.dot(normal));
            let (u, v) = (a / du.magnitude2(), b / dv.magnitude2());
            let slope = a * u + b * v;
            if slope <= TOLERANCE {
                return None;
            }
            uv -= Vector2::new(u, v) * (distance / slope);
        }
        (height(uv).abs() <= TOLERANCE * 0.01).then_some(uv)
    };
    let mut count = 5;
    loop {
        let params: Vec<_> = (0..count).map(|i| i as f64 / (count - 1) as f64).collect();
        let points: Vec<_> = params.iter().map(|&w| station(w)).collect::<Option<_>>()?;
        let curve = interpolate(3, &params, points.into_iter())?;
        let planar = (0..4 * (count - 1)).all(|i| {
            let w = (i as f64 + 0.5) / (4 * (count - 1)) as f64;
            height(curve.subs(w)).abs() <= TOLERANCE * 0.1
        });
        if planar {
            return Some(curve);
        }
        count = 2 * count - 1;
        if count > 257 {
            return None;
        }
    }
}

/// A cubic between the points at `uvs` on `blend`, tangent to `tangents` as far as they lie on it.
/// Its handles are half the chord long, in parameters scaled to lengths.
fn tangent_curve<S>(
    blend: &S,
    uvs: [Point2; 2],
    tangents: [Vector3; 2],
) -> Option<BSplineCurve<Point2>>
where
    S: ParametricSurface3D,
{
    let ders = uvs.map(|uv| [blend.uder(uv.x, uv.y), blend.vder(uv.x, uv.y)]);
    let [su, sv] = [0, 1].map(|i| ders[0][i].magnitude().max(ders[1][i].magnitude()));
    let chord = Vector2::new((uvs[1].x - uvs[0].x) * su, (uvs[1].y - uvs[0].y) * sv);
    let length = chord.magnitude();
    let mut directions = [Vector2::zero(); 2];
    for side in 0..2 {
        let [du, dv] = ders[side];
        let on_blend = Matrix3::from_cols(du, dv, du.cross(dv)).invert()? * tangents[side];
        let direction = Vector2::new(on_blend.x * su, on_blend.y * sv).normalize();
        if !direction.is_finite() {
            return None;
        }
        // Both point into the blend, away from the vertex of their side.
        let inward = if side == 0 { chord } else { -chord };
        directions[side] = direction * if direction.dot(inward) < 0. { -1. } else { 1. };
    }
    let turn = directions[0].dot(directions[1]).abs();
    let handles = directions.map(|direction| {
        let along = (direction.dot(chord) / length).abs();
        let handle = direction * (0.5 * length * turn.max(along));
        Vector2::new(handle.x / su, handle.y / sv)
    });
    let points = vec![uvs[0], uvs[0] + handles[0], uvs[1] + handles[1], uvs[1]];
    points
        .iter()
        .all(|p| p.x.is_finite() && p.y.is_finite())
        .then(|| BSplineCurve::new(KnotVec::bezier_knot(3), points))
}

/// How far a chamfer reaches from its edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferSize {
    /// Straight lengths from the wire to the contacts on the faces oriented along and against it,
    /// in its normal sections, as in [`super::try_chamfer_solid_along_wire_chord`].
    Chords(f64, f64),
    /// Lengths on the same sides along the tangent planes at the wire. Each contact is the point
    /// of its face nearest to there, as in [`super::try_chamfer_solid_along_wire`].
    Projected(f64, f64),
    /// A straight length on the side of the face `reference` and the angle there, as in
    /// [`super::try_chamfer_solid_along_wire_angle`].
    Angle {
        /// a face next to the wire
        reference: truck_modeling::FaceID,
        /// from the wire to the contact on the side of `reference`
        distance: f64,
        /// between that side and the chamfer, strictly between 0 and π/2
        angle: Rad<f64>,
    },
}

/// Rounds a tangent-continuous wire of an oriented shell, open or closed.
///
/// `radius` is a function of the wire parameter, where edge `k` covers `[k, k + 1]` in its own
/// parameter scaled to unit length. A constant `f64` is such a function. It must supply
/// derivatives up to second order, and is evaluated a little beyond the ends of an open wire.
///
/// Every edge of the wire must lie between two faces. At an inner vertex, the faces on each side
/// must be one face or be separated by exactly one edge. An open wire may end at a vertex with any
/// number of faces: the round is trimmed against every face between the two beside the wire, and
/// the edges between those are cut where they meet it. A line or conic that leaves an open end
/// may extend past it to meet a contact, and so may a seam between two faces of one surface that
/// leads to the round. An open wire may also end on the free boundary of the shell, where only the
/// two faces beside it meet. The boundary then continues across the round: in its own plane if it
/// lies in one there, and otherwise tangent to the two edges it joins. The faces keep their order
/// and the new ones follow, one per edge of the wire.
///
/// An existing round can be the end face of another one, which gives a miter. No
/// tangent junction patches between meeting rounds are constructed.
///
/// Rounds that leave the faces beside them, are trimmed across a hole, or cut into another face
/// are rejected, and so are wires with an edge that is not in `shell`. Faces that share a vertex
/// with the round are not compared with it, and holes in a curved face only count if its outer loop
/// closes in the parameters of the surface. A face whose holes lie on the wrong side of its
/// boundary is refused, see [`boundaries_agree`](truck_meshalgo::tessellation::boundaries_agree).
/// A convex cylindrical corner of a rim must be larger than the radius.
/// [`super::try_fillet_solid_along_wire`] also builds equal and smaller ones between planes and
/// cylinders.
pub fn try_fillet_shell_along_wire<R: ScalarFunctionD1>(
    shell: &Shell,
    wire: &Wire,
    radius: R,
    tol: f64,
) -> Result<Shell, Diagnostic> {
    let operation = "fillet_shell_along_wire";
    validate(shell, wire, tol, operation)?;
    along_wire::try_fillet_along_wire_or(shell, wire, radius, tol, || None)
        .and_then(|blended| check(shell, blended, &[], tol))
        .map_err(|error| error.operation(operation))
}

/// Rounds edges of an oriented shell, open or closed, each with a constant radius. They may meet at
/// corners of three edges.
///
/// Each edge ends like a wire of its own in [`try_fillet_shell_along_wire`]. Faces keep their
/// order. The rounds follow in the order of `edges`, and then those that only pass through corners.
///
/// - Two edges that bend the same way meet in a crease. Some are refused where the shell goes round
///   the outside of the corner.
/// - Three edges are rounded as if the one that bends the other way came first, or else the one with
///   the largest radius. The ball of the other two then rolls round its end. Those two need the same
///   radius, and three equal radii where all edges bend the same way are refused.
///
/// Edges that run on smoothly into each other are refused. Pass them as one wire to
/// [`try_fillet_shell_along_wire`]. So are two edges that bend opposite ways without the third.
pub fn try_fillet_shell_edges(
    shell: &Shell,
    edges: &[(truck_modeling::Edge, f64)],
    tol: f64,
) -> Result<Shell, Diagnostic> {
    let operation = "fillet_shell_edges";
    let wire: Wire = edges.iter().map(|(edge, _)| edge.clone()).collect();
    validate(shell, &wire, tol, operation)?;
    let mut seen = HashSet::default();
    for (i, (edge, radius)) in edges.iter().enumerate() {
        modeling::positive(*radius, "radius", operation).map_err(|error| error.selection(i))?;
        if !seen.insert(edge.id()) {
            let error = Diagnostic::new(Code::DuplicateSelection, operation, "validate_input");
            return Err(error.selection(i));
        }
    }
    shell_rounds::blend(shell, edges, tol, operation, |shell, wire, radius| {
        try_fillet_shell_along_wire(shell, wire, radius, tol)
    })
    .map(|(blended, places)| in_order(shell, blended, places.into_iter()))
    .map_err(|error| error.operation(operation))
}

/// `blended` with the faces after those of `original` sorted by their `places`.
fn in_order(original: &Shell, mut blended: Shell, places: impl Iterator<Item = usize>) -> Shell {
    let mut new: Vec<_> = places.zip(blended.split_off(original.len())).collect();
    new.sort_by_key(|(place, _)| *place);
    blended.extend(new.into_iter().map(|(_, face)| face));
    blended
}

/// Chamfers a tangent-continuous wire of an oriented shell, open or closed.
///
/// The ends and the result are those of [`try_fillet_shell_along_wire`], but a contact may also
/// pass the edge next to an end inside the shell. The chamfer then continues across the faces
/// behind that edge. Two chamfers meet in the normal section where a contact crosses the seam
/// between their faces, so the sections of a face can lie on the next edge of the wire. Where the
/// contacts reach two seams on different sides in the other order than the wire, the chamfer
/// between them lies on the face before it on one side and on the face after it on the other. Seams
/// on both sides of one vertex are only supported if they cross the contacts in one section.
///
/// An open wire may end at a re-entrant corner of a face beside it, which a contact passes without
/// meeting the edge that leaves the wire there. If a single face closes that end, its surface
/// continues past the corner to the chamfer. A spline continues with the polynomials at the end of
/// its domain.
pub fn try_chamfer_shell_along_wire(
    shell: &Shell,
    wire: &Wire,
    size: ChamferSize,
    tol: f64,
) -> Result<Shell, Diagnostic> {
    let operation = "chamfer_shell_along_wire";
    validate(shell, wire, tol, operation)?;
    let (distances, mode) = lengths(shell, wire, size, operation)?;
    let widest = widest(distances, mode);
    let guide = |passes_corners: bool| {
        let mut guide = chain_guide(shell, wire, widest, passes_corners, tol, operation)?;
        let supports = wire.iter().map(|edge| supports(shell, edge));
        if let Some(supports) = supports.collect::<Option<Vec<_>>>() {
            guide.meet_seams(&supports, (distances, mode));
        }
        Ok(guide)
    };
    let build = |shell: &Shell, guide: &ChainGuide, trim: reentrant_end::Trim<'_>| {
        let exit = |curve: &_, bevel: &_| {
            modeling::consumed_chamfer_exit(curve, bevel)
                .or_else(|| modeling::chamfer_exit::crossing(curve, bevel))
        };
        let extent = (ContactExtent::Chain(guide, 0), exit, None);
        chamfer::try_chamfer_along_wire_with_trim(shell, wire, distances, tol, trim, extent, mode)
    };
    let past_corners = || {
        let guide = guide(true).ok()?;
        reentrant_end::blend(shell, wire, 2. * widest, |shell, trim| {
            build(shell, &guide, trim)
        })
    };
    build(
        shell,
        &guide(false)?,
        &along_wire::trim_contact_edge::<_, Surface>,
    )
    .map(|blended| (blended, Vec::new()))
    .or_else(|error| {
        let missed = error.stage == "trim_faces" && !wire.is_cyclic();
        missed.then(past_corners).flatten().ok_or(error)
    })
    .and_then(|(blended, continued)| check(shell, blended, &continued, tol))
    .map_err(|error| error.operation(operation))
}

/// Chamfers edges of an oriented shell, open or closed, each with its own size. They may meet at
/// corners of three edges.
///
/// The sides of a size follow the direction in which its edge is given, as for a wire of that edge
/// in [`try_chamfer_shell_along_wire`]. Faces keep their order. The bevels follow in the order of
/// `edges`, and then the faces that fill corners.
///
/// - An edge may end alone on the free boundary, where the boundary continues across the bevel as
///   in [`try_chamfer_shell_along_wire`], or on a third face that both contacts reach. Unlike there,
///   a contact that passes a re-entrant corner of its face is refused.
/// - Two edges that bend the same way meet in a miter. If they are not equally deep on the third
///   edge, the deeper bevel goes on across the other one's face, or across the continuation of that
///   face if the shell goes round the corner there.
/// - Three edges are joined by a face with four sides: one bevel keeps its width, and the others end
///   at their normal sections through its contacts. That bevel is the one of the edge that bends the
///   other way, and otherwise the one that reaches furthest along the other edges. If the sections
///   nearly meet, a triangle takes their place.
///
/// Edges that run on smoothly into each other are refused. Pass them as one wire to
/// [`try_chamfer_shell_along_wire`]. So are two edges that bend opposite ways without the third,
/// and three edges where two bevels reach equally far but not all three, since either could keep its
/// width. Bevels that leave the faces beside them or cut into others are rejected.
pub fn try_chamfer_shell_edges(
    shell: &Shell,
    edges: &[(truck_modeling::Edge, ChamferSize)],
    tol: f64,
) -> Result<Shell, Diagnostic> {
    let operation = "chamfer_shell_edges";
    let wire: Wire = edges.iter().map(|(edge, _)| edge.clone()).collect();
    validate(shell, &wire, tol, operation)?;
    let selected: HashSet<_> = wire.iter().map(|edge| edge.id()).collect();
    let data = planar::collect_open_neighborhood(shell, &selected, operation)?;
    let mut sizes = HashMap::default();
    for (i, (edge, size)) in edges.iter().enumerate() {
        let error = |code, stage| Diagnostic::new(code, operation, stage).selection(i);
        // The sides of the network follow the edge itself.
        let alone = Wire::from(vec![edge.absolute_clone()]);
        let size = match *size {
            ChamferSize::Chords(d0, d1) if !edge.orientation() => ChamferSize::Chords(d1, d0),
            ChamferSize::Projected(d0, d1) if !edge.orientation() => ChamferSize::Projected(d1, d0),
            size => size,
        };
        let (distances, mode) =
            lengths(shell, &alone, size, operation).map_err(|error| error.selection(i))?;
        for (name, distance) in [("d0", distances.0), ("d1", distances.1)] {
            modeling::positive(distance, name, operation).map_err(|error| error.selection(i))?;
        }
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        let supports = data.sides[data.edge_index[&edge.id()]].map(|f| shell[f].oriented_surface());
        let at = |t| chamfer::setbacks(&curve, supports.each_ref(), t, distances, mode);
        let (front, back) = at(a)
            .zip(at(b))
            .ok_or_else(|| error(Code::BlendConstructionFailed, "find_contact"))?;
        let size = Size {
            distances,
            mode,
            setbacks: [front[0].max(back[0]), front[1].max(back[1])],
            guide: Some(chain_guide(
                shell,
                &alone,
                widest(distances, mode),
                false,
                tol,
                operation,
            )?),
        };
        if sizes.insert(edge.id(), size).is_some() {
            return Err(error(Code::DuplicateSelection, "validate_input"));
        }
    }
    chamfer_spline_network::construct_on_shell(shell, &sizes, &data, tol)
        .map(|(blended, sources)| {
            let place = |source: Option<_>| edges.iter().position(|(e, _)| Some(e.id()) == source);
            let places = sources
                .into_iter()
                .map(|source| place(source).unwrap_or(edges.len()));
            in_order(shell, blended, places)
        })
        .and_then(|blended| check(shell, blended, &[], tol))
        .map_err(|error| error.operation(operation))
}

/// The distances of `size` on the sides of `wire`, and how they are measured.
fn lengths(
    shell: &Shell,
    wire: &Wire,
    size: ChamferSize,
    operation: &'static str,
) -> Result<((f64, f64), DistanceMode), Diagnostic> {
    let error = |code, stage| Diagnostic::new(code, operation, stage);
    Ok(match size {
        ChamferSize::Chords(d0, d1) => ((d0, d1), DistanceMode::NormalSection),
        ChamferSize::Projected(d0, d1) => ((d0, d1), DistanceMode::TangentProjection),
        ChamferSize::Angle {
            reference,
            distance,
            angle: Rad(radians),
        } => {
            if !radians.is_finite() || radians <= 0. || radians >= std::f64::consts::FRAC_PI_2 {
                let error = error(Code::InvalidParameter, "validate_input");
                return Err(error.parameter("angle", radians));
            }
            let reference_side = side_of(shell, wire, reference)
                .ok_or_else(|| error(Code::UnsupportedTopology, "validate_reference"))?;
            let mode = DistanceMode::NormalSectionAngle {
                reference_side,
                radians,
            };
            ((distance, distance), mode)
        }
    })
}

/// A distance that no contact is further from the wire than, roughly.
fn widest(distances: (f64, f64), mode: DistanceMode) -> f64 {
    match mode {
        DistanceMode::NormalSectionAngle { radians, .. } => distances.0 * radians.tan().max(1.),
        _ => distances.0.max(distances.1),
    }
}

/// The guide of a chamfer that reaches `distance` from `wire`, unless a turn between two edges
/// moves its contacts by more than a tenth of `tol`.
///
/// It continues past each end of the wire as far as the edges that leave it there lean outward, or
/// would if they continued past a corner.
fn chain_guide(
    shell: &Shell,
    wire: &Wire,
    distance: f64,
    passes_corners: bool,
    tol: f64,
    operation: &'static str,
) -> Result<ChainGuide, Diagnostic> {
    let n = wire.len();
    let open = !wire.is_cyclic();
    let mut edges = Vec::with_capacity(n);
    for (index, edge) in wire.iter().enumerate() {
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        if [a, b].iter().any(|&t| curve.try_subs(t).is_none()) {
            return Err(unsampled(operation).selection(index));
        }
        let tangents = [a, b].map(|t| curve.der(t));
        let normals = tangents.map(|tangent| tangent.normalize());
        let places = [
            (index == 0, edge.front(), -normals[0]),
            (index + 1 == n, edge.back(), normals[1]),
        ];
        let mut ends = [a, b].map(GuideEnd::Joint);
        for (end, (is_end, vertex, outward)) in ends.iter_mut().zip(places) {
            if !open || !is_end {
                continue;
            }
            let furthest = leaving_edges(shell, wire, vertex)
                .map(|leaving| lean(&leaving, vertex, outward, distance, passes_corners))
                .try_fold(0., |furthest, lean| Some(f64::max(furthest, lean?)))
                .ok_or_else(|| unsampled(operation).selection(index))?;
            *end = GuideEnd::Open(2. * furthest + distance / 2.);
        }
        let past = |end: GuideEnd, speed: f64| match end {
            GuideEnd::Open(reach) => reach / speed,
            GuideEnd::Joint(_) => 0.,
        };
        let continued = [0, 1]
            .map(|i| continued_from(&curve, [a, b][i], past(ends[i], tangents[i].magnitude())));
        edges.push(GuideEdge {
            curve,
            continued,
            speeds: tangents.map(|tangent| tangent.magnitude()),
            normals,
            ends,
            beside: [index as isize; 2],
        });
    }
    for k in 0..if open { n - 1 } else { n } {
        let j = (k + 1) % n;
        let [before, after] = [edges[k].normals[1], edges[j].normals[0]];
        if (after - before).magnitude() * distance > tol / 10. {
            let mut error = Diagnostic::new(Code::UnsupportedGeometry, operation, "validate_wire");
            error.message = "The selected wire is not tangent continuous.".into();
            return Err(error);
        }
        let normal = (before + after).normalize();
        edges[k].normals[1] = normal;
        edges[j].normals[0] = normal;
    }
    Ok(ChainGuide {
        edges,
        closed: !open,
    })
}

/// The faces beside an edge of a wire and the edges next to it there.
fn supports(shell: &Shell, edge: &truck_modeling::Edge) -> Option<Supports> {
    let mut sides = [None, None];
    for face in shell {
        let Some(found) = face.edge_iter().find(|e| e.id() == edge.id()) else {
            continue;
        };
        let (before, after) = find_adjacent_edge(face, edge.id())?;
        let (side, leaving) = match found.front() == edge.front() {
            true => (0, [before.inverse(), after]),
            false => (1, [after, before.inverse()]),
        };
        sides[side] = Some((face.oriented_surface(), leaving));
    }
    let [Some((s0, leaving0)), Some((s1, leaving1))] = sides else {
        return None;
    };
    Some(Supports {
        surfaces: [s0, s1],
        leaving: [leaving0, leaving1],
    })
}

/// Edges outside `wire` at `vertex` of the faces beside `wire`.
fn leaving_edges<'a>(
    shell: &'a Shell,
    wire: &'a Wire,
    vertex: &'a truck_modeling::Vertex,
) -> impl Iterator<Item = truck_modeling::Edge> + 'a {
    let selected = |edge: &truck_modeling::Edge| wire.iter().any(|e| e.id() == edge.id());
    shell
        .iter()
        .filter(move |face| face.edge_iter().any(|edge| selected(&edge)))
        .flat_map(|face| face.edge_iter())
        .filter(move |edge| !selected(edge) && (edge.front() == vertex || edge.back() == vertex))
}

/// How far `edge` advances from `vertex` along `outward`, or `both_ways`, before it is well past
/// `distance` from the line in that direction, if it has a point at every sample up to there.
fn lean(
    edge: &truck_modeling::Edge,
    vertex: &truck_modeling::Vertex,
    outward: Vector3,
    distance: f64,
    both_ways: bool,
) -> Option<f64> {
    let curve = edge.oriented_curve();
    let (mut a, mut b) = curve.range_tuple();
    if edge.back() == vertex {
        (a, b) = (b, a);
    }
    let mut furthest = 0_f64;
    for i in 1..=64 {
        let delta = curve.try_subs(a + (b - a) * i as f64 / 64.)? - vertex.point();
        let along = delta.dot(outward);
        furthest = furthest.max(if both_ways { along.abs() } else { along });
        if (delta - outward * along).magnitude() > 1.25 * distance {
            break;
        }
    }
    Some(furthest)
}

/// Whether `reference` runs against the wire, if it lies next to it on one side only.
fn side_of(shell: &Shell, wire: &Wire, reference: truck_modeling::FaceID) -> Option<bool> {
    let face = shell.iter().find(|face| face.id() == reference)?;
    let mut sides = wire.iter().filter_map(|edge| {
        let boundary = face.edge_iter().find(|e| e.id() == edge.id())?;
        Some(boundary.front() != edge.front())
    });
    let side = sides.next()?;
    sides.all(|other| other == side).then_some(side)
}

fn unsampled(operation: &'static str) -> Diagnostic {
    Diagnostic::new(Code::ProjectionFailed, operation, "sample_boundary")
}

fn validate(
    shell: &Shell,
    wire: &Wire,
    tol: f64,
    operation: &'static str,
) -> Result<(), Diagnostic> {
    validate_tolerance(tol, operation)?;
    if !is_supported(shell) {
        let error = Diagnostic::new(Code::InvalidInputTopology, operation, "validate_input");
        return Err(error);
    }
    if wire.is_empty() {
        let error = Diagnostic::new(Code::EmptySelection, operation, "validate_input");
        return Err(error);
    }
    let mut edges = shell.iter().enumerate().flat_map(|(i, face)| {
        let edges = face.edge_iter();
        edges.map(move |edge| (i, edge))
    });
    if let Some((i, _)) = edges.find(|(_, edge)| !modeling::is_sampled(edge, tol)) {
        return Err(unsampled(operation).face(i));
    }
    for (i, edge) in wire.iter().enumerate() {
        // The curves of other edges are unchecked, so nothing may evaluate them.
        if shell.edge_iter().all(|own| own.id() != edge.id()) {
            let error = Diagnostic::new(Code::UnknownEdge, operation, "validate_input");
            return Err(error.selection(i));
        }
        // The division of an almost straight edge skips its middle, which every blend needs.
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        if curve.try_subs((a + b) / 2.).is_none() {
            return Err(unsampled(operation).selection(i));
        }
    }
    modeling::misplaced_hole(shell, operation, tol).map_or(Ok(()), Err)
}

fn is_supported(shell: &Shell) -> bool {
    matches!(
        shell.shell_condition(),
        ShellCondition::Oriented | ShellCondition::Closed
    ) && shell.is_connected()
        && shell.singular_vertices().is_empty()
}

/// Refuses a result with inconsistent or badly trimmed faces, another boundary, or collisions of
/// the new faces and of those that were `continued`.
fn check(
    original: &Shell,
    blended: Shell,
    continued: &[usize],
    tol: f64,
) -> Result<Shell, Diagnostic> {
    let error = |code, stage| Diagnostic::new(code, "blend", stage);
    if !is_supported(&blended)
        || blended.extract_boundaries().len() != original.extract_boundaries().len()
    {
        return Err(error(Code::InvalidOutputTopology, "validate_output"));
    }
    modeling::validate_faces(original, &blended, tol)?;
    let new = blended.iter().skip(original.len());
    let new: Vec<_> = new
        .chain(continued.iter().map(|&i| &blended[i]))
        .cloned()
        .collect();
    match modeling::spline_clearance::faces_interfere(std::slice::from_ref(&blended), &new, tol) {
        Ok(false) => Ok(blended),
        Ok(true) => Err(error(Code::OutsideNeighbour, "validate_clearance")),
        Err(code @ Code::ProjectionFailed) => Err(error(code, "sample_boundary")),
        Err(code) => Err(error(code, "validate_clearance")),
    }
}
