//! Chains that end at a re-entrant corner of a face beside them.
//!
//! The contact passes such a corner without meeting the edge that leaves the chain there. The face
//! that closes the end continues past the corner instead, and meets the contact and the blend.
use super::along_wire::{self, Extension, TrimmedContact};
use super::*;
use truck_base::diagnostics::Diagnostic;
use truck_modeling::{Curve, Surface};

type Edge = truck_modeling::Edge;
type Face = truck_modeling::Face;
type Shell = truck_modeling::Shell;
type Wire = truck_modeling::Wire;
pub(super) type Trim<'a> = &'a dyn Fn(&mut Curve, &Edge, bool) -> Option<TrimmedContact<Curve>>;

/// Blends `wire` with its end faces continued by `reach`. Returns the faces that were, and nothing
/// if no end needs it.
pub(super) fn blend(
    shell: &Shell,
    wire: &Wire,
    reach: f64,
    build: impl Fn(&Shell, Trim<'_>) -> std::result::Result<Shell, Diagnostic>,
) -> Option<(Shell, Vec<usize>)> {
    let mut wider = shell.clone();
    let mut ends = Vec::new();
    for vertex in [wire.front_vertex()?, wire.back_vertex()?] {
        if let Some(index) = end_face(shell, wire, vertex) {
            wider[index] = continue_face(&shell[index], vertex.point(), reach)?;
            ends.push(index);
        }
    }
    let extensions = std::cell::RefCell::new(Vec::new());
    let trim = |curve: &mut Curve, edge: &Edge, at_start: bool| {
        along_wire::trim_contact_edge::<_, Surface>(curve, edge, at_start).or_else(|| {
            let (extension, vertex) = pass_corner(&wider, &ends, curve, edge, at_start)?;
            let whole = extension.whole.clone();
            extensions.borrow_mut().push(extension);
            Some((Some(whole), vertex))
        })
    };
    let mut blended = build(&wider, &trim).ok()?;
    let extensions = extensions.into_inner();
    let used = |index: &usize| {
        let mut edges = extensions.iter().map(|extension| &extension.whole);
        edges.any(|whole| blended[*index].edge_iter().any(|e| e.id() == whole.id()))
    };
    ends.retain(used);
    along_wire::split_extensions(blended.iter_mut(), extensions)?;
    (!ends.is_empty()).then_some((blended, ends))
}

/// The only face at the end `vertex` of a chain that is not beside the chain.
fn end_face(shell: &Shell, wire: &Wire, vertex: &truck_modeling::Vertex) -> Option<usize> {
    let beside = |face: &Face| {
        let mut edges = face.edge_iter();
        edges.any(|edge| wire.iter().any(|selected| selected.id() == edge.id()))
    };
    let mut ends = shell
        .iter()
        .enumerate()
        .filter(|(_, face)| face.vertex_iter().any(|v| &v == vertex) && !beside(face));
    let (index, _) = ends.next()?;
    ends.next().is_none().then_some(index)
}

fn continue_face(face: &Face, point: Point3, reach: f64) -> Option<Face> {
    let surface = continue_support(&face.surface(), point, reach)?;
    let mut wider = Face::try_new(face.absolute_boundaries().clone(), surface).ok()?;
    if !face.orientation() {
        wider.invert();
    }
    Some(wider)
}

/// `surface`, which passes through `point`, with a domain that goes on for about the length `reach`.
pub(super) fn continue_support(surface: &Surface, point: Point3, reach: f64) -> Option<Surface> {
    let (u, v) = surface.search_parameter(point, None, 100)?;
    let speeds = [surface.uder(u, v), surface.vder(u, v)].map(|der| der.magnitude());
    let (urange, vrange) = surface.try_range_tuple();
    let (Some(urange), Some(vrange)) = (urange, vrange) else {
        return Some(surface.clone());
    };
    let wider = |(a, b): (f64, f64), speed: f64| {
        let step = reach / speed;
        step.is_finite().then_some((a - step, b + step))
    };
    let ranges = [wider(urange, speeds[0])?, wider(vrange, speeds[1])?];
    modeling::spline_clearance::continue_surface(surface, ranges)
}

/// Continues `edge`, which leaves the chain between a face beside it and its end face, past the
/// corner to the contact `curve`. Only a corner that opens towards the contact is passed.
fn pass_corner(
    shell: &Shell,
    ends: &[usize],
    curve: &mut Curve,
    edge: &Edge,
    at_start: bool,
) -> Option<(Extension<Curve>, truck_modeling::Vertex)> {
    let corner = if at_start { edge.back() } else { edge.front() };
    let borders = |face: &&Face| face.edge_iter().any(|e| e.id() == edge.id());
    let end = ends.iter().map(|&i| &shell[i]).find(borders)?;
    let beside = shell.iter().find(|f| borders(f) && f.id() != end.id())?;
    let (before, after) = find_adjacent_edge(beside, edge.id())?;
    let surfaces = [end, beside].map(Face::oriented_surface);
    let uv = surfaces
        .each_ref()
        .map(|surface| surface.search_parameter(corner.point(), None, 100));
    let [uv, uv_beside] = [uv[0]?, uv[1]?];

    let hint = curve.search_nearest_parameter(corner.point(), None, 100)?;
    let (_, t) = algo::surface::search_intersection_parameter(&surfaces[0], uv, curve, hint, 100)?;
    let (a, b) = curve.range_tuple();
    let point = curve.subs(t);
    if !(a..=b).contains(&t) || point.near(&corner.point()) {
        return None;
    }

    // The new edge has to run into the face beside the chain, between its edges at the corner.
    let normal = surfaces[1].normal(uv_beside.0, uv_beside.1);
    let along = surfaces[0].normal(uv.0, uv.1).cross(normal);
    let along = along * along.dot(point - corner.point()).signum();
    let (arriving, leaving) = if at_start {
        (edge, &after)
    } else {
        (&before, edge)
    };
    let [arriving, leaving] = [arriving, leaving].map(Edge::oriented_curve);
    let back = -arriving.der(arriving.range_tuple().1);
    let leaving = leaving.der(leaving.range_tuple().0);
    let turn = |to: Vector3| {
        let angle = f64::atan2(normal.dot(leaving.cross(to)), leaving.dot(to));
        angle.rem_euclid(std::f64::consts::TAU)
    };
    if along.so_small() || turn(along) <= 0. || turn(along) >= turn(back) {
        return None;
    }

    let target = Vertex::new(point);
    let beyond = along_wire::transverse_section(&surfaces[0], &surfaces[1], [corner, &target])?;
    along_wire::trim_contact_parameter(curve, t, at_start)?;
    let whole = edge.oriented_curve();
    let extension = if at_start {
        Extension {
            whole: Edge::new_unchecked(edge.front(), &target, whole),
            pieces: [edge.clone(), beyond],
        }
    } else {
        Extension {
            whole: Edge::new_unchecked(&target, edge.back(), whole),
            pieces: [beyond.inverse(), edge.clone()],
        }
    };
    Some((extension, target))
}
