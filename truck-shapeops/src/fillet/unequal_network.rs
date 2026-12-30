//! Junctions between constant-radius fillets with different radii.
//!
//! Each selected edge is rounded once, in an order derived from its junctions:
//!
//! - Three edges at a corner: the pivot is the edge of the opposite sense, or the largest
//!   radius when all senses agree. Its round leaves an arc on the face shared by the other
//!   two edges, which then form one tangent chain through that arc.
//! - Two edges of the same sense: the larger round comes first and trims the smaller one
//!   along the exact crease between their cylinders.
//! - Two tangent edges of equal radius belong to the same chain.

use super::*;
use std::result::Result;
use truck_modeling::*;

/// Radii at the vertices of a wire, eased between them with vanishing end slopes so the
/// blend stays tangent to its constant-radius neighbours.
#[derive(Clone, Debug)]
struct EasedRadius(Vec<f64>);

impl ScalarFunctionD1 for EasedRadius {
    fn der_n(&self, n: usize, t: f64) -> f64 {
        let last = self.0.len() - 1;
        let t = t.clamp(0., last as f64);
        let k = (t.floor() as usize).min(last - 1);
        let (s, a, b) = (t - k as f64, self.0[k], self.0[k + 1]);
        match n {
            0 => a + (b - a) * s * s * (3. - 2. * s),
            1 => (b - a) * 6. * s * (1. - s),
            2 => (b - a) * (6. - 12. * s),
            3 => (a - b) * 12.,
            _ => 0.,
        }
    }
}

struct Selected {
    edge: Edge,
    radius: f64,
    faces: [usize; 2],
    convex: bool,
}

fn geometry(stage: &'static str) -> Diagnostic {
    Diagnostic::new(Code::UnsupportedGeometry, "fillet_solid_edges", stage)
}

/// Joins two consecutive edges of a chain, through the pivot's arc on `cap` at a corner.
struct Link {
    edges: [usize; 2],
    cap: Option<usize>,
}

fn unsupported(stage: &'static str) -> Diagnostic {
    Diagnostic::new(Code::UnsupportedTopology, "fillet_solid_edges", stage)
}

pub(super) fn fillet(
    solid: &Solid,
    index: usize,
    edges: &[(EdgeID, f64)],
    tol: f64,
) -> Result<BlendResult, Diagnostic> {
    let shell = &solid.boundaries()[index];
    let selected = classify(shell, edges)?;
    let (links, mut before) = junctions(shell, &selected, tol)?;
    let mut chain: Vec<usize> = (0..selected.len()).collect();
    for link in &links {
        let [a, b] = link.edges.map(|k| chain[k]);
        chain
            .iter_mut()
            .filter(|c| **c == b.max(a))
            .for_each(|c| *c = a.min(b));
    }
    before.iter_mut().flatten().for_each(|k| *k = chain[*k]);
    let mut current = solid.clone();
    let mut pending: Vec<usize> = (0..selected.len()).filter(|&k| chain[k] == k).collect();
    while !pending.is_empty() {
        let ready = pending
            .iter()
            .position(|c| !before.iter().any(|[a, b]| b == c && pending.contains(a)))
            .ok_or_else(|| unsupported("order_junctions"))?;
        let id = pending.remove(ready);
        let members: Vec<_> = (0..selected.len()).filter(|&k| chain[k] == id).collect();
        let links: Vec<_> = links.iter().filter(|l| chain[l.edges[0]] == id).collect();
        let shell = &current.boundaries()[index];
        current = if let [k] = members[..] {
            let edge = residual(shell, &selected[k])?;
            try_fillet_solid_edges_impl(&current, &[edge.id()], selected[k].radius, tol, false)?
        } else {
            let (wire, radii) = assemble(shell, &selected, &members, &links)?;
            // The fit bounds position; a finer one keeps corner patches tangent to their rounds.
            try_fillet_solid_along_wire(&current, &wire, EasedRadius(radii), tol / 100.)?
        }
        .solid;
    }
    finish(solid, index, current.boundaries()[index].clone(), tol)
}

fn classify(shell: &Shell, edges: &[(EdgeID, f64)]) -> Result<Vec<Selected>, Diagnostic> {
    let mut radii: HashMap<_, _> = edges.iter().copied().collect();
    shell
        .edge_iter()
        .filter_map(|edge| radii.remove(&edge.id()).map(|r| (edge, r)))
        .map(|(edge, radius)| {
            let geometry = || geometry("classify_edge");
            let curve = edge.oriented_curve();
            let (a, b) = curve.range_tuple();
            let t = (a + b) / 2.;
            let mut faces = [None; 2];
            for (f, face) in shell.iter().enumerate() {
                for other in face.edge_iter().filter(|e| e.id() == edge.id()) {
                    let side = usize::from(other.orientation() != edge.orientation());
                    let surface = face.oriented_surface();
                    let (u, v) = surface
                        .search_parameter(curve.subs(t), None, 100)
                        .ok_or_else(geometry)?;
                    if faces[side]
                        .replace((f, surface.normal(u, v).normalize()))
                        .is_some()
                    {
                        return Err(geometry());
                    }
                }
            }
            let [(a, n), (b, m)] = match faces {
                [Some(a), Some(b)] => [a, b],
                _ => return Err(geometry()),
            };
            let turn = n.cross(m).dot(curve.der(t).normalize());
            if !turn.is_finite() || turn.abs() <= TOLERANCE {
                return Err(geometry());
            }
            Ok(Selected {
                edge,
                radius,
                faces: [a, b],
                convex: turn > 0.,
            })
        })
        .collect()
}

/// The links between chained edges, and the pairs of edges that must be rounded in order.
#[allow(clippy::type_complexity)]
fn junctions(
    shell: &Shell,
    selected: &[Selected],
    tol: f64,
) -> Result<(Vec<Link>, Vec<[usize; 2]>), Diagnostic> {
    let mut links = Vec::new();
    let mut before = Vec::new();
    let mut seen = HashSet::default();
    for vertex in selected
        .iter()
        .flat_map(|s| [s.edge.front(), s.edge.back()])
    {
        if !seen.insert(vertex.id()) {
            continue;
        }
        let touches = |e: &Edge| e.front() == vertex || e.back() == vertex;
        let chosen: Vec<_> = (0..selected.len())
            .filter(|&k| touches(&selected[k].edge))
            .collect();
        let valence = shell
            .edge_iter()
            .filter(touches)
            .map(|e| e.id())
            .collect::<HashSet<_>>()
            .len();
        let away = |k: usize| {
            let curve = selected[k].edge.oriented_curve();
            let (a, b) = curve.range_tuple();
            if selected[k].edge.front() == vertex {
                curve.der(a).normalize()
            } else {
                -curve.der(b).normalize()
            }
        };
        let radius = |k: usize| selected[k].radius;
        match chosen[..] {
            [_] => {}
            [a, b] if away(a).near(&-away(b)) => {
                if radius(a) != radius(b) {
                    return Err(unsupported("tangent_radii"));
                }
                links.push(Link {
                    edges: [a, b],
                    cap: None,
                });
            }
            [a, b] if valence == 3 && selected[a].convex == selected[b].convex => {
                let [a, b] = if radius(a) >= radius(b) {
                    [a, b]
                } else {
                    [b, a]
                };
                let shared = selected[a]
                    .faces
                    .into_iter()
                    .find(|f| selected[b].faces.contains(f))
                    .ok_or_else(|| unsupported("classify_junction"))?;
                let Some((Elementary::Plane(plane), _)) = shell[shared].surface().elementary()
                else {
                    return Err(geometry("crease_support"));
                };
                if radius(a) != radius(b)
                    && !super::super::planar_edge::admits_crease(
                        [radius(a), radius(b)],
                        vertex.point(),
                        [away(b), away(a)],
                        plane.normal(),
                        tol,
                    )
                {
                    return Err(geometry("crease_accuracy"));
                }
                before.push([a, b]);
            }
            [a, b, c] if valence == 3 => {
                let odd = [[a, b, c], [b, c, a], [c, a, b]]
                    .into_iter()
                    .find(|&[p, q, r]| {
                        selected[q].convex == selected[r].convex
                            && (selected[p].convex != selected[q].convex
                                || radius(p) > radius(q).max(radius(r)))
                    });
                let [pivot, q, r] = odd.ok_or_else(|| unsupported("select_pivot"))?;
                let cap = selected[q]
                    .faces
                    .into_iter()
                    .find(|f| selected[r].faces.contains(f))
                    .ok_or_else(|| unsupported("select_pivot"))?;
                links.push(Link {
                    edges: [q, r],
                    cap: Some(cap),
                });
                before.extend([[pivot, q], [pivot, r]]);
            }
            _ => return Err(unsupported("classify_junction")),
        }
    }
    Ok((links, before))
}

/// What earlier rounds left of a selected edge, still shared by the same two face slots.
fn residual(shell: &Shell, selected: &Selected) -> Result<Edge, Diagnostic> {
    let [a, b] = selected.faces;
    let curve = selected.edge.oriented_curve();
    let mut candidates = shell[a].edge_iter().filter(|edge| {
        let piece = edge.oriented_curve();
        let (t0, t1) = piece.range_tuple();
        let middle = piece.subs((t0 + t1) / 2.);
        shell[b].edge_iter().any(|other| other.id() == edge.id())
            && curve
                .search_nearest_parameter(middle, None, 100)
                .is_some_and(|t| curve.subs(t).near(&middle))
    });
    match (candidates.next(), candidates.next()) {
        (Some(edge), None) => Ok(edge),
        _ => Err(Diagnostic::new(
            Code::OutsideNeighbour,
            "fillet_solid_edges",
            "locate_remaining_edge",
        )),
    }
}

/// Orders a chain into one wire, inserting pivot arcs, with the radius at every wire vertex.
fn assemble(
    shell: &Shell,
    selected: &[Selected],
    members: &[usize],
    links: &[&Link],
) -> Result<(Wire, Vec<f64>), Diagnostic> {
    let broken = || unsupported("assemble_chain");
    let mut pieces = Vec::new();
    for &k in members {
        pieces.push((residual(shell, &selected[k])?, [selected[k].radius; 2]));
    }
    for link in links {
        let Some(cap) = link.cap else { continue };
        let ends = link.edges.map(|k| {
            let i = members.iter().position(|&m| m == k).unwrap();
            pieces[i].0.clone()
        });
        let joins = |e: &Edge, v: &Vertex| e.front() == v || e.back() == v;
        let mut arcs = shell[cap].edge_iter().filter(|arc| {
            !ends.contains(arc)
                && !ends.iter().any(|e| e.id() == arc.id())
                && ((joins(&ends[0], arc.front()) && joins(&ends[1], arc.back()))
                    || (joins(&ends[0], arc.back()) && joins(&ends[1], arc.front())))
        });
        let (Some(arc), None) = (arcs.next(), arcs.next()) else {
            return Err(broken());
        };
        let radii = link.edges.map(|k| selected[k].radius);
        if radii[0] != radii[1] {
            use_angle_parameter(&arc);
        }
        let forward = joins(&ends[0], arc.front());
        pieces.push((arc, if forward { radii } else { [radii[1], radii[0]] }));
    }
    let degree = |v: &Vertex| {
        pieces
            .iter()
            .filter(|(e, _)| e.front() == v || e.back() == v)
            .count()
    };
    let flip = |(edge, [a, b]): (Edge, [f64; 2])| (edge.inverse(), [b, a]);
    let start = pieces
        .iter()
        .position(|(e, _)| degree(e.front()) == 1 || degree(e.back()) == 1)
        .unwrap_or(0);
    let turned = degree(pieces[start].0.front()) != 1 && degree(pieces[start].0.back()) == 1;
    let mut first = pieces.remove(start);
    if turned {
        first = flip(first);
    }
    let mut radii = first.1.to_vec();
    let mut wire = Wire::from(vec![first.0]);
    while !pieces.is_empty() {
        let last = wire.back_vertex().ok_or_else(broken)?;
        let i = pieces
            .iter()
            .position(|(e, _)| e.front() == last || e.back() == last)
            .ok_or_else(broken)?;
        let mut piece = pieces.remove(i);
        if piece.0.front() != last {
            piece = flip(piece);
        }
        radii.push(piece.1[1]);
        wire.push_back(piece.0);
    }
    Ok((wire, radii))
}

/// Eases the radius by angle where the pivot's section is a circle, whatever its original
/// parameter. The arc belongs to an intermediate solid, never to the input.
fn use_angle_parameter(arc: &Edge) {
    let curve = arc.curve();
    let (a, b) = curve.range_tuple();
    let middle = curve.subs((a + b) / 2.);
    let circle: Edge = builder::circle_arc(arc.absolute_front(), arc.absolute_back(), middle);
    let circle = circle.curve();
    let near = (1..8).all(|i| {
        let point = curve.subs(a + (b - a) * i as f64 / 8.);
        circle
            .search_nearest_parameter(point, None, 100)
            .is_some_and(|t| circle.subs(t).near(&point))
    });
    if near {
        arc.set_curve(circle);
    }
}
