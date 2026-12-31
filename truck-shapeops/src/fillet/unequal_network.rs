//! Junctions between constant-radius fillets with different radii.
//!
//! Each selected edge is rounded once, in an order derived from its junctions:
//!
//! - Three edges at a corner: the pivot is the edge of the opposite sense, or the largest
//!   radius when all senses agree. Its round leaves an arc on the face shared by the other
//!   two edges, which then form one tangent chain through that arc. The radius changes along
//!   the arc only, and only where neither neighbour still needs its own.
//! - Two edges of the same sense: the larger round comes first and trims the smaller one along
//!   the crease between their cylinders. The corner may be acute, obtuse or reflex and the walls
//!   below may lean, as long as the crease can be computed accurately. Nearly parallel edges
//!   cannot.
//! - Two tangent edges of equal radius belong to the same chain.

use super::super::planar::{polygon_area, try_sample_wire, valid_polygon};
use super::*;
use std::result::Result;
use truck_modeling::*;

/// The radius along each edge of a wire, eased between its ends with vanishing slopes so the
/// blend stays tangent to its constant-radius neighbours.
#[derive(Clone, Debug)]
struct EasedRadius(Vec<Ease>);

/// Radii at the ends of an edge and the part of it, as fractions, over which they change.
#[derive(Clone, Copy, Debug)]
struct Ease {
    radii: [f64; 2],
    range: [f64; 2],
    /// Whether an end of the range lies inside the fitted surface, which then also needs a
    /// continuous second derivative there.
    inside: bool,
}

impl Ease {
    fn constant(radius: f64) -> Self {
        Self {
            radii: [radius; 2],
            range: [0., 1.],
            inside: false,
        }
    }

    fn reversed(self) -> Self {
        let ([a, b], [s, t]) = (self.radii, self.range);
        Self {
            radii: [b, a],
            range: [1. - t, 1. - s],
            ..self
        }
    }
}

impl ScalarFunctionD1 for EasedRadius {
    fn der_n(&self, n: usize, t: f64) -> f64 {
        let last = self.0.len();
        let t = t.clamp(0., last as f64);
        let k = (t.floor() as usize).min(last - 1);
        let Ease {
            radii: [a, b],
            range: [start, end],
            inside,
        } = self.0[k];
        let width = end - start;
        let s = (t - k as f64 - start) / width;
        if n > 0 && !(0. ..=1.).contains(&s) {
            return 0.;
        }
        let s = s.clamp(0., 1.);
        let q = 1. - s;
        let share = match (inside, n) {
            (false, 0) => s * s * (3. - 2. * s),
            (false, 1) => 6. * s * q,
            (false, 2) => 6. - 12. * s,
            (false, 3) => -12.,
            (true, 0) => s.powi(3) * (10. - 15. * s + 6. * s * s),
            (true, 1) => 30. * (s * q).powi(2),
            (true, 2) => 60. * s * q * (q - s),
            (true, 3) => 60. * (1. - 6. * s * q),
            (true, 4) => 360. * (s - q),
            (true, 5) => 720.,
            _ => 0.,
        };
        let start = if n == 0 { a } else { 0. };
        start + (b - a) * share / width.powi(n as i32)
    }
}

struct Selected {
    edge: Edge,
    radius: f64,
    faces: [usize; 2],
    convex: bool,
    /// Distance from each supporting face to the round's contact on the other one.
    depth: f64,
}

fn geometry(stage: &'static str) -> Diagnostic {
    Diagnostic::new(Code::UnsupportedGeometry, "fillet_solid_edges", stage)
}

/// Joins two consecutive edges of a chain, through the pivot's arc on `cap` at a corner.
struct Link {
    edges: [usize; 2],
    cap: Option<usize>,
}

fn failed(stage: &'static str) -> Diagnostic {
    Diagnostic::new(Code::BlendConstructionFailed, "fillet_solid_edges", stage)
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
    let (links, mut before, creased) = junctions(shell, &selected, tol)?;
    let mut meets = vec![false; selected.len()];
    before.iter().flatten().for_each(|&k| meets[k] = true);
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
            let radius = selected[k].radius;
            // Later rounds need the exact cylinder, which the general construction may only fit.
            let exact = meets[k]
                .then(|| {
                    let blend = super::super::planar_edge::Blend::Fillet(radius);
                    let shell = super::super::planar_edge::blend(shell, edge.id(), blend, tol);
                    finish(&current, index, shell.ok()?, tol).ok()
                })
                .flatten();
            match exact {
                Some(result) => result,
                None => try_fillet_solid_edges_impl(&current, &[edge.id()], radius, tol, false)?,
            }
        } else {
            let (wire, law) = assemble(shell, &selected, &members, &links)?;
            // The fit bounds position; a finer one keeps corner patches tangent to their rounds.
            let result =
                try_fillet_solid_along_wire(&current, &wire, EasedRadius(law), tol / 100.)?;
            if result.generated_faces.iter().any(folds) {
                return Err(failed("roll_corner"));
            }
            result
        }
        .solid;
    }
    let result = finish(solid, index, current.boundaries()[index].clone(), tol)?;
    if creased {
        let faces = result.generated_faces.iter();
        let crossings: Vec<_> = faces.map(|f| ends_cross(f, tol)).collect();
        let rejected = |code, stage| Err(Diagnostic::new(code, "fillet_solid_edges", stage));
        if crossings.contains(&Some(true)) {
            return rejected(Code::OutsideNeighbour, "separate_ends");
        }
        if crossings.contains(&None) {
            return rejected(Code::ProjectionFailed, "sample_boundary");
        }
    }
    Ok(result)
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
                depth: radius * (1. - n.dot(m)),
            })
        })
        .collect()
}

/// The links between chained edges, the pairs of edges that must be rounded in order, and
/// whether two rounds meet at a crease.
#[allow(clippy::type_complexity)]
fn junctions(
    shell: &Shell,
    selected: &[Selected],
    tol: f64,
) -> Result<(Vec<Link>, Vec<[usize; 2]>, bool), Diagnostic> {
    let mut links = Vec::new();
    let mut before = Vec::new();
    let mut creased = false;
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
                if !matches!(
                    shell[shared].surface().elementary(),
                    Some((Elementary::Plane(_), _))
                ) {
                    return Err(geometry("crease_support"));
                }
                if radius(a) != radius(b)
                    && !super::super::planar_edge::admits_crease(
                        [radius(a), radius(b)],
                        selected[a].depth.min(selected[b].depth),
                        vertex.point(),
                        [away(b), away(a)],
                        tol,
                    )
                {
                    return Err(geometry("crease_accuracy"));
                }
                before.push([a, b]);
                creased = true;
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
    Ok((links, before, creased))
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

/// Orders a chain into one wire, inserting pivot arcs, with the radius along every edge.
fn assemble(
    shell: &Shell,
    selected: &[Selected],
    members: &[usize],
    links: &[&Link],
) -> Result<(Wire, Vec<Ease>), Diagnostic> {
    let broken = || unsupported("assemble_chain");
    let mut pieces = Vec::new();
    for &k in members {
        let edge = residual(shell, &selected[k])?;
        pieces.push((edge, Ease::constant(selected[k].radius)));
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
        let mut ease = Ease {
            radii,
            ..Ease::constant(radii[0])
        };
        if radii[0] != radii[1] {
            use_angle_parameter(&arc);
            let [(a, u), (b, v)] =
                [0, 1].map(|i| hold(shell, &selected[link.edges[i]], cap, &arc, &ends[i]));
            ease.range = [a, 1. - b];
            ease.inside = u || v;
        }
        if !joins(&ends[0], arc.front()) {
            ease = ease.reversed();
        }
        if ease.range[0] >= ease.range[1] {
            return Err(failed("roll_corner"));
        }
        pieces.push((arc, ease));
    }
    let degree = |v: &Vertex| {
        pieces
            .iter()
            .filter(|(e, _)| e.front() == v || e.back() == v)
            .count()
    };
    let flip = |(edge, ease): (Edge, Ease)| (edge.inverse(), ease.reversed());
    let start = pieces
        .iter()
        .position(|(e, _)| degree(e.front()) == 1 || degree(e.back()) == 1)
        .unwrap_or(0);
    let turned = degree(pieces[start].0.front()) != 1 && degree(pieces[start].0.back()) == 1;
    let mut first = pieces.remove(start);
    if turned {
        first = flip(first);
    }
    let mut law = vec![first.1];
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
        law.push(piece.1);
        wire.push_back(piece.0);
    }
    Ok((wire, law))
}

/// Fraction of the pivot's `arc` over which a round keeps its radius after leaving its own
/// `edge`, and whether the fitted blend continues past that part of the arc.
///
/// The ball leaves the wall where its contact crosses the pivot's seam. When the pivot leans,
/// that is not where the arc starts, so one blend stops short and the other continues past its
/// own spine. Both need the requested radius up to the section they share.
fn hold(shell: &Shell, round: &Selected, cap: usize, arc: &Edge, edge: &Edge) -> (f64, bool) {
    let normal = |f: usize| match shell[f].oriented_surface().elementary() {
        Some((Elementary::Plane(plane), forward)) => {
            Some(plane.normal().normalize() * if forward { 1. } else { -1. })
        }
        _ => None,
    };
    let past = || {
        let corner = [arc.front(), arc.back()]
            .into_iter()
            .find(|v| edge.front() == *v || edge.back() == *v)?;
        let wall = round.faces.into_iter().find(|&f| f != cap)?;
        let seam = shell[wall].edge_iter().find(|e| {
            e.id() != edge.id() && e.id() != arc.id() && [e.front(), e.back()].contains(&corner)
        })?;
        let along = seam.back().point() - seam.front().point();
        let sense = if round.convex { 1. } else { -1. };
        let contact = corner.point() - along * (sense * round.depth / along.dot(normal(cap)?));
        let center = contact - normal(wall)? * (sense * round.radius);
        // How far beyond the corner each spine sees the center, as a fraction of its length.
        let [on_arc, on_edge] = [arc, edge].map(|e| {
            let curve = e.oriented_curve();
            let (a, b) = curve.range_tuple();
            let end = if e.front() == corner { a } else { b };
            curve
                .search_nearest_parameter(center, None, 100)
                .map(|t| (t - end) / (a + b - 2. * end))
        });
        Some((on_arc?, -on_edge?))
    };
    past().map_or((0., false), |(on_arc, on_edge)| {
        let hold = on_arc.max(on_edge).max(0.);
        (hold, !(hold - on_arc).so_small() || on_edge < -TOLERANCE)
    })
}

/// Whether the two ends of a round cross. Creases and leaning walls bend the ends, so they can
/// meet between the round's contacts although both contacts keep some length. `None` where a
/// boundary cannot be sampled.
fn ends_cross(face: &Face, tol: f64) -> Option<bool> {
    let Some((
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        },
        _,
    )) = face.surface().elementary()
    else {
        return Some(false);
    };
    let radial = |p: Point3| (p - origin) - axis * (p - origin).dot(axis);
    for wire in face.absolute_boundaries() {
        let points = try_sample_wire(wire, tol)?;
        // A round covers less than half a turn, so it unrolls without a seam.
        let x = points.iter().map(|&p| radial(p)).sum::<Vector3>();
        let y = axis.cross(x);
        let unrolled: Vec<_> = points
            .iter()
            .map(|&p| {
                let angle = radial(p).dot(y).atan2(radial(p).dot(x));
                Point3::new(radius * angle, (p - origin).dot(axis), 0.)
            })
            .collect();
        let normal = Vector3::unit_z() * polygon_area(&unrolled).z.signum();
        if !valid_polygon(&unrolled, normal, tol.min(TOLERANCE)) {
            return Some(true);
        }
    }
    Some(false)
}

/// Whether a rolling blend turns back on itself, where its radius changes faster than the
/// ball advances around a tight arc.
fn folds(face: &Face) -> bool {
    const STATIONS: usize = 64;
    let surface = face.surface();
    let (Some((u0, u1)), Some((v0, v1))) = surface.try_range_tuple() else {
        return false;
    };
    [0., 0.5, 1.].into_iter().any(|u| {
        let normals: Vec<_> = (0..=STATIONS)
            .map(|i| {
                let v = v0 + (v1 - v0) * i as f64 / STATIONS as f64;
                surface.normal(u0 + (u1 - u0) * u, v)
            })
            .collect();
        normals.windows(2).any(|n| n[0].dot(n[1]) <= 0.)
    })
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A quarter round whose straight sides may cross, with one end as an intersection curve on
    /// the end plane and its copy moved by `gap`.
    fn quarter_round(crossed: bool, gap: f64) -> Face {
        let corner = |angle: f64, z: f64| Point3::new(angle.cos(), angle.sin(), z);
        let (low, high) = (0., std::f64::consts::FRAC_PI_2);
        let top = if crossed { [low, high] } else { [high, low] };
        let v = builder::vertices([
            corner(low, 0.),
            corner(high, 0.),
            corner(top[0], 1.),
            corner(top[1], 1.),
        ]);
        let arc = |a: usize, b: usize, z: f64| -> Edge {
            builder::circle_arc(&v[a], &v[b], corner(high / 2., z))
        };
        let plane = |z: f64| {
            let origin = Point3::new(0., 0., z);
            let [x, y] = [Vector3::unit_x(), Vector3::unit_y()].map(|axis| origin + axis);
            Box::new(Plane::new(origin, x, y).into())
        };
        let end = arc(0, 1, 0.);
        let leader = Box::new(end.curve());
        end.set_curve(IntersectionCurve::new(plane(0.), plane(gap), leader).into());
        let wire = Wire::from(vec![
            end,
            builder::line(&v[1], &v[2]),
            arc(2, 3, 1.),
            builder::line(&v[3], &v[0]),
        ]);
        let round: Face = builder::tsweep(&arc(0, 1, 0.), Vector3::unit_z());
        Face::new_unchecked(vec![wire], round.surface())
    }

    #[test]
    fn an_end_without_a_point_is_neither_crossed_nor_clear() {
        assert_eq!(ends_cross(&quarter_round(false, 0.), 0.01), Some(false));
        assert_eq!(ends_cross(&quarter_round(true, 0.), 0.01), Some(true));
        assert_eq!(ends_cross(&quarter_round(false, 1.), 0.01), None);
    }
}
