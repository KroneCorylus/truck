//! Chamfers that meet at sharp corners of spline-supported faces.
//!
//! Every bevel is ruled between two contacts, continued past both ends of its edge on the
//! original supports. Where two selected edges meet, their contacts cross on the common face
//! and the deeper bevel wraps across the other wall to the unselected edge. A selected edge
//! without a selected neighbour ends on the third face of its vertex.
use super::super::{along_wire, chamfer, continued_support::unwrap_parameters, planar};
use super::Sourced;
use chamfer::{ContactExtent, DistanceMode, Joints};
use planar::Neighborhood;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_base::newton::{self, CalcOutput};
use truck_meshalgo::prelude::*;
use truck_modeling::*;

struct Bevel {
    /// Contacts on the faces using the edge forward and backward, both along the edge.
    contacts: [Curve; 2],
    surface: Surface,
    /// Ruling parameter of each contact.
    ruling: [f64; 2],
    /// Retained parameter and vertex of each contact at the front and back of the edge.
    trims: [[Option<(f64, Vertex)>; 2]; 2],
    /// Boundary from the forward contact to the backward contact at each end.
    ends: [Vec<Edge>; 2],
}

impl Bevel {
    /// The bevel's own parameters at contact parameter `t`: ruling normalizes the knot range.
    fn chart(&self, side: usize, t: f64) -> Option<(f64, f64)> {
        let (a, b) = self.contacts[side].range_tuple();
        let (lo, hi) = self.surface.try_range_tuple().0?;
        Some((lo + (hi - lo) * (t - a) / (b - a), self.ruling[side]))
    }
}

fn error(code: Code, stage: &'static str) -> Diagnostic {
    Diagnostic::new(code, "chamfer_solid_edges", stage)
}

/// Returns `None` outside this family: selected edges with a spline support whose vertices are
/// convex, trivalent and carry one or two selected edges, at least one of them two.
pub(super) fn construct(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    distances: &HashMap<EdgeID, [f64; 2]>,
    data: &Neighborhood,
    tol: f64,
) -> Option<Result<Sourced, Diagnostic>> {
    admits(shell, selected, data, true).then(|| build(shell, selected, distances, data, tol))
}

/// The same family without a corner: no two selected edges share a vertex.
pub(super) fn construct_separate(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    distances: &HashMap<EdgeID, [f64; 2]>,
    data: &Neighborhood,
    tol: f64,
) -> Option<Result<Sourced, Diagnostic>> {
    admits(shell, selected, data, false).then(|| build(shell, selected, distances, data, tol))
}

/// Largest turn of a tangent or normal, in radians, that is not a crease. The exact contacts of
/// a chamfer turn this little where its curved supports change span.
const TURN: f64 = 1e-3;

/// Whether the knots keep the geometry connected and `direction`, given just before and after
/// each knot of full multiplicity, does not turn there.
fn smooth(knots: &KnotVec, degree: usize, direction: impl Fn(f64) -> Vector3) -> bool {
    let (knots, multiplicity) = knots.to_single_multi();
    let n = knots.len();
    let step = 1e-9 * (knots[n - 1] - knots[0]);
    n >= 2
        && multiplicity[0] == degree + 1
        && multiplicity[n - 1] == degree + 1
        && (1..n - 1).all(|i| {
            let straight = || {
                let [before, after] = [-step, step].map(|step| direction(knots[i] + step));
                before.cross(after).magnitude() <= TURN && before.dot(after) > 0.
            };
            multiplicity[i] < degree || multiplicity[i] == degree && straight()
        })
}

fn smooth_curve(curve: &Curve) -> bool {
    let tangent = |t: f64| curve.der(t).normalize();
    match curve {
        Curve::BSplineCurve(c) => smooth(c.knot_vec(), c.degree(), tangent),
        Curve::NurbsCurve(c) => smooth(c.knot_vec(), c.degree(), tangent),
        _ => true,
    }
}

fn smooth_support(surface: &Surface) -> bool {
    let across = |u: (&KnotVec, usize), v: (&KnotVec, usize)| {
        (0..=8).map(|i| i as f64 / 8.).all(|w| {
            let at = |knots: &KnotVec| knots[0] + (knots[knots.len() - 1] - knots[0]) * w;
            let (u0, v0) = (at(u.0), at(v.0));
            smooth(u.0, u.1, |u| surface.normal(u, v0))
                && smooth(v.0, v.1, |v| surface.normal(u0, v))
        })
    };
    match surface {
        Surface::Plane(_) => true,
        Surface::BSplineSurface(s) => {
            across((s.uknot_vec(), s.udegree()), (s.vknot_vec(), s.vdegree()))
        }
        Surface::NurbsSurface(s) => {
            across((s.uknot_vec(), s.udegree()), (s.vknot_vec(), s.vdegree()))
        }
        Surface::Extruded(s) => smooth_curve(s.entity_curve()),
        _ => false,
    }
}

/// Interior knots where a spline of this degree has at most `order` continuous derivatives.
fn joints((knots, degree): (&KnotVec, usize), order: usize) -> Vec<f64> {
    let (knots, multiplicity) = knots.to_single_multi();
    (1..knots.len().saturating_sub(1))
        .filter(|&i| multiplicity[i] + order >= degree)
        .map(|i| knots[i])
        .collect()
}

fn curve_spline(curve: &Curve) -> Option<(&KnotVec, usize)> {
    match curve {
        Curve::BSplineCurve(c) => Some((c.knot_vec(), c.degree())),
        Curve::NurbsCurve(c) => Some((c.knot_vec(), c.degree())),
        Curve::PCurve(c) => Some((c.curve().knot_vec(), c.curve().degree())),
        _ => None,
    }
}

fn curve_joints(curve: &Curve, order: usize) -> Vec<f64> {
    curve_spline(curve).map_or_else(Vec::new, |spline| joints(spline, order))
}

fn surface_joints(surface: &Surface, order: usize) -> [Vec<f64>; 2] {
    let both = |u, v| [joints(u, order), joints(v, order)];
    match surface {
        Surface::BSplineSurface(s) => {
            both((s.uknot_vec(), s.udegree()), (s.vknot_vec(), s.vdegree()))
        }
        Surface::NurbsSurface(s) => {
            both((s.uknot_vec(), s.udegree()), (s.vknot_vec(), s.vdegree()))
        }
        Surface::Extruded(s) => [curve_joints(s.entity_curve(), order), Vec::new()],
        _ => Default::default(),
    }
}

/// The edge along a contact. Where the support is smooth but its parameters change pace, a curve
/// in those parameters has no reliable derivative, so the fitted rail takes its place.
fn contact_curve(
    contact: &PCurve<BSplineCurve<Point2>, Surface>,
    rail: &BSplineCurve<Point3>,
) -> Curve {
    let points = contact.curve().control_points();
    let jumps = surface_joints(contact.surface(), 0);
    let crossed = (0..2).any(|i| {
        jumps[i]
            .iter()
            .any(|&jump| points.iter().any(|p| p[i] < jump) && points.iter().any(|p| p[i] > jump))
    });
    if crossed {
        rail.clone().into()
    } else {
        contact.to_same_geometry()
    }
}

fn admits(shell: &Shell, selected: &HashSet<EdgeID>, data: &Neighborhood, corners: bool) -> bool {
    let is_selected = |k: usize| selected.contains(&data.original_edges[k].id());
    let mut faces = HashSet::default();
    let mut corner = false;
    for incident in &data.incident {
        let count = incident.iter().filter(|&&k| is_selected(k)).count();
        if count == 0 {
            continue;
        }
        if incident.len() != 3 || count == 3 {
            return false;
        }
        corner |= count == 2;
        faces.extend(incident.iter().flat_map(|&k| data.sides[k]));
    }
    let spline_support = (0..data.sides.len())
        .filter(|&k| is_selected(k))
        .flat_map(|k| data.sides[k])
        .any(|f| shell[f].oriented_surface().elementary().is_none());
    if corner != corners
        || !spline_support
        || faces.iter().any(|&f| !smooth_support(&shell[f].surface()))
    {
        return false;
    }
    let convex = |k: usize, t: f64| {
        let curve = data.original_edges[k].curve();
        let point = curve.subs(t);
        let [n, m] = data.sides[k].map(|f| {
            let surface = shell[f].oriented_surface();
            let (u, v) = surface.search_parameter(point, None, 100)?;
            Some(surface.normal(u, v))
        });
        let (Some(n), Some(m)) = (n, m) else {
            return false;
        };
        n.cross(m).dot(curve.der(t).normalize()) > TOLERANCE
    };
    data.original_edges.iter().enumerate().all(|(k, edge)| {
        let (a, b) = edge.curve().range_tuple();
        if is_selected(k) {
            return smooth_curve(&edge.curve())
                && (0..=8).all(|i| convex(k, a + (b - a) * i as f64 / 8.));
        }
        [(edge.front(), a), (edge.back(), b)]
            .into_iter()
            .all(|(vertex, t)| {
                let v = data.vertices.iter().position(|v| v == vertex).unwrap();
                !data.incident[v].iter().any(|&j| is_selected(j)) || convex(k, t)
            })
    })
}

fn bevel(
    guide: &Curve,
    supports: [Surface; 2],
    distances: (f64, f64),
    reach: [f64; 2],
    tol: f64,
) -> Result<Bevel, Diagnostic> {
    let failed = |stage| error(Code::BlendConstructionFailed, stage);
    let knots = curve_spline(guide).map_or_else(Vec::new, |(knots, _)| knots.to_single_multi().0);
    let joints = Joints {
        edge: curve_joints(guide, 1),
        supports: supports
            .each_ref()
            .map(|surface| surface_joints(surface, 1)),
    };
    let supports = supports.each_ref();
    let mode = DistanceMode::TangentProjection;
    let fit = |joints| {
        let extent = ContactExtent::Corners {
            knots: &knots,
            joints,
            reach,
        };
        let (params, pcurves, rails) =
            chamfer::fit_contact_curves(guide, supports, distances, tol, extent, mode)
                .ok_or_else(|| failed("find_contact"))?;
        let contacts = [0, 1].map(|side| contact_curve(&pcurves[side], &rails[side]));
        let fitted = (params.as_slice(), &contacts, &rails);
        match chamfer::contacts_match(guide, supports, distances, tol, extent, mode, fitted) {
            Some(true) => Ok((contacts, rails)),
            _ => Err(failed("validate_contact")),
        }
    };
    // An exact contact turns slightly at the joints. One smooth curve rounds that off, which lets
    // later chamfers run across, but on a large part it cannot stay close enough to the contact.
    let (contacts, rails) = fit(None).or_else(|_| fit(Some(&joints)))?;
    let (surface, (r0, r1)) =
        chamfer::ruled_bevel(guide, supports, rails).ok_or_else(|| failed("construct_blend"))?;
    Ok(Bevel {
        contacts,
        surface: surface.into(),
        ruling: [r0, r1],
        trims: Default::default(),
        ends: Default::default(),
    })
}

/// Distances on the faces using edge `k` forward and backward.
fn setbacks(data: &Neighborhood, distances: &HashMap<EdgeID, [f64; 2]>, k: usize) -> [f64; 2] {
    let mut d = distances[&data.original_edges[k].id()];
    if data.sides[k][0] > data.sides[k][1] {
        d.reverse();
    }
    d
}

/// How far the contacts of bevel `k` continue past `vertex`. To first order every boundary of
/// the bevel there is a combination of steps along the other two edges, each no longer than
/// the largest contact on it. A spline support may fold beyond that, so go little further.
fn reach(
    data: &Neighborhood,
    distances: &HashMap<EdgeID, [f64; 2]>,
    k: usize,
    vertex: &Vertex,
) -> f64 {
    let away = |k: usize| {
        let edge = &data.original_edges[k];
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        if edge.front() == vertex {
            curve.der(a).normalize()
        } else {
            -curve.der(b).normalize()
        }
    };
    let v = data.vertices.iter().position(|v| v == vertex).unwrap();
    let axis = away(k);
    let margin = 0.25 * setbacks(data, distances, k).into_iter().fold(0., f64::max);
    let steps: f64 = data.incident[v]
        .iter()
        .filter(|&&j| j != k)
        .map(|&j| {
            let direction = away(j);
            let contact = data.incident[v]
                .iter()
                .filter(|&&i| i != j && distances.contains_key(&data.original_edges[i].id()))
                .map(|&i| {
                    let d = setbacks(data, distances, i);
                    let shared = data.sides[j].contains(&data.sides[i][1]);
                    d[usize::from(shared)] / direction.cross(away(i)).magnitude()
                })
                .fold(0., f64::max);
            contact * (-direction.dot(axis)).max(0.)
        })
        .sum();
    margin + 1.5 * steps
}

fn meet(a: &Curve, t: f64, b: &Curve, s: f64) -> Option<(f64, f64, Point3)> {
    let (t, s) = along_wire::intersect_samples(
        a.range_tuple(),
        b.range_tuple(),
        (t, s),
        |t| a.try_subs(t),
        |s| b.try_subs(s),
        |t| Some(a.der(t)),
        |s| Some(b.der(s)),
    )?;
    Some((t, s, a.subs(t)))
}

/// Intersects a curve with a surface near the given parameters.
fn pierce(curve: &Curve, t: f64, surface: &Surface, (u, v): (f64, f64)) -> Option<f64> {
    let Vector3 { x: t, y: u, z: v } = newton::solve(
        |Vector3 { x: t, y: u, z: v }| CalcOutput {
            value: curve.subs(t) - surface.subs(u, v),
            derivation: Matrix3::from_cols(curve.der(t), -surface.uder(u, v), -surface.vder(u, v)),
        },
        Vector3::new(t, u, v),
        100,
    )
    .ok()?;
    let (a, b) = curve.range_tuple();
    let within = |x: f64, range: Option<(f64, f64)>| {
        range.is_none_or(|(lo, hi)| lo - TOLERANCE <= x && x <= hi + TOLERANCE)
    };
    let (us, vs) = surface.try_range_tuple();
    (a <= t && t <= b && within(u, us) && within(v, vs)).then_some(t)
}

/// The transverse intersection of two surfaces from `a` to `b`, monotone along their chord.
fn section(
    surfaces: [&Surface; 2],
    start: [(f64, f64); 2],
    [a, b]: [Point3; 2],
    step: f64,
) -> Option<Curve> {
    let chord = IntersectionCurve::new(surfaces[0], surfaces[1], Line(a, b));
    let direction = (b - a).normalize();
    let mut count = 5;
    while count <= 257 {
        let mut hints = start;
        let samples = (0..2 * count - 1)
            .map(|i| {
                let t = i as f64 / (2 * count - 2) as f64;
                let (point, p, q) =
                    chord.search_triple_with_hints(t, Some(hints[0]), Some(hints[1]), 100)?;
                hints = [p.into(), q.into()];
                let tangent = surfaces[0]
                    .normal(p.x, p.y)
                    .cross(surfaces[1].normal(q.x, q.y));
                (tangent.dot(direction).abs() > TOLERANCE).then_some((t, point))
            })
            .collect::<Option<Vec<_>>>()?;
        if !samples[0].1.near(&a) || !samples[2 * count - 2].1.near(&b) {
            return None;
        }
        let (params, points): (Vec<_>, Vec<_>) = samples.iter().step_by(2).copied().unzip();
        let leader = chamfer::interpolate(3, &params, points.into_iter())?;
        // STEP export substitutes a guide that agrees this closely with both supports.
        if samples
            .iter()
            .all(|&(t, p)| leader.subs(t).distance(p) <= TOLERANCE * 0.01)
        {
            let curve = IntersectionCurve::new(surfaces[0].clone(), surfaces[1].clone(), leader);
            // On a very thin bevel the curve cannot always find its own points again.
            curve.try_parameter_division((0., 1.), step)?;
            return Some(curve.into());
        }
        count = 2 * count - 1;
    }
    None
}

fn trimmed(curve: &Curve, lo: f64, hi: f64) -> Option<Curve> {
    let (a, b) = curve.range_tuple();
    // A cut this close to a knot would leave a span too short to evaluate.
    let knots = curve_spline(curve).map_or_else(Vec::new, |(knots, _)| knots.to_single_multi().0);
    let [lo, hi] = [lo, hi].map(|t| {
        let point = curve.subs(t);
        let same = |knot: &&f64| curve.subs(**knot).distance(point) <= 0.1 * TOLERANCE;
        knots.iter().find(same).copied().unwrap_or(t)
    });
    if !(a <= lo && lo < hi && hi <= b) {
        return None;
    }
    let mut curve = curve.clone();
    if hi < b {
        curve.cut(hi);
    }
    if lo <= a {
        return Some(curve);
    }
    // A cut line runs over 0..1 again.
    let (start, end) = curve.range_tuple();
    let lo = if (start, end) == (a, hi) {
        lo
    } else {
        start + (end - start) * (lo - a) / (hi - a)
    };
    Some(curve.cut(lo))
}

fn build(
    shell: &Shell,
    selected: &HashSet<EdgeID>,
    distances: &HashMap<EdgeID, [f64; 2]>,
    data: &Neighborhood,
    tol: f64,
) -> Result<Sourced, Diagnostic> {
    let edges = &data.original_edges;
    let outside = |stage| error(Code::OutsideNeighbour, stage);
    // Sampling only validates the trims; none of these points become geometry.
    let step = distances
        .values()
        .flatten()
        .fold(tol, |step, d| step.min(d * 0.01));
    let mut bevels: Vec<Option<Bevel>> = Vec::new();
    for (k, edge) in edges.iter().enumerate() {
        bevels.push(if selected.contains(&edge.id()) {
            let d = setbacks(data, distances, k);
            let supports = data.sides[k].map(|f| shell[f].oriented_surface());
            let reach = [edge.front(), edge.back()].map(|v| reach(data, distances, k, v));
            Some(bevel(&edge.curve(), supports, (d[0], d[1]), reach, tol)?)
        } else {
            None
        });
    }
    let mut cuts: Vec<[Option<(f64, Vertex)>; 2]> = vec![Default::default(); edges.len()];
    let mut connectors: HashMap<(VertexID, VertexID), Edge> = HashMap::default();
    for (vertex, incident) in data.vertices.iter().zip(&data.incident) {
        let end = |k: usize| usize::from(edges[k].front() != vertex);
        let end_parameter = |k: usize| {
            let (a, b) = edges[k].curve().range_tuple();
            [a, b][end(k)]
        };
        let side = |k: usize, f: usize| usize::from(data.sides[k][0] != f);
        let chosen: Vec<_> = incident
            .iter()
            .copied()
            .filter(|&k| bevels[k].is_some())
            .collect();
        let failed = || outside("trim_corner");
        // Where the contact of bevel `k` on face `f` leaves that face across the edge `e`.
        let root = |k: usize, f: usize, e: usize| {
            meet(
                &bevels[k].as_ref()?.contacts[side(k, f)],
                end_parameter(k),
                &edges[e].curve(),
                end_parameter(e),
            )
        };
        if let [k] = chosen[..] {
            let mut roots = Vec::new();
            for f in data.sides[k] {
                let e = *incident
                    .iter()
                    .find(|&&e| e != k && data.sides[e].contains(&f))
                    .unwrap();
                let (t, s, point) = root(k, f, e).ok_or_else(failed)?;
                roots.push((e, t, s, Vertex::new(point)));
            }
            let e = roots[0].0;
            let terminal = data.sides[e][1 - side(e, data.sides[k][0])];
            let surface = shell[terminal].oriented_surface();
            let bevel = bevels[k].as_mut().unwrap();
            let [a, b] = [0, 1].map(|i| roots[i].3.clone());
            let hint = surface
                .search_parameter(a.point(), None, 100)
                .ok_or_else(failed)?;
            let curve = section(
                [&bevel.surface, &surface],
                [bevel.chart(0, roots[0].1).ok_or_else(failed)?, hint],
                [a.point(), b.point()],
                step,
            )
            .ok_or_else(failed)?;
            let edge = Edge::new(&a, &b, curve);
            for (i, (e, t, s, vertex)) in roots.into_iter().enumerate() {
                bevel.trims[i][end(k)] = Some((t, vertex.clone()));
                cuts[e][end(e)] = Some((s, vertex));
            }
            bevel.ends[end(k)] = vec![edge.clone()];
            connectors.insert((a.id(), b.id()), edge);
            continue;
        }
        let [a, b] = chosen[..] else {
            continue;
        };
        let e = *incident.iter().find(|k| !chosen.contains(k)).unwrap();
        let common = *data.sides[a]
            .iter()
            .find(|f| data.sides[b].contains(f))
            .unwrap();
        let wall = |k: usize| data.sides[k][1 - side(k, common)];
        let root_a = root(a, wall(a), e).ok_or_else(failed)?;
        let root_b = root(b, wall(b), e).ok_or_else(failed)?;
        let depth = |s: f64| (s - end_parameter(e)).abs();
        let (deep, shallow, (t_root, s, root), t_shallow) = if depth(root_a.1) >= depth(root_b.1) {
            (a, b, root_a, root_b.0)
        } else {
            (b, a, root_b, root_a.0)
        };
        let [first, second] = [deep, shallow].map(|k| bevels[k].as_ref().unwrap());
        let [first_cap, second_cap] = [deep, shallow].map(|k| side(k, common));
        let (t_first, t_second, tip) = meet(
            &first.contacts[first_cap],
            end_parameter(deep),
            &second.contacts[second_cap],
            end_parameter(shallow),
        )
        .ok_or_else(failed)?;
        // The deeper bevel continues over the shallower wall until it meets that contact.
        let at_root = first.chart(1 - first_cap, t_root).ok_or_else(failed)?;
        let wall_contact = &second.contacts[1 - second_cap];
        let t_joint =
            pierce(wall_contact, t_shallow, &first.surface, at_root).ok_or_else(failed)?;
        let joint = wall_contact.subs(t_joint);
        let [tip, root] = [tip, root].map(Vertex::new);
        let wraps = !joint.near(&root.point());
        let joint = if wraps {
            Vertex::new(joint)
        } else {
            root.clone()
        };
        let miter = section(
            [&first.surface, &second.surface],
            [
                first.chart(first_cap, t_first).ok_or_else(failed)?,
                second.chart(second_cap, t_second).ok_or_else(failed)?,
            ],
            [tip.point(), joint.point()],
            step,
        )
        .ok_or_else(failed)?;
        let mut path = vec![Edge::new(&tip, &joint, miter)];
        if wraps {
            let surface = shell[wall(shallow)].oriented_surface();
            let hint = surface
                .search_parameter(root.point(), None, 100)
                .ok_or_else(failed)?;
            let curve = section(
                [&first.surface, &surface],
                [at_root, hint],
                [root.point(), joint.point()],
                step,
            )
            .ok_or_else(failed)?;
            let edge = Edge::new(&root, &joint, curve);
            connectors.insert((root.id(), joint.id()), edge.clone());
            path.push(edge.inverse());
        }
        cuts[e][end(e)] = Some((s, root.clone()));
        for (k, cap, path, on_cap, on_wall) in [
            (deep, first_cap, path.clone(), t_first, (t_root, root)),
            (
                shallow,
                second_cap,
                vec![path[0].clone()],
                t_second,
                (t_joint, joint),
            ),
        ] {
            let bevel = bevels[k].as_mut().unwrap();
            bevel.trims[cap][end(k)] = Some((on_cap, tip.clone()));
            bevel.trims[1 - cap][end(k)] = Some(on_wall);
            bevel.ends[end(k)] = if cap == 0 {
                path
            } else {
                path.iter().rev().map(Edge::inverse).collect()
            };
        }
    }
    let connector = |a: &Vertex, b: &Vertex| {
        connectors
            .get(&(a.id(), b.id()))
            .cloned()
            .or_else(|| connectors.get(&(b.id(), a.id())).map(|edge| edge.inverse()))
    };
    // Trimmed copies along each original edge: both contacts of a bevel, or the kept piece.
    let mut pieces: Vec<Vec<Edge>> = Vec::new();
    for (k, edge) in edges.iter().enumerate() {
        let piece = |curve: &Curve, ends: &[Option<(f64, Vertex)>; 2]| {
            let (a, b) = curve.range_tuple();
            let [front, back] = [(a, edge.front(), 0), (b, edge.back(), 1)].map(|(t, v, i)| {
                ends[i]
                    .as_ref()
                    .map_or((t, v.clone()), |(t, v)| (*t, v.clone()))
            });
            trimmed(curve, front.0, back.0)
                .map(|curve| Edge::new(&front.1, &back.1, curve))
                .ok_or_else(|| outside("trim_edges"))
        };
        pieces.push(match &bevels[k] {
            Some(bevel) => (0..2)
                .map(|i| piece(&bevel.contacts[i], &bevel.trims[i]))
                .collect::<Result<_, _>>()?,
            None if cuts[k].iter().all(Option::is_none) => vec![edge.clone()],
            None => vec![piece(&edge.curve(), &cuts[k])?],
        });
    }
    let invalid = |f: usize| outside("validate_trims").face(f);
    let mut result = Shell::new();
    for (f, face) in shell.iter().enumerate() {
        let mut boundaries = Vec::new();
        for boundary in face.boundaries() {
            let mut wire = Wire::new();
            for edge in &boundary {
                let k = data.edge_index[&edge.id()];
                let piece = &pieces[k][if bevels[k].is_some() {
                    usize::from(data.sides[k][0] != f)
                } else {
                    0
                }];
                let next = if edge.orientation() {
                    piece.clone()
                } else {
                    piece.inverse()
                };
                if let Some(back) = wire.back_vertex().filter(|&v| v != next.front()) {
                    let edge = connector(back, next.front()).ok_or_else(|| invalid(f))?;
                    wire.push_back(edge);
                }
                wire.push_back(next);
            }
            if let (Some(back), Some(front)) = (wire.back_vertex(), wire.front_vertex()) {
                if back != front {
                    let edge = connector(back, front).ok_or_else(|| invalid(f))?;
                    wire.push_back(edge);
                }
            }
            boundaries.push(wire);
        }
        if boundaries == face.boundaries() {
            result.push(face.clone());
            continue;
        }
        let surface = face.oriented_surface();
        if !valid_loops(&surface, &face.boundaries(), &boundaries, step, tol) {
            let wires = face.boundaries();
            let wires = wires.iter().chain(&boundaries);
            return Err(planar::trim_error(wires, step, invalid(f)));
        }
        result.push(
            Face::try_new(boundaries, surface).map_err(|e| {
                error(Code::InvalidOutputTopology, "trim_faces").with_coded_source(e)
            })?,
        );
    }
    let mut sources = Vec::new();
    for (k, bevel) in bevels.iter().enumerate() {
        let Some(bevel) = bevel else {
            continue;
        };
        let wire: Wire = std::iter::once(pieces[k][0].inverse())
            .chain(bevel.ends[0].iter().cloned())
            .chain(std::iter::once(pieces[k][1].clone()))
            .chain(bevel.ends[1].iter().rev().map(Edge::inverse))
            .collect();
        let boundaries = vec![wire];
        if !valid_loops(&bevel.surface, &[], &boundaries, step, tol) {
            let refused = outside("validate_bevel");
            return Err(planar::trim_error(&boundaries, step, refused));
        }
        sources.push(Some(edges[k].id()));
        result.push(
            Face::try_new(boundaries, bevel.surface.clone()).map_err(|e| {
                error(Code::InvalidOutputTopology, "construct_blend").with_coded_source(e)
            })?,
        );
    }
    if result.shell_condition() != ShellCondition::Closed {
        return Err(error(Code::InvalidOutputTopology, "validate_output"));
    }
    Ok((result, sources))
}

/// Checks simple, consistently nested loops in the chart of `surface`. Only the outer loop may
/// differ from `original`.
fn valid_loops(
    surface: &Surface,
    original: &[Wire],
    boundaries: &[Wire],
    step: f64,
    tol: f64,
) -> bool {
    let chart = |wire: &Wire| {
        let points = planar::try_sample_wire(wire, step)?;
        let mut hint: Option<(f64, f64)> = None;
        let chart = points
            .iter()
            .map(|&p| {
                let uv = surface
                    .search_parameter(p, hint, 100)
                    .or_else(|| surface.search_parameter(p, None, 100))?;
                let unwrap = |hint: (f64, f64)| unwrap_parameters(surface, uv.into(), hint.into());
                let uv = hint.map_or(uv, |hint| unwrap(hint).into());
                hint = Some(uv);
                Some(Point3::new(uv.0, uv.1, 0.))
            })
            .collect::<Option<Vec<_>>>()?;
        Some((points, chart))
    };
    let Some(loops) = boundaries.iter().map(chart).collect::<Option<Vec<_>>>() else {
        return false;
    };
    let normal = Vector3::unit_z();
    let area = |points: &[Point3]| planar::polygon_area(points).dot(normal);
    let Some(outer) = (0..loops.len())
        .max_by(|&i, &j| area(&loops[i].1).abs().total_cmp(&area(&loops[j].1).abs()))
    else {
        return false;
    };
    let (points, polygon) = &loops[outer];
    let extent = polygon
        .iter()
        .map(|p| (*p - polygon[0]).magnitude())
        .fold(0., f64::max);
    let epsilon = extent * 1e-9;
    // The samples of a hole can start in any period of the surface.
    let middle = BoundingBox::from_iter(polygon.iter().copied()).center();
    let inside_outer = |hole: &[Point3]| {
        let [from, to] = [hole[0], middle].map(|p| Point2::new(p.x, p.y));
        let shift = (unwrap_parameters(surface, from, to) - from).extend(0.);
        let hole: Vec<_> = hole.iter().map(|p| p + shift).collect();
        planar::contained(&hole, polygon, normal, epsilon)
    };
    planar::valid_polygon(polygon, normal, epsilon)
        && (0..loops.len()).filter(|&i| i != outer).all(|i| {
            let clear = loops[i].0.iter().all(|p| {
                (0..points.len()).all(|j| {
                    let (a, b) = (points[j], points[(j + 1) % points.len()]);
                    let t = ((p - a).dot(b - a) / (b - a).magnitude2()).clamp(0., 1.);
                    p.distance(a + (b - a) * t) > 2. * tol
                })
            });
            original.get(i) == Some(&boundaries[i]) && clear && inside_outer(&loops[i].1)
        })
}
