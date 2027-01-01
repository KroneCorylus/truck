//! Rounds on shell edges that meet at corners, built one after the other.
//!
//! Where all three edges of a corner are rounded, one goes first, the pivot. The other two then run
//! on smoothly along the end of its round, so the ball rolls through the corner along one wire.
//! Two rounds without the third meet in a crease, where the one that reaches less far along the
//! third edge ends on the other.
use super::chamfer_miter::chamfer_spline_network::{away, bend_at, is_sharp};
use super::planar::{collect_open_neighborhood, Neighborhood};
use super::*;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_modeling::{Curve, Surface};

type Edge = truck_modeling::Edge;
type Shell = truck_modeling::Shell;
type Wire = truck_modeling::Wire;

/// A part of a wire that is still sharp: the faces beside it and the curve it lies on.
struct Part {
    sides: [usize; 2],
    curve: Option<Curve>,
}

impl Part {
    /// The edge in `shell`. Blends cut edges but keep the order of the faces and the curves.
    fn find(&self, shell: &Shell, tol: f64) -> Option<Edge> {
        let [f, g] = self.sides.map(|f| &shell[f]);
        let on_curve = |edge: &Edge| {
            let Some(whole) = &self.curve else {
                return true;
            };
            let curve = edge.curve();
            let (a, b) = curve.range_tuple();
            curve.try_subs((a + b) / 2.).is_some_and(|middle| {
                let nearest = whole.search_nearest_parameter(middle, None, 100);
                nearest.is_some_and(|t| whole.subs(t).distance(middle) <= tol)
            })
        };
        let mut edges = f
            .edge_iter()
            .filter(|edge| g.edge_iter().any(|other| other.id() == edge.id()) && on_curve(edge));
        let edge = edges.next()?;
        edges.next().is_none().then_some(edge)
    }
}

/// Rounds `edges` of `shell` with constant radii. `round` blends one wire. Each new face comes with
/// the place of its edge in `edges`, or the number of those if it only passes through a corner.
pub(super) fn blend(
    shell: &Shell,
    edges: &[(Edge, f64)],
    tol: f64,
    operation: &'static str,
    round: impl Fn(&Shell, &Wire, f64) -> Result<Shell, Diagnostic>,
) -> Result<(Shell, Vec<usize>), Diagnostic> {
    let refused = |code| Diagnostic::new(code, operation, "validate_corner");
    let radii: HashMap<_, _> = edges.iter().map(|(edge, r)| (edge.id(), *r)).collect();
    let selected: HashSet<_> = radii.keys().copied().collect();
    let data = collect_open_neighborhood(shell, &selected, operation)?;
    let supports: Vec<Surface> = shell.iter().map(|face| face.oriented_surface()).collect();
    let radius = |k: usize| radii.get(&data.original_edges[k].id()).copied();
    let unselected = || Diagnostic::new(Code::UnsupportedGeometry, operation, "select_corner");

    let chosen: Vec<_> = (0..data.sides.len())
        .filter(|&k| radius(k).is_some())
        .collect();
    for &k in &chosen {
        match is_sharp(&data, k, &supports) {
            Some(true) => {}
            Some(false) => return Err(refused(Code::UnsupportedGeometry)),
            None => {
                let code = Code::ProjectionFailed;
                return Err(Diagnostic::new(code, operation, "sample_boundary"));
            }
        }
    }
    let mut joints: Vec<Joint> = Vec::new();
    // The round of the first edge has to be there for that of the second to end on.
    let mut order: Vec<[usize; 2]> = Vec::new();
    for (v, incident) in data.incident.iter().enumerate() {
        let here: Vec<_> = incident
            .iter()
            .copied()
            .filter(|&k| radius(k).is_some())
            .collect();
        if here.is_empty() {
            continue;
        }
        if incident.len() != 3 {
            return Err(refused(Code::UnsupportedTopology));
        }
        let bends = here.iter().map(|&k| bend_at(&data, k, v, &supports));
        let bends: Vec<_> = bends
            .collect::<Option<_>>()
            .ok_or_else(|| refused(Code::UnsupportedGeometry))?;
        match here[..] {
            [a, b] => {
                if bends[0] * bends[1] <= 0. {
                    return Err(refused(Code::UnsupportedGeometry));
                }
                let third = *incident.iter().find(|k| !here.contains(k)).unwrap();
                let depth = |k: usize| {
                    let depth = depth(&data, &supports, v, k, third)?;
                    Some(depth * radius(k)?)
                };
                let depths = depth(a).zip(depth(b));
                let (on_a, on_b) = depths.ok_or_else(|| refused(Code::UnsupportedGeometry))?;
                order.push(if on_a >= on_b { [a, b] } else { [b, a] });
            }
            [a, b, c] => {
                let joint = Joint::new(&data, [a, b, c], &bends, radius).ok_or_else(unselected)?;
                order.extend(joint.others.map(|k| [joint.pivot, k]));
                joints.push(joint);
            }
            _ => {}
        }
    }

    // Everything that corners join to one edge, in both directions.
    let mut wires: Vec<Vec<usize>> = Vec::new();
    for &k in &chosen {
        let joined = |wire: &Vec<usize>| {
            let mut pairs = joints.iter().map(|joint| joint.others);
            pairs.any(|pair| pair.contains(&k) && pair.iter().any(|i| wire.contains(i)))
        };
        let (near, far): (Vec<_>, Vec<_>) = wires.into_iter().partition(joined);
        wires = far;
        wires.push(near.into_iter().flatten().chain([k]).collect());
    }
    let size = |wire: &[usize]| radius(wire[0]).unwrap_or_default();
    wires.sort_by(|a, b| size(b).total_cmp(&size(a)));

    let requested = |k: usize| {
        let mut ids = edges.iter().map(|(edge, _)| edge.id());
        ids.position(|id| id == data.original_edges[k].id())
            .unwrap_or(edges.len())
    };
    let lost = || Diagnostic::new(Code::OutsideNeighbour, operation, "trim_corner");
    let mut result = shell.clone();
    let mut places = Vec::new();
    // The face that rounds each edge.
    let mut faces: HashMap<usize, usize> = HashMap::default();
    while !wires.is_empty() {
        let waits = |k: usize| {
            let mut before = order
                .iter()
                .filter(|[_, then]| *then == k)
                .map(|[first, _]| first);
            before.any(|first| wires.iter().any(|wire| wire.contains(first)))
        };
        let next = wires
            .iter()
            .position(|wire| !wire.iter().any(|&k| waits(k)));
        let wire = wires.remove(next.ok_or_else(unselected)?);
        let sharp = wire.iter().map(|&k| Part {
            sides: data.sides[k],
            curve: Some(data.original_edges[k].curve()),
        });
        let inside = joints
            .iter()
            .filter(|joint| wire.contains(&joint.others[0]));
        let inside = inside.map(|joint| Part {
            sides: [joint.face, faces[&joint.pivot]],
            curve: None,
        });
        let parts = sharp.chain(inside).map(|part| part.find(&result, tol));
        let parts = parts.collect::<Option<Vec<_>>>().ok_or_else(lost)?;
        let path = in_order(parts.clone()).ok_or_else(lost)?;
        // One round follows for each edge of the wire.
        for (n, edge) in path.iter().enumerate() {
            let i = parts.iter().position(|part| part.id() == edge.id());
            let source = i.and_then(|i| wire.get(i).copied());
            if let Some(k) = source {
                faces.insert(k, result.len() + n);
            }
            places.push(source.map_or(edges.len(), requested));
        }
        result = round(&result, &path, size(&wire))?;
    }
    Ok((result, places))
}

/// How far a ball of radius 1 along edge `k` reaches along the edge `third` from the vertex `v`, if
/// everything there were straight.
fn depth(
    data: &Neighborhood,
    supports: &[Surface],
    v: usize,
    k: usize,
    third: usize,
) -> Option<f64> {
    let [n, m] = data.sides[k].map(|f| {
        let (u, w) = supports[f].search_parameter(data.vertices[v].point(), None, 100)?;
        Some(supports[f].normal(u, w))
    });
    let (n, m) = (n?, m?);
    let setback = n.cross(m).magnitude() / (1. + n.dot(m));
    Some(setback / away(data, k, v).cross(away(data, third, v)).magnitude())
}

/// A corner with three rounds: the edge rounded first, the other two and the face between those.
struct Joint {
    pivot: usize,
    others: [usize; 2],
    face: usize,
}

impl Joint {
    /// The pivot is the edge that bends the other way, and otherwise the one with the largest
    /// radius. The other two need one radius.
    fn new(
        data: &Neighborhood,
        edges: [usize; 3],
        bends: &[f64],
        radius: impl Fn(usize) -> Option<f64>,
    ) -> Option<Self> {
        (0..3).find_map(|i| {
            let [j, k] = [(i + 1) % 3, (i + 2) % 3];
            let [pivot, a, b] = [edges[i], edges[j], edges[k]];
            let odd = bends[j] * bends[k] > 0. && bends[i] * bends[j] < 0.;
            let alike = bends.iter().all(|bend| bend * bends[0] > 0.);
            let same = (radius(a)? - radius(b)?).abs() <= TOLERANCE;
            let larger = radius(pivot)? > radius(a)? + TOLERANCE;
            let face = data.sides[a]
                .into_iter()
                .find(|f| data.sides[b].contains(f))?;
            (same && (odd || alike && larger)).then_some(Self {
                pivot,
                others: [a, b],
                face,
            })
        })
    }
}

/// The edges as one wire, open or closed.
fn in_order(mut edges: Vec<Edge>) -> Option<Wire> {
    let mut wire = Wire::from(vec![edges.pop()?]);
    while !edges.is_empty() {
        let (front, back) = (wire.front_vertex()?.clone(), wire.back_vertex()?.clone());
        let i = edges.iter().position(|e| {
            [e.front(), e.back()]
                .iter()
                .any(|v| **v == front || **v == back)
        })?;
        let edge = edges.swap_remove(i);
        if edge.front() == &back {
            wire.push_back(edge);
        } else if edge.back() == &back {
            wire.push_back(edge.inverse());
        } else if edge.back() == &front {
            wire.push_front(edge);
        } else {
            wire.push_front(edge.inverse());
        }
    }
    Some(wire)
}
