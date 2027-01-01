//! Rounds along supports that seams split into several faces of one surface.
//!
//! A ball crosses the seams that leave one vertex of its guide at different stations, while the
//! rounds of two edges share only one. So the faces are joined first, the rounds built without
//! the seams, and the faces split again where the seams meet the contacts.
use super::along_wire::intersect_samples;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use truck_modeling::*;

/// Fillets `wire` as if the faces of one surface were joined at its vertices.
pub(super) fn fillet<R: ScalarFunctionD1>(
    shell: &Shell,
    wire: &Wire,
    radius: R,
    tol: f64,
) -> Option<Shell> {
    let joined = join(shell, wire)?;
    let rounded =
        super::along_wire::try_fillet_along_wire_or(&joined.shell, wire, radius, tol, || None);
    joined.split(rounded.ok()?)
}

/// `shell` with some faces joined, and what it takes to split them again.
struct Joined {
    shell: Shell,
    original: Shell,
    /// The original faces behind each face of `shell`.
    members: Vec<Vec<usize>>,
    /// The vertices of the selection, which the blend removes.
    guide: HashSet<VertexID>,
}

/// A side of a removed seam: its index and whether it runs along the seam.
type Side = (usize, bool);

/// An edge between two of the faces behind a joined one.
struct Seam {
    /// The part that the blend leaves, directed like the whole edge.
    rest: Edge,
    id: EdgeID,
}

/// Joins the faces of one surface that meet at a vertex of `wire` with more than one unselected
/// edge.
fn join(shell: &Shell, wire: &Wire) -> Option<Joined> {
    let selected: HashSet<_> = wire.iter().map(Edge::id).collect();
    let guide: HashSet<_> = wire.vertex_iter().map(|v| v.id()).collect();
    let mut owners: HashMap<EdgeID, Vec<usize>> = HashMap::default();
    let mut leaving: HashMap<VertexID, HashSet<EdgeID>> = HashMap::default();
    for (i, face) in shell.iter().enumerate() {
        for edge in face.edge_iter().filter(|e| !selected.contains(&e.id())) {
            owners.entry(edge.id()).or_default().push(i);
            for vertex in [edge.front(), edge.back()] {
                leaving.entry(vertex.id()).or_default().insert(edge.id());
            }
        }
    }
    let crowded = leaving
        .iter()
        .filter(|(v, edges)| guide.contains(v) && edges.len() > 1);
    let mut seams: Vec<_> = crowded
        .flat_map(|(_, edges)| edges)
        .filter_map(|edge| <[usize; 2]>::try_from(owners[edge].as_slice()).ok())
        .collect();
    seams.sort_unstable();
    // Each face is behind the joined face of the first one it continues.
    let mut first: Vec<_> = (0..shell.len()).collect();
    for [i, j] in seams {
        let (a, b) = (first[i].min(first[j]), first[i].max(first[j]));
        if a != b && continues(&shell[a], &shell[b]) {
            first.iter_mut().filter(|i| **i == b).for_each(|i| *i = a);
        }
    }
    let members: Vec<Vec<_>> = (0..shell.len())
        .map(|a| (0..shell.len()).filter(|&i| first[i] == a).collect())
        .filter(|members: &Vec<_>| !members.is_empty())
        .collect();
    if members.len() == shell.len() {
        return None;
    }
    let faces = members.iter().map(|members| match members[..] {
        [i] => Some(shell[i].clone()),
        _ => {
            let loops = members.iter().flat_map(|&i| shell[i].boundaries());
            let loops = dissolve(loops.collect())?;
            Face::try_new(loops, shell[members[0]].oriented_surface()).ok()
        }
    });
    Some(Joined {
        shell: faces.collect::<Option<_>>()?,
        original: shell.clone(),
        members,
        guide,
    })
}

/// Whether the analytic surface of `face` also holds the surface of `other`, on the same side.
fn continues(face: &Face, other: &Face) -> bool {
    const DIVISIONS: usize = 5;
    let (a, b) = (face.oriented_surface(), other.oriented_surface());
    let kind = |surface: &Surface| Some(std::mem::discriminant(&surface.elementary()?.0));
    let (Some(us), Some(vs)) = b.try_range_tuple() else {
        return false;
    };
    let at = |(a, b): (f64, f64), i: usize| a + (b - a) * (i as f64 + 0.5) / DIVISIONS as f64;
    kind(&a).is_some()
        && kind(&a) == kind(&b)
        && (0..DIVISIONS * DIVISIONS).all(|i| {
            let (u, v) = (at(us, i / DIVISIONS), at(vs, i % DIVISIONS));
            let p = b.subs(u, v);
            a.search_parameter(p, None, 100)
                .is_some_and(|(s, t)| a.subs(s, t).near(&p) && a.normal(s, t).near(&b.normal(u, v)))
        })
}

/// The boundaries of a union of faces, without the edges that two of them share.
fn dissolve(loops: Vec<Wire>) -> Option<Vec<Wire>> {
    let mut places: HashMap<EdgeID, Vec<(usize, usize)>> = HashMap::default();
    for (i, wire) in loops.iter().enumerate() {
        for (j, edge) in wire.iter().enumerate() {
            places.entry(edge.id()).or_default().push((i, j));
        }
    }
    let after = |(i, j): (usize, usize)| (i, (j + 1) % loops[i].len());
    let mut open: Vec<_> = places
        .values()
        .filter(|p| p.len() == 1)
        .map(|p| p[0])
        .collect();
    open.sort_unstable();
    let mut result = Vec::new();
    while let Some(&start) = open.first() {
        let mut boundary = Wire::new();
        let mut side = start;
        loop {
            open.remove(open.binary_search(&side).ok()?);
            boundary.push_back(loops[side.0][side.1].clone());
            side = after(side);
            // Pass each seam to the face behind it.
            while let [a, b] = places[&loops[side.0][side.1].id()][..] {
                side = after(if a == side { b } else { a });
            }
            if side == start {
                break;
            }
        }
        result.push(boundary);
    }
    Some(result)
}

impl Joined {
    /// Splits the faces of a blend of [`Self::shell`] along what is left of the seams. They
    /// return to their places in the original shell, and the rounds follow.
    fn split(&self, blend: Shell) -> Option<Shell> {
        let mut blend: Vec<Face> = blend.into_iter().collect();
        let mut pieces = Vec::new();
        for (k, members) in self.members.iter().enumerate().filter(|(_, m)| m.len() > 1) {
            let seams = self.trim_seams(k, &mut blend)?;
            for (&i, loops) in members.iter().zip(self.divide(k, &blend[k], &seams)?) {
                pieces.push((
                    i,
                    Face::try_new(loops, self.original[i].oriented_surface()).ok()?,
                ));
            }
        }
        let rounds = blend.split_off(self.members.len());
        for (members, face) in self.members.iter().zip(blend) {
            if let [i] = members[..] {
                pieces.push((i, face));
            }
        }
        pieces.sort_by_key(|(i, _)| *i);
        Some(
            pieces
                .into_iter()
                .map(|(_, face)| face)
                .chain(rounds)
                .collect(),
        )
    }

    /// Cuts the seams behind the face `k` of `blend`, and the contacts there, where they meet.
    /// Each seam that ends on the guide has to meet one contact, and any other seam none.
    fn trim_seams(&self, k: usize, blend: &mut [Face]) -> Option<Vec<Seam>> {
        let kept: HashSet<_> = self.shell[k].edge_iter().map(|e| e.id()).collect();
        let mut seen = HashSet::default();
        let edges = self.members[k]
            .iter()
            .flat_map(|&i| self.original[i].edge_iter());
        let mut seams = Vec::new();
        for seam in edges.filter(|e| !kept.contains(&e.id()) && seen.insert(e.id())) {
            let mut meetings: Vec<(f64, Vertex)> = Vec::new();
            let contacts: Vec<_> = (blend[k].edge_iter())
                .filter(|e| !kept.contains(&e.id()))
                .collect();
            for contact in contacts {
                let mut contact = contact.absolute_clone();
                let (a, b) = (contact.curve(), seam.curve());
                for (t, s) in crossings(&a, &b) {
                    let point = a.subs(t).midpoint(b.subs(s));
                    if meetings.iter().any(|(_, v)| v.point().near(&point)) {
                        continue;
                    }
                    let end = [contact.front(), contact.back()]
                        .into_iter()
                        .find(|v| v.point().near(&point));
                    let vertex = match end {
                        Some(vertex) => vertex.clone(),
                        None => {
                            let vertex = Vertex::new(point);
                            let pieces = contact.cut(&vertex)?;
                            replace(blend, &contact, &pieces)?;
                            // The next crossing is further along.
                            contact = pieces.1;
                            vertex
                        }
                    };
                    meetings.push((s, vertex));
                }
            }
            meetings.sort_by(|(s, _), (t, _)| s.total_cmp(t));
            let whole = seam.absolute_clone();
            let consumed = [whole.front(), whole.back()].map(|v| self.guide.contains(&v.id()));
            let rest = match (consumed, &meetings[..]) {
                ([false, false], []) => whole,
                ([true, false], [(_, v)]) => whole.cut(v)?.1,
                ([false, true], [(_, v)]) => whole.cut(v)?.0,
                ([true, true], [(_, v), (_, w)]) => whole.cut(v)?.1.cut(w)?.0,
                _ => return None,
            };
            seams.push(Seam {
                rest,
                id: seam.id(),
            });
        }
        Some(seams)
    }

    /// The boundaries that `seams` cut from the blended joined `face`, for each of the original
    /// faces behind the face `k` and in their order.
    fn divide(&self, k: usize, face: &Face, seams: &[Seam]) -> Option<Vec<Vec<Wire>>> {
        let joined = self.shell[k].boundaries();
        let loops = face.boundaries();
        let mut originals: Vec<Vec<_>> = (self.members[k].iter())
            .map(|&i| {
                self.original[i]
                    .boundaries()
                    .into_iter()
                    .map(|w| (w, None))
                    .collect()
            })
            .collect();
        let seam = |id: EdgeID| seams.iter().position(|seam| seam.id == id);
        // The place of the original loop with each side of a seam, and what follows it there.
        let mut places: HashMap<Side, ((usize, usize), Option<Side>)> = HashMap::default();
        for (i, wires) in originals.iter().enumerate() {
            for (j, (wire, _)) in wires.iter().enumerate() {
                for (edge, next) in wire.iter().zip(wire.iter().cycle().skip(1)) {
                    if let Some(side) = seam(edge.id()) {
                        let next = seam(next.id()).map(|side| (side, next.orientation()));
                        places.insert((side, edge.orientation()), ((i, j), next));
                    }
                }
            }
        }
        let directed = |(i, forward): Side| match forward {
            true => seams[i].rest.clone(),
            false => seams[i].rest.inverse(),
        };
        let mut starts: HashMap<VertexID, Vec<Side>> = HashMap::default();
        for side in (0..seams.len()).flat_map(|i| [(i, true), (i, false)]) {
            starts
                .entry(directed(side).front().id())
                .or_default()
                .push(side);
        }
        let mut open: HashMap<VertexID, (usize, Edge)> = HashMap::default();
        for (i, wire) in loops.iter().enumerate() {
            open.extend(wire.iter().map(|e| (e.front().id(), (i, e.clone()))));
        }
        let mut place = |place: (usize, usize), wire: Wire| {
            let slot = &mut originals.get_mut(place.0)?.get_mut(place.1)?.1;
            slot.replace(wire).is_none().then_some(())
        };
        // Follow each boundary from a seam until it closes.
        while let Some(&start) = places.keys().min() {
            let (slot, _) = places[&start];
            let (mut boundary, mut side) = (Wire::new(), Some(start));
            let mut vertex = directed(start).front().id();
            loop {
                if let Some(current) = side {
                    let (owner, next) = places.remove(&current)?;
                    let edge = directed(current);
                    if owner != slot || edge.front().id() != vertex {
                        return None;
                    }
                    vertex = edge.back().id();
                    boundary.push_back(edge);
                    side = next;
                } else {
                    let (_, edge) = open.remove(&vertex)?;
                    vertex = edge.back().id();
                    boundary.push_back(edge);
                    side = match starts.get(&vertex).map(Vec::as_slice) {
                        None => None,
                        Some(&[side]) => Some(side),
                        Some(_) => return None,
                    };
                }
                if side == Some(start) {
                    break;
                }
            }
            place(slot, boundary)?;
        }
        // The other boundaries met no seam.
        let mut rest: Vec<_> = open.into_values().map(|(i, _)| i).collect();
        rest.sort_unstable();
        rest.dedup();
        for i in rest {
            let id = joined.get(i)?.front_edge()?.id();
            let slot = self.members[k].iter().enumerate().find_map(|(m, &face)| {
                let wires = self.original[face].boundaries();
                Some((
                    m,
                    wires.iter().position(|w| w.iter().any(|e| e.id() == id))?,
                ))
            })?;
            place(slot, loops[i].clone())?;
        }
        let filled = |wires: Vec<(Wire, Option<Wire>)>| wires.into_iter().map(|(_, w)| w).collect();
        originals.into_iter().map(filled).collect()
    }
}

/// Puts the two parts of a cut edge in its place in every face.
fn replace(faces: &mut [Face], edge: &Edge, (front, back): &(Edge, Edge)) -> Option<()> {
    let mut found = false;
    for face in faces {
        if !face.edge_iter().any(|e| e.id() == edge.id()) {
            continue;
        }
        found = true;
        let part = |e: Edge| match e.id() == edge.id() {
            false => vec![e],
            true if e.orientation() == edge.orientation() => vec![front.clone(), back.clone()],
            true => vec![back.inverse(), front.inverse()],
        };
        let loops = face.boundaries().into_iter();
        let loops = loops.map(|wire| wire.into_iter().flat_map(part).collect());
        *face = Face::try_new(loops.collect(), face.oriented_surface()).ok()?;
    }
    found.then_some(())
}

/// The parameters where two curves on one surface meet, in order along the first.
fn crossings(a: &Curve, b: &Curve) -> Vec<(f64, f64)> {
    const DIVISIONS: usize = 32;
    let sample = |curve: &Curve| -> Vec<(f64, Point3)> {
        let (t0, t1) = curve.range_tuple();
        let at = |i: usize| t0 + (t1 - t0) * i as f64 / DIVISIONS as f64;
        (0..=DIVISIONS)
            .filter_map(|i| Some((at(i), curve.try_subs(at(i))?)))
            .collect()
    };
    let (ps, qs) = (sample(a), sample(b));
    let step = |points: &[(f64, Point3)]| {
        let steps = points.windows(2).map(|p| p[0].1.distance(p[1].1));
        steps.fold(0., f64::max)
    };
    let reach = step(&ps) + step(&qs);
    let mut found: Vec<(f64, f64)> = Vec::new();
    for (t, p) in ps {
        let nearest = qs
            .iter()
            .min_by(|x, y| x.1.distance2(p).total_cmp(&y.1.distance2(p)));
        let Some(&(s, _)) = nearest.filter(|q| q.1.distance(p) <= reach) else {
            continue;
        };
        let meeting = intersect_samples(
            a.range_tuple(),
            b.range_tuple(),
            (t, s),
            |t| a.try_subs(t),
            |s| b.try_subs(s),
            |t| Some(a.der(t)),
            |s| Some(b.der(s)),
        );
        if let Some((t, s)) = meeting {
            if !found.iter().any(|x| a.subs(x.0).near(&a.subs(t))) {
                found.push((t, s));
            }
        }
    }
    found.sort_by(|x, y| x.0.total_cmp(&y.0));
    found
}
