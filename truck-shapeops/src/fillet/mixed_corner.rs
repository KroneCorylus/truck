//! Fillets that roll through corners.
//!
//! At a corner of three selected edges, one of them is rounded first. Its round ends in an arc that
//! joins the other two smoothly, so the ball can then follow them as one tangent chain. If the
//! first edge has the opposite sense, the ball rolls around the arc. Otherwise it stands still
//! there and leaves a part of a sphere. Two selected edges beside an unselected one have no such
//! arc, and their rounds meet in a crease.
use super::super::along_wire::{edges_from, fillet_with_corners, is_tangent_continuous, Corners};
use super::*;
use truck_modeling::*;

/// An edge to round, followed through the rounds built before its own.
struct Spine {
    edge: Edge,
    faces: [usize; 2],
    /// The selected edge, or `None` for an arc left by an earlier round.
    source: Option<EdgeID>,
}

impl Spine {
    fn new(shell: &Shell, edge: Edge, source: Option<EdgeID>) -> Option<Self> {
        let faces: Vec<_> = (0..shell.len())
            .filter(|&i| shell[i].edge_iter().any(|e| e.id() == edge.id()))
            .collect();
        Some(Self {
            edge,
            faces: faces.try_into().ok()?,
            source,
        })
    }

    /// Finds the edge again in `shell`, where a round may have shortened it.
    fn trace(&mut self, shell: &Shell) -> Option<()> {
        let [a, b] = self.faces;
        if shell[a].edge_iter().any(|e| e.id() == self.edge.id()) {
            return Some(());
        }
        let old = self.edge.oriented_curve();
        let station = |p: Point3| {
            old.search_nearest_parameter(p, None, 100)
                .filter(|&t| old.subs(t).distance(p) <= 10. * TOLERANCE)
        };
        let mut pieces = shell[a].edge_iter().filter_map(|e| {
            shell[b].edge_iter().find(|other| other.id() == e.id())?;
            let curve = e.oriented_curve();
            let (t0, t1) = curve.range_tuple();
            station(curve.subs((t0 + t1) / 2.))?;
            let forward = station(curve.subs(t0))? < station(curve.subs(t1))?;
            Some(if forward { e } else { e.inverse() })
        });
        let piece = pieces.next()?;
        if pieces.next().is_some() {
            return None;
        }
        self.edge = piece;
        Some(())
    }

    /// The sign of the dihedral, if it is the same along the whole edge.
    fn sense(&self, shell: &Shell) -> Option<f64> {
        let curve = self.edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        let mut sign = 0.;
        for i in 0..=16 {
            let t = a + (b - a) * (i as f64 + 0.5) / 17.;
            let mut normals = [None; 2];
            for face in self.faces {
                let used = shell[face].edge_iter().find(|e| e.id() == self.edge.id())?;
                normals[usize::from(used != self.edge)] =
                    Some(normal(&shell[face], self.edge.id(), curve.subs(t))?);
            }
            let turn = normals[0]?.cross(normals[1]?);
            let d = turn.dot(curve.der(t).normalize());
            if !d.is_finite() || d.abs() < 1e-7 || sign * d < 0. {
                return None;
            }
            sign = d.signum();
        }
        Some(sign)
    }

    fn end(&self, front: bool) -> &Vertex {
        if front {
            self.edge.front()
        } else {
            self.edge.back()
        }
    }
}

/// The normal of `face` at `point` of its edge `id`. Two faces of one closed surface may meet along
/// its seam, so the rest of the boundary tells which side of the seam this one is on.
fn normal(face: &Face, id: EdgeID, point: Point3) -> Option<Vector3> {
    let surface = face.oriented_surface();
    let boundary = edges_from(face, id).flat_map(|edge| {
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        [0.05, 0.5].map(|t| curve.subs(a + (b - a) * t))
    });
    let points = std::iter::once(point).chain(boundary);
    let seed = algo::surface::boundary_search_hint(&surface, points, |s, p, hint| {
        s.search_parameter(p, hint, 100)
    });
    let (u, v) = surface.search_parameter(point, seed, 100)?;
    Some(surface.normal(u, v).normalize())
}

/// Three selected edges at a trivalent vertex, as spines and their ends there.
struct Corner {
    ends: [(usize, bool); 3],
    /// Which of them has the opposite sense, if one does.
    odd: Option<usize>,
}

/// What the ends of the selected edges form.
struct Junctions {
    corners: Vec<Corner>,
    /// Spines that continue each other in one chain.
    joints: Vec<[usize; 2]>,
    creased: bool,
}

fn junctions(shell: &Shell, spines: &[Spine]) -> Option<Junctions> {
    let mut ends: Vec<(VertexID, Vec<(usize, bool)>)> = Vec::new();
    for (i, spine) in spines.iter().enumerate() {
        for front in [true, false] {
            let vertex = spine.end(front).id();
            match ends.iter_mut().find(|(id, _)| *id == vertex) {
                Some((_, ends)) => ends.push((i, front)),
                None => ends.push((vertex, vec![(i, front)])),
            }
        }
    }
    let mut result = Junctions {
        corners: Vec::new(),
        joints: Vec::new(),
        creased: false,
    };
    for (vertex, ends) in ends {
        let mut seen = HashSet::default();
        let trivalent = shell
            .edge_iter()
            .filter(|e| seen.insert(e.id()))
            .map(|e| usize::from(e.front().id() == vertex) + usize::from(e.back().id() == vertex))
            .sum::<usize>()
            == 3;
        let sense = |(i, _): (usize, bool)| spines[i].sense(shell);
        match *ends.as_slice() {
            [_] => {}
            [a, b] => {
                let run = |(i, front): (usize, bool), arriving: bool| {
                    let edge = &spines[i].edge;
                    if front == arriving {
                        edge.inverse()
                    } else {
                        edge.clone()
                    }
                };
                if !is_tangent_continuous(&wire![run(a, true), run(b, false)], false) {
                    if !trivalent || sense(a)? != sense(b)? {
                        return None;
                    }
                    result.creased = true;
                }
                result.joints.push([a.0, b.0]);
            }
            [a, b, c] if trivalent => {
                let [x, y, z] = [sense(a)?, sense(b)?, sense(c)?];
                let odd = [y == z, x == z, x == y]
                    .iter()
                    .position(|&others_agree| others_agree)
                    .filter(|_| x != y || y != z);
                let ends = [a, b, c];
                result.corners.push(Corner { ends, odd });
            }
            _ => return None,
        }
    }
    (result.creased || !result.corners.is_empty()).then_some(result)
}

impl Junctions {
    /// Marks the spine of every corner to round first. `rotation` varies the choice where the
    /// senses agree.
    fn order(&self, len: usize, rotation: usize) -> Option<Vec<bool>> {
        let order = self.choose(&self.corners, vec![None; len], rotation)?;
        Some(order.into_iter().map(|first| first == Some(true)).collect())
    }

    fn choose(
        &self,
        corners: &[Corner],
        order: Vec<Option<bool>>,
        rotation: usize,
    ) -> Option<Vec<Option<bool>>> {
        let Some((corner, rest)) = corners.split_first() else {
            return Some(order);
        };
        let candidates = match corner.odd {
            Some(odd) => vec![odd],
            None => (0..3).map(|i| (i + rotation) % 3).collect(),
        };
        candidates.into_iter().find_map(|first| {
            let mut order = order.clone();
            for (i, (spine, _)) in corner.ends.into_iter().enumerate() {
                self.mark(&mut order, spine, i == first)?;
            }
            self.choose(rest, order, rotation)
        })
    }

    /// Marks a spine and the rest of its chain, unless a part is marked otherwise.
    fn mark(&self, order: &mut [Option<bool>], spine: usize, first: bool) -> Option<()> {
        if let Some(marked) = order[spine].replace(first) {
            return (marked == first).then_some(());
        }
        let mut joints = self.joints.iter().filter(|joint| joint.contains(&spine));
        joints.try_for_each(|&[a, b]| self.mark(order, if a == spine { b } else { a }, first))
    }
}

/// Joins spines end to end, turned to run along their chain.
fn chains(mut spines: Vec<Spine>) -> Vec<Vec<Spine>> {
    let mut chains = Vec::new();
    while !spines.is_empty() {
        let mut chain = std::collections::VecDeque::from([spines.remove(0)]);
        loop {
            let front = chain[0].edge.front().clone();
            let back = chain[chain.len() - 1].edge.back().clone();
            if front == back {
                break;
            }
            let touches = |s: &Spine| {
                let mut ends = [s.edge.front(), s.edge.back()].into_iter();
                ends.any(|v| *v == front || *v == back)
            };
            let Some(i) = spines.iter().position(touches) else {
                break;
            };
            let mut spine = spines.remove(i);
            if *spine.edge.back() == back || *spine.edge.front() == front {
                spine.edge.invert();
            }
            if *spine.edge.front() == back {
                chain.push_back(spine);
            } else {
                chain.push_front(spine);
            }
        }
        chains.push(chain.into());
    }
    chains
}

struct Rolling {
    solid: Solid,
    index: usize,
    radius: f64,
    tol: f64,
    /// The spine sources behind the faces added so far.
    rounds: Vec<Option<EdgeID>>,
}

impl Rolling {
    fn shell(&self) -> &Shell { &self.solid.boundaries()[self.index] }

    /// Rounds `spines` chain by chain, keeping `later` up to date. The ball stands still at the
    /// edges in `still`.
    fn round(
        &mut self,
        spines: Vec<Spine>,
        later: &mut [Spine],
        still: &HashSet<EdgeID>,
    ) -> Option<()> {
        let mut chains = chains(spines);
        while let Some(chain) = chains.pop() {
            let wire: Wire = chain.iter().map(|spine| spine.edge.clone()).collect();
            if !wire.is_simple() {
                return None;
            }
            let still: Vec<_> = (0..wire.len())
                .filter(|&k| still.contains(&wire[k].id()))
                .collect();
            let result = if still.is_empty() && is_tangent_continuous(&wire, wire.is_cyclic()) {
                fillet_wire(&self.solid, &wire, self.radius, self.tol).ok()?
            } else {
                let corners = Corners {
                    still: &still,
                    sphere: &sphere,
                };
                let shell =
                    fillet_with_corners(self.shell(), &wire, self.radius, self.tol, &corners)
                        .ok()?;
                finish_rolled(&self.solid, self.index, shell, self.tol).ok()?
            };
            if result.generated_faces.len() != chain.len() {
                return None;
            }
            self.rounds.extend(chain.iter().map(|spine| spine.source));
            self.solid = result.solid;
            for spine in chains.iter_mut().flatten().chain(later.iter_mut()) {
                spine.trace(&self.solid.boundaries()[self.index])?;
            }
        }
        Some(())
    }
}

/// A sphere whose parameter poles stay a quarter turn away from `direction`.
fn sphere(center: Point3, radius: f64, direction: Vector3) -> Surface {
    let y = direction.normalize();
    let axis = if y.x.abs() < 0.5 {
        Vector3::unit_x()
    } else {
        Vector3::unit_y()
    };
    let z = axis.cross(y).normalize();
    let x = y.cross(z);
    let columns = [x, y, z].map(|v| v.extend(0.));
    let transform = Matrix4::from_cols(columns[0], columns[1], columns[2], center.to_homogeneous());
    Surface::Sphere(Processor::new(Sphere::new(Point3::origin(), radius)).transformed(transform))
}

pub(super) fn fillet(
    solid: &Solid,
    index: usize,
    selected: &[EdgeID],
    radius: f64,
    tol: f64,
    sources: &mut HashMap<FaceID, EdgeID>,
) -> Option<BlendResult> {
    let input = &solid.boundaries()[index];
    let spines = || {
        let mut left: HashSet<_> = selected.iter().copied().collect();
        input
            .edge_iter()
            .filter(|e| left.remove(&e.id()))
            .map(|e| Spine::new(input, e.absolute_clone(), Some(e.id())))
            .collect::<Option<Vec<_>>>()
    };
    let junctions = junctions(input, &spines()?)?;
    let mut orders: Vec<Vec<bool>> = Vec::new();
    for rotation in 0..3 {
        let order = junctions.order(selected.len(), rotation)?;
        if orders.contains(&order) {
            continue;
        }
        if let Some(result) = roll(solid, index, spines()?, &junctions, &order, (radius, tol)) {
            return finish_sourced(solid, index, result, tol, sources).ok();
        }
        orders.push(order);
    }
    None
}

/// Rounds the spines marked in `first`, then the others together with the arcs left between them.
fn roll(
    solid: &Solid,
    index: usize,
    spines: Vec<Spine>,
    junctions: &Junctions,
    first: &[bool],
    (radius, tol): (f64, f64),
) -> Option<Sourced> {
    let mut rolling = Rolling {
        solid: solid.clone(),
        index,
        radius,
        tol,
        rounds: Vec::new(),
    };
    let faces = rolling.shell().len();
    let mut slots = HashMap::default();
    let (mut before, mut after) = (Vec::new(), Vec::new());
    for (i, spine) in spines.into_iter().enumerate() {
        if first[i] {
            before.push(spine);
        } else {
            slots.insert(i, after.len());
            after.push(spine);
        }
    }
    let mut corners = junctions.corners.iter();
    let mixed = corners.clone().any(|corner| corner.odd.is_some());
    if mixed {
        rolling.tol = tol / 100.;
    }
    if corners.any(|corner| corner.odd.is_none()) {
        // The arc where the ball stands still has to match its sphere within `TOLERANCE`.
        rolling.tol = tol / 10000.;
    }
    rolling.round(before, &mut after, &HashSet::default())?;
    rolling.tol = if mixed { tol / 100. } else { tol };
    let shell = rolling.shell();
    let (mut arcs, mut still) = (Vec::new(), HashSet::default());
    for corner in &junctions.corners {
        let mut others = corner.ends.into_iter().filter(|(i, _)| !first[*i]);
        let (a, b) = (others.next()?, others.next()?);
        let [a, b] = [a, b].map(|(i, front)| after[slots[&i]].end(front));
        let mut joining = shell[faces..].iter().flat_map(|f| f.edge_iter());
        let arc = joining
            .find(|e| (e.front() == a && e.back() == b) || (e.front() == b && e.back() == a))?;
        if corner.odd.is_none() {
            still.insert(arc.id());
        }
        arcs.push(Spine::new(shell, arc, None)?);
    }
    after.extend(arcs);
    rolling.round(after, &mut [], &still)?;
    Some((rolling.shell().clone(), rolling.rounds))
}
