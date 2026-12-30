//! Reconstruct all affected trims before dropping a connected group of rounds.
use super::*;

pub(super) fn heal(solid: &Solid, selected: &[FaceID]) -> Option<Solid> {
    let inc = Incidence::new(solid);
    let dropped: HashSet<_> = selected.iter().map(|id| inc.index[id]).collect();
    if dropped.len() < 2
        || dropped
            .iter()
            .any(|&i| matches!(inc.faces[i].surface(), Surface::Plane(_)))
    {
        return None;
    }
    let result = planes(solid, &inc, &dropped).or_else(|| rim(solid, &inc, &dropped))?;
    result.is_geometric_consistent().then_some(result)
}

fn across(inc: &Incidence, i: usize, edge: &Edge) -> Option<usize> {
    match *inc.faces_of_edge.get(&edge.id())?.as_slice() {
        [a, b] if a == i => Some(b),
        [a, b] if b == i => Some(a),
        _ => None,
    }
}

fn planes(solid: &Solid, inc: &Incidence, dropped: &HashSet<usize>) -> Option<Solid> {
    let mut trims = HashMap::default();
    let mut touched = HashSet::default();
    for &i in dropped {
        let mut sides = Vec::new();
        for e in inc.faces[i].edge_iter() {
            let j = across(inc, i, &e)?;
            if dropped.contains(&j) {
                continue;
            }
            let Surface::Plane(p) = inc.faces[j].oriented_surface() else {
                return None;
            };
            touched.insert(j);
            if matches!(e.curve(), Curve::Line(_)) {
                sides.push((e.id(), p));
            } else {
                // End arcs and the footprints of corner patches disappear.
                trims.insert(e.id(), None);
            }
        }
        match sides.as_slice() {
            [(a, p), (b, q)] => {
                trims.insert(*a, Some(*q));
                trims.insert(*b, Some(*p));
            }
            [] => (),
            _ => return None,
        }
    }
    if !trims.values().any(Option::is_some) {
        return None;
    }
    let mut rebuilt = HashMap::default();
    let mut vertices = Vec::<Vertex>::new();
    let mut edges = HashMap::<(VertexID, VertexID), Edge>::default();
    for &i in &touched {
        let face = &inc.faces[i];
        let Surface::Plane(plane) = face.oriented_surface() else {
            return None;
        };
        let n = plane.normal();
        let mut loops = face.boundaries();
        for wire in &mut loops {
            if !wire.iter().any(|e| trims.contains_key(&e.id())) {
                continue;
            }
            let mut lines = Vec::new();
            for e in wire.iter() {
                if matches!(trims.get(&e.id()), Some(None)) {
                    continue;
                }
                if !matches!(e.curve(), Curve::Line(_)) {
                    return None;
                }
                let mut p = e.front().point();
                let d = (e.back().point() - p).normalize();
                // The straight contact moves to the intersection of its two supports.
                if let Some(Some(other)) = trims.get(&e.id()) {
                    let m = other.normal();
                    let v = m - n * n.dot(m);
                    if v.so_small() || !m.dot(d).so_small() {
                        return None;
                    }
                    p += v * ((other.origin() - p).dot(m) / v.magnitude2());
                }
                lines.push((p, d, e));
            }
            let count = lines.len();
            if count < 3 {
                return None;
            }
            let mut corners = Vec::new();
            for (k, &(q, b, edge)) in lines.iter().enumerate() {
                let (p, a, _) = lines[(k + count - 1) % count];
                let det = a.cross(b).dot(n);
                if det.so_small() {
                    return None;
                }
                let x = p + a * ((q - p).cross(b).dot(n) / det);
                let v = if x.near(&edge.front().point()) {
                    edge.front().clone()
                } else if let Some(v) = vertices.iter().find(|v| v.point().near(&x)) {
                    v.clone()
                } else {
                    let v = builder::vertex(x);
                    vertices.push(v.clone());
                    v
                };
                corners.push(v);
            }
            let mut result = Wire::new();
            for (k, (_, d, old)) in lines.into_iter().enumerate() {
                let a = &corners[k];
                let b = &corners[(k + 1) % count];
                if (b.point() - a.point()).dot(d) <= TOLERANCE {
                    return None;
                }
                let edge = if a == old.front() && b == old.back() {
                    old.clone()
                } else if let Some(e) = edges.get(&(b.id(), a.id())) {
                    e.inverse()
                } else {
                    let e = builder::line(a, b);
                    edges.insert((a.id(), b.id()), e.clone());
                    e
                };
                result.push_back(edge);
            }
            *wire = result;
        }
        if !crate::fillet::planar::valid_boundaries(face, &loops, n, TOLERANCE) {
            return None;
        }
        rebuilt.insert(i, Face::try_new(loops, Surface::Plane(plane)).ok()?);
    }
    rebuild_solid(solid, &rebuilt, dropped).ok()
}

// A complete rim has no straight contacts. Extend the opposite circular
// boundary along the surviving cylindrical walls up to the trimmed cap.
fn rim(solid: &Solid, inc: &Incidence, dropped: &HashSet<usize>) -> Option<Solid> {
    if solid.boundaries().len() != 1 {
        return None;
    }
    let mut base = None;
    let mut cap = None;
    let mut walls = HashSet::default();
    for (i, f) in inc.faces.iter().enumerate() {
        if dropped.contains(&i) {
            continue;
        }
        if f.absolute_boundaries().len() != 1 {
            return None;
        }
        if let Surface::Plane(p) = f.oriented_surface() {
            let neighbors = f
                .edge_iter()
                .map(|e| across(inc, i, &e))
                .collect::<Option<Vec<_>>>()?;
            let slot = if neighbors.iter().all(|j| dropped.contains(j)) {
                &mut cap
            } else if neighbors.iter().all(|j| !dropped.contains(j)) {
                &mut base
            } else {
                return None;
            };
            if slot.replace((i, p)).is_some() {
                return None;
            }
        } else {
            walls.insert(i);
        }
    }
    let (bottom, plane) = base?;
    let (top, end) = cap?;
    let n = end.normal();
    let height = (end.origin() - plane.origin()).dot(n);
    if !plane.normal().near(&-n) || height <= TOLERANCE || walls.len() != dropped.len() {
        return None;
    }
    let mut circle = None;
    let mut rebuilt = HashMap::default();
    let mut ring = HashSet::default();
    for edge in inc.faces[bottom].edge_iter() {
        let wall = across(inc, bottom, &edge)?;
        if !walls.remove(&wall) {
            return None;
        }
        let side = &inc.faces[wall];
        let (
            Elementary::Cylinder {
                origin,
                axis,
                radius,
            },
            true,
        ) = side.oriented_surface().elementary()?
        else {
            return None;
        };
        let Curve::Conic(arc) = edge.curve() else {
            return None;
        };
        let (center, r, normal) = round_circle(&arc)?;
        if !normal.cross(n).so_small()
            || !axis.cross(n).so_small()
            || !(origin - center).cross(n).so_small()
            || !radius.near(&r)
        {
            return None;
        }
        if let Some((c, r0)) = circle.replace((center, r)) {
            if !c.near(&center) || !r0.near(&r) {
                return None;
            }
        }
        let mut contacts = side
            .edge_iter()
            .filter_map(|e| across(inc, wall, &e).filter(|j| dropped.contains(j)));
        let strip = contacts.next()?;
        if contacts.next().is_some()
            || !ring.insert(strip)
            || !inc.faces[strip]
                .edge_iter()
                .any(|e| across(inc, strip, &e) == Some(top))
        {
            return None;
        }
    }
    if !walls.is_empty() || ring != *dropped {
        return None;
    }
    let (center, r) = circle?;
    for e in inc.faces[top].edge_iter() {
        let Curve::Conic(arc) = e.curve() else {
            return None;
        };
        let (c, small, axis) = round_circle(&arc)?;
        if !c.near(&(center + n * height)) || small >= r || !axis.cross(n).so_small() {
            return None;
        }
    }
    let extended: Solid = builder::tsweep(&inc.faces[bottom].inverse(), n * height);
    for f in extended.face_iter() {
        if f.id() == inc.faces[bottom].id() {
            continue;
        }
        let index = if matches!(f.surface(), Surface::Plane(_)) {
            top
        } else {
            f.edge_iter().find_map(|e| across(inc, bottom, &e))?
        };
        let face = Face::try_new(f.boundaries(), inc.faces[index].oriented_surface()).ok()?;
        if rebuilt.insert(index, face).is_some() {
            return None;
        }
    }
    rebuild_solid(solid, &rebuilt, dropped).ok()
}
