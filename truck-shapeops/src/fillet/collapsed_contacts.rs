use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use truck_modeling::*;

fn wall_normal((kind, sense): (Elementary, bool), p: Point3) -> Vector3 {
    match kind {
        Elementary::Cylinder { origin, axis, .. } => {
            let q = p - origin;
            (q - axis * q.dot(axis)).normalize()
        }
        Elementary::Plane(plane) => plane.normal() * if sense { 1. } else { -1. },
        _ => unreachable!(),
    }
}

/// A rim between a cap and perpendicular walls, ordered along the material boundary.
struct Rim<'a> {
    wire: &'a Wire,
    normal: Vector3,
    radius: f64,
    closed: bool,
    points: &'a [Point3],
    supports: &'a [(Elementary, bool)],
    cylinders: &'a [Option<(Point3, f64)>],
}

impl Rim<'_> {
    /// The contact of the ball touching wall `k` at the rim vertex `j`.
    fn own_contact(&self, k: usize, j: usize) -> Point3 {
        self.points[j] - wall_normal(self.supports[k], self.points[j]) * self.radius
    }

    /// Cap contacts per vertex, the vertex group sharing each one, and which arcs collapsed.
    ///
    /// Moving inward by the fillet radius shrinks a corner arc to the difference of the radii.
    /// The arc stays while it has a larger radius and distinct ends. Otherwise the ball rolling
    /// along one neighbour meets the other before turning the corner, and the contact is the
    /// crossing of the neighbouring contacts. That ball must reach the whole corner within
    /// `TOLERANCE`; a wider gap is a real fold and is rejected.
    #[allow(clippy::type_complexity)]
    fn cap_contacts(&self) -> Option<(Vec<Point3>, Vec<usize>, Vec<bool>)> {
        let (n, nv) = (self.supports.len(), self.points.len());
        let bend = |k: usize| self.cylinders[k].map_or(f64::INFINITY, |(_, r)| r);
        // A tangency error moves the two contacts apart along the flatter one, which still
        // contains the contact fixed by the tighter wall.
        let mut cap_points = (0..nv)
            .map(|j| {
                let before = (self.closed || j > 0).then(|| (j + n - 1) % n);
                let k = before
                    .into_iter()
                    .chain((j < n).then_some(j))
                    .min_by(|&a, &b| bend(a).total_cmp(&bend(b)))?;
                Some(self.own_contact(k, j))
            })
            .collect::<Option<Vec<_>>>()?;
        let mut groups: Vec<usize> = (0..nv).collect();

        let collapsed: Vec<bool> = (0..n)
            .map(|k| {
                let ends = [k, (k + 1) % nv].map(|j| self.own_contact(k, j));
                bend(k) <= self.radius
                    || self.cylinders[k].is_some() && ends[0].distance(ends[1]) <= TOLERANCE
            })
            .collect();
        let begin = match self.closed {
            true => (0..n).find(|&k| !collapsed[k])?,
            false => 0,
        };
        let mut i = 0;
        while i < n {
            let first = (begin + i) % n;
            let len = (i..n).take_while(|i| collapsed[(begin + i) % n]).count();
            i += len.max(1);
            if len == 0 {
                continue;
            }
            let last = (first + len - 1) % n;
            let (start, end) = (first, (last + 1) % nv);
            let before = (self.closed || first > 0).then(|| (first + n - 1) % n);
            let after = (self.closed || last + 1 < n).then(|| (last + 1) % n);
            let contact = match (before, after) {
                (Some(before), Some(after)) => {
                    let origin = self.own_contact(before, start);
                    let direction = self
                        .normal
                        .cross(wall_normal(self.supports[before], self.points[start]));
                    let w = wall_normal(self.supports[after], self.points[end]);
                    let offset = (self.own_contact(after, end) - origin).dot(w);
                    origin + direction * (offset / direction.dot(w))
                }
                // The end face fixes the contact at an open end.
                (None, Some(_)) => self.own_contact(first, start),
                (Some(_), None) => self.own_contact(last, end),
                (None, None) => return None,
            };
            for k in (0..len).map(|i| (first + i) % n) {
                let curve = self.wire[k].oriented_curve();
                let (a, b) = curve.range_tuple();
                if !(0..=16).all(|i| {
                    let p = curve.subs(a + (b - a) * i as f64 / 16.);
                    (p.distance(contact) - self.radius).abs() <= TOLERANCE
                }) {
                    return None;
                }
                for j in [k, (k + 1) % nv] {
                    cap_points[j] = contact;
                    groups[j] = start;
                }
            }
        }
        // Every retained contact must reach its two vertices on the exact offset of its wall.
        for k in (0..n).filter(|&k| !collapsed[k]) {
            for j in [k, (k + 1) % nv] {
                let q = cap_points[j];
                let error = match self.cylinders[k] {
                    Some((center, r)) => q.distance(center) - (r - self.radius),
                    None => (q - self.own_contact(k, j)).dot(wall_normal(self.supports[k], q)),
                };
                if !error.is_finite() || error.abs() > 1e-8 {
                    return None;
                }
            }
        }
        Some((cap_points, groups, collapsed))
    }
}

pub(super) fn fillet<R: ScalarFunctionD1>(shell: &Shell, selected: &Wire, law: R) -> Option<Shell> {
    let radius = law.subs(0.);
    if (0..=selected.len() * 32).any(|i| {
        let t = i as f64 / 32.;
        !law.subs(t).is_finite()
            || (law.subs(t) - radius).abs() > radius * 1e-12
            || law.der_n(1, t) != 0.
            || law.der_n(2, t) != 0.
    }) {
        return None;
    }
    if selected.is_empty()
        || !selected.is_continuous()
        || !selected.is_simple()
        || !radius.is_finite()
        || radius <= 0.
    {
        return None;
    }
    let ids: HashSet<_> = selected.iter().map(Edge::id).collect();
    let (cap, normal) = shell.iter().enumerate().find_map(|(i, f)| {
        let Some((Elementary::Plane(plane), sense)) = f.oriented_surface().elementary() else {
            return None;
        };
        ids.iter()
            .all(|id| f.edge_iter().any(|e| e.id() == *id))
            .then_some((i, plane.normal() * if sense { 1. } else { -1. }))
    })?;
    let first = selected.front()?;
    let cap_edge = shell[cap].edge_iter().find(|e| e.id() == first.id())?;
    let wire = if first.front() == cap_edge.front() {
        selected.clone()
    } else {
        selected.inverse()
    };
    let n = wire.len();
    let closed = wire.is_cyclic();
    let nv = if closed { n } else { n + 1 };
    let vertices: Vec<_> = wire
        .iter()
        .map(|e| e.front().clone())
        .chain((!closed).then(|| wire.back_vertex().unwrap().clone()))
        .collect();
    let points: Vec<_> = vertices.iter().map(Vertex::point).collect();
    let mut cylinders = vec![None; n];
    let mut supports = Vec::new();
    let mut walls = Vec::new();
    for (k, e) in wire.iter().enumerate() {
        let wall = shell.iter().enumerate().find_map(|(i, f)| {
            (i != cap && f.edge_iter().any(|q| q.id() == e.id())).then_some(i)
        })?;
        let (kind, sense) = shell[wall].oriented_surface().elementary()?;
        let curve = e.oriented_curve();
        let (a, b) = curve.range_tuple();
        match kind {
            Elementary::Plane(plane) => {
                let w = plane.normal() * if sense { 1. } else { -1. };
                if w.dot(normal).abs() > 1e-8 {
                    return None;
                }
                let axis = (e.back().point() - e.front().point()).normalize();
                if (0..=16).any(|i| {
                    (curve.subs(a + (b - a) * i as f64 / 16.) - e.front().point())
                        .cross(axis)
                        .magnitude()
                        > 1e-8
                }) {
                    return None;
                }
            }
            Elementary::Cylinder {
                origin,
                axis,
                radius: r,
            } => {
                if !sense || axis.cross(normal).magnitude() > 1e-8 {
                    return None;
                }
                let center = origin + axis * (e.front().point() - origin).dot(axis);
                cylinders[k] = Some((center, r));
            }
            _ => return None,
        };
        supports.push((kind, sense));
        for i in 0..=16 {
            let t = a + (b - a) * i as f64 / 16.;
            let alignment = normal
                .cross(curve.der(t).normalize())
                .dot(-wall_normal(supports[k], curve.subs(t)));
            if !alignment.is_finite() || alignment < 1. - 1e-8 {
                return None;
            }
        }
        walls.push(wall);
    }
    let rim = Rim {
        wire: &wire,
        normal,
        radius,
        closed,
        points: &points,
        supports: &supports,
        cylinders: &cylinders,
    };
    let (cap_points, groups, collapsed) = rim.cap_contacts()?;
    let mut cap_vertices: Vec<Vertex> = cap_points.iter().copied().map(Vertex::new).collect();
    for j in 0..nv {
        cap_vertices[j] = cap_vertices[groups[j]].clone();
    }
    let wall_vertices: Vec<_> = points
        .iter()
        .map(|p| Vertex::new(*p - normal * radius))
        .collect();
    let section = |cap: &Vertex, wall: &Vertex| {
        let center = cap.point() - normal * radius;
        let mid = center + ((cap.point() - center) + (wall.point() - center)).normalize() * radius;
        builder::circle_arc(cap, wall, mid)
    };
    let sections: Vec<Edge> = (0..nv)
        .map(|j| section(&cap_vertices[j], &wall_vertices[j]))
        .collect();
    let mut cross = HashMap::default();
    for e in &sections {
        cross.insert((e.front().id(), e.back().id()), e.clone());
        cross.insert((e.back().id(), e.front().id()), e.inverse());
    }
    let mut cap_edges = Vec::new();
    let mut wall_edges = Vec::new();
    let mut generated = Vec::new();
    for (k, e) in wire.iter().enumerate() {
        let j = (k + 1) % nv;
        let wall = Edge::new(
            &wall_vertices[k],
            &wall_vertices[j],
            e.oriented_curve()
                .transformed(Matrix4::from_translation(-normal * radius)),
        );
        let cap_edge = if collapsed[k] {
            None
        } else {
            let edge = match cylinders[k] {
                Some((center, r)) => {
                    let transform = Matrix4::from_translation(center.to_vec())
                        * Matrix4::from_scale((r - radius) / r)
                        * Matrix4::from_translation(-center.to_vec());
                    Edge::new(
                        &cap_vertices[k],
                        &cap_vertices[j],
                        e.oriented_curve().transformed(transform),
                    )
                }
                None => builder::line(&cap_vertices[k], &cap_vertices[j]),
            };
            let chord = edge.back().point() - edge.front().point();
            if chord.magnitude() <= TOLERANCE
                || chord.dot(e.back().point() - e.front().point()) <= 0.
            {
                return None;
            }
            Some(edge)
        };
        let mut boundary = Wire::new();
        if let Some(edge) = &cap_edge {
            boundary.push_back(edge.inverse());
        }
        boundary.extend([sections[k].clone(), wall.clone(), sections[j].inverse()]);
        // Below `TOLERANCE` the kernel identifies a torus with a sphere. The sphere through the
        // wall contact that touches the cap differs from it by less than half that distance.
        let ball = match cylinders[k] {
            _ if collapsed[k] => Some((cap_points[k] - normal * radius, radius)),
            Some((center, r)) if r - radius <= TOLERANCE => Some((center - normal * r, r)),
            _ => None,
        };
        // Sweep the section square to this wall: a shared one may carry the tangency error.
        let profile = section(&Vertex::new(rim.own_contact(k, k)), &wall_vertices[k]);
        let mut surface: Surface = if let Some((center, radius)) = ball {
            let curve = e.oriented_curve();
            let (a, b) = curve.range_tuple();
            let y = (curve.subs((a + b) * 0.5) - center).normalize();
            let z = normal.cross(y).normalize();
            let x = y.cross(z);
            // `Sphere` accepts a point by its squared local radius. At this chart scale that test
            // measures `TOLERANCE` in model space for every fillet radius.
            let scale = (2. * radius).sqrt();
            let transform = Matrix4::from_cols(
                (x * scale).extend(0.),
                (y * scale).extend(0.),
                (z * scale).extend(0.),
                center.to_vec().extend(1.),
            );
            Processor::new(Sphere::new(Point3::origin(), radius / scale))
                .transformed(transform)
                .into()
        } else if let Some((center, _)) = cylinders[k] {
            Processor::new(RevolutedCurve::by_revolution(
                profile.oriented_curve(),
                center,
                normal,
            ))
            .into()
        } else {
            ExtrudedCurve::by_extrusion(profile.oriented_curve(), points[j] - points[k]).into()
        };
        let sec = sections[k].oriented_curve();
        let (a, b) = sec.range_tuple();
        let p = sec.subs((a + b) * 0.5);
        let uv = surface.search_parameter(p, None, 100)?;
        let center = cap_points[k] - normal * radius;
        if surface.normal(uv.0, uv.1).dot(p - center) < 0. {
            surface.invert();
        }
        generated.push(Face::try_new(vec![boundary], surface).ok()?);
        cap_edges.push(cap_edge);
        wall_edges.push(wall);
    }
    let vertex_index: HashMap<_, _> = vertices
        .iter()
        .enumerate()
        .map(|(j, v)| (v.id(), j))
        .collect();
    let selected_index: HashMap<_, _> = wire.iter().enumerate().map(|(k, e)| (e.id(), k)).collect();
    let mut remaining = HashMap::default();
    for e in shell.edge_iter().filter(|e| !ids.contains(&e.id())) {
        if remaining.contains_key(&e.id()) {
            continue;
        }
        let a = vertex_index.get(&e.front().id());
        let b = vertex_index.get(&e.back().id());
        if a.is_none() && b.is_none() {
            remaining.insert(e.id(), (e.clone(), e.front().id()));
            continue;
        }
        let vector = e.back().point() - e.front().point();
        let dir = vector.normalize();
        let curve = e.oriented_curve();
        let (t0, t1) = curve.range_tuple();
        if (0..=16).any(|i| {
            (curve.subs(t0 + (t1 - t0) * i as f64 / 16.) - e.front().point())
                .cross(dir)
                .magnitude()
                > 1e-8
        }) {
            return None;
        }
        let pool = if dir.cross(normal).magnitude() < 1e-8 {
            &wall_vertices
        } else if dir.dot(normal).abs() < 1e-8 {
            &cap_vertices
        } else {
            return None;
        };
        let front = a.map_or(e.front(), |&j| &pool[j]);
        let back = b.map_or(e.back(), |&j| &pool[j]);
        if (back.point() - front.point()).dot(vector) <= 0. {
            return None;
        }
        remaining.insert(e.id(), (builder::line(front, back), e.front().id()));
    }
    let mut result = Shell::new();
    for (f, face) in shell.iter().enumerate() {
        let mut boundaries = Vec::new();
        for old in face.boundaries() {
            let mut edges = Vec::new();
            for e in old {
                let replacement = if let Some(&k) = selected_index.get(&e.id()) {
                    if f == cap {
                        cap_edges[k].clone()
                    } else if f == walls[k] {
                        Some(wall_edges[k].clone())
                    } else {
                        return None;
                    }
                } else {
                    Some(remaining.get(&e.id())?.0.clone())
                };
                if let Some(mut q) = replacement {
                    let forward = if let Some(&k) = selected_index.get(&e.id()) {
                        e.front() == wire[k].front()
                    } else {
                        e.front().id() == remaining.get(&e.id())?.1
                    };
                    if !forward {
                        q.invert();
                    }
                    edges.push(q);
                }
            }
            if edges.is_empty() {
                return None;
            }
            let mut boundary = Wire::new();
            for k in 0..edges.len() {
                boundary.push_back(edges[k].clone());
                let a = edges[k].back();
                let b = edges[(k + 1) % edges.len()].front();
                if a != b {
                    boundary.push_back(cross.get(&(a.id(), b.id()))?.clone());
                }
            }
            boundaries.push(boundary);
        }
        if boundaries == face.boundaries() {
            result.push(face.clone());
        } else {
            result.push(Face::try_new(boundaries, face.oriented_surface()).ok()?);
        }
    }
    result.extend(generated);
    (result.shell_condition() == ShellCondition::Closed).then_some(result)
}
