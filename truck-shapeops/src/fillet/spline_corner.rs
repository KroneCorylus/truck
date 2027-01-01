//! The face that joins the bevels of all three edges at a corner.
//!
//! One bevel, the pivot, keeps its full width. The other two end at their normal sections through
//! its contacts, and a face with four sides joins the three. Where one edge bends the other way, it
//! is the pivot. Otherwise the pivot reaches furthest along both other edges, and a triangle between
//! the crossings of the contacts takes the place of sections that nearly meet. The planar corners in
//! [`super::super`] follow the same rule.
use super::*;

/// The sections meet closely enough for a triangle below this part of the size of the corner.
const TRIANGLE: f64 = 0.3;

/// The other two bevels beside a pivot: their edges, the parameters of their sections and the
/// points where those leave the face between them.
struct Plan {
    pivot: usize,
    others: [usize; 2],
    sections: [f64; 2],
    feet: [Point3; 2],
}

/// Ends the bevels at the vertex `v`, whose three edges all have one. Returns the face between them
/// and its edge on a support, if it has one.
pub(super) fn fill(
    data: &Neighborhood,
    v: usize,
    supports: &[Surface],
    bevels: &mut [Option<Bevel>],
    step: f64,
    tol: f64,
) -> Result<(Face, Option<Edge>), Diagnostic> {
    let failed = || error(Code::OutsideNeighbour, "trim_corner");
    let edges = &data.original_edges;
    let vertex = &data.vertices[v];
    let &[k0, k1, k2] = &data.incident[v][..] else {
        return Err(error(Code::UnsupportedTopology, "trim_corner"));
    };
    let chosen = [k0, k1, k2];
    let end = |k: usize| usize::from(edges[k].front() != vertex);
    let side = |k: usize, f: usize| usize::from(data.sides[k][0] != f);
    let common = |k: usize, j: usize| {
        let mut faces = data.sides[k].into_iter();
        faces.find(|f| data.sides[j].contains(f)).ok_or_else(failed)
    };
    let end_parameter = |k: usize| {
        let (a, b) = edges[k].curve().range_tuple();
        [a, b][end(k)]
    };
    let odd = odd_edge(data, v, supports).ok_or_else(failed)?;

    // Where the contacts of two bevels cross on their common face: the parameter on the contact of
    // the first and the vertex.
    let mut crossings: HashMap<(usize, usize), (f64, Vertex)> = HashMap::default();
    for (k, j) in [(k0, k1), (k1, k2), (k2, k0)] {
        // On the far side of the corner, those beside the odd edge need not cross.
        if odd.is_some_and(|odd| odd != k && odd != j) {
            continue;
        }
        let f = common(k, j)?;
        let [a, b] = [k, j].map(|k| &bevels[k].as_ref().unwrap().contacts[side(k, f)]);
        let (t, s, point) = meet(a, end_parameter(k), b, end_parameter(j)).ok_or_else(failed)?;
        let crossing = Vertex::new(point);
        crossings.insert((k, j), (t, crossing.clone()));
        crossings.insert((j, k), (s, crossing));
    }
    let plan = |pivot: usize| -> Result<Plan, Diagnostic> {
        let mut others = chosen.into_iter().filter(|&k| k != pivot);
        let others = [others.next().unwrap(), others.next().unwrap()];
        let f = common(others[0], others[1])?;
        let sections = others.map(|k| crossings[&(k, pivot)].0);
        let foot = |i: usize| {
            let bevel = bevels[others[i]].as_ref().unwrap();
            bevel.contacts[side(others[i], f)].subs(sections[i])
        };
        Ok(Plan {
            pivot,
            others,
            sections,
            feet: [foot(0), foot(1)],
        })
    };
    let plan = match odd {
        Some(pivot) => Some(plan(pivot)?),
        None => {
            let plans = [plan(k0)?, plan(k1)?, plan(k2)?];
            // Length along edge `k` from the corner to parameter `t` of its contacts.
            let depth = |k: usize, t: f64| {
                let speed = edges[k].curve().der(end_parameter(k)).magnitude();
                (t - end_parameter(k)) * speed * [1., -1.][end(k)]
            };
            let reaches = |plan: &&Plan, slack: f64| {
                let [d, f] = plan.others;
                [(d, f), (f, d)]
                    .into_iter()
                    .zip(plan.sections)
                    .all(|((k, j), t)| depth(k, t) >= depth(k, crossings[&(k, j)].0) - slack)
            };
            let is_triangle = |plan: &&Plan| {
                let across = [(0, 1), (1, 0)].map(|(i, j)| {
                    plan.feet[i].distance(crossings[&(plan.pivot, plan.others[j])].1.point())
                });
                plan.feet[0].distance(plan.feet[1]) < TRIANGLE * across[0].max(across[1])
            };
            let regular = |slack: f64| {
                let plans = plans.iter().filter(move |plan| reaches(plan, slack));
                plans.filter(|plan| !is_triangle(plan)).count()
            };
            let mut reaching = plans.iter().filter(|plan| reaches(plan, TOLERANCE));
            if reaching.clone().next().is_none() || reaching.any(|plan| is_triangle(&plan)) {
                None
            } else if regular(tol) > 1 {
                // Two bevels of the same reach give different corners.
                return Err(error(Code::UnsupportedGeometry, "select_corner"));
            } else {
                plans.into_iter().find(|plan| reaches(&plan, TOLERANCE))
            }
        }
    };

    let mut trim = |k: usize, f: usize, t: f64, vertex: &Vertex| {
        bevels[k].as_mut().unwrap().trims[side(k, f)][end(k)] = Some((t, vertex.clone()));
    };
    for (&(k, j), (t, crossing)) in &crossings {
        trim(k, common(k, j)?, *t, crossing);
    }
    let chart = |bevels: &[Option<Bevel>], k: usize, f: usize, t: f64| {
        let bevel = bevels[k].as_ref().unwrap();
        bevel.chart(side(k, f), t).ok_or_else(failed)
    };
    // The edges that end the bevels, from the face using their edge forward to the other one.
    let mut ends: Vec<(usize, Edge)> = Vec::new();
    let (surface, base) = if let Some(Plan {
        pivot,
        others: [d, f],
        sections,
        feet,
    }) = plan
    {
        let floor = common(d, f)?;
        let feet = feet.map(Vertex::new);
        for ((k, t), foot) in [d, f].into_iter().zip(sections).zip(&feet) {
            trim(k, floor, t, foot);
            let crossing = &crossings[&(k, pivot)].1;
            let line = Line(foot.point(), crossing.point());
            let ruling = Edge::new(foot, crossing, Curve::Line(line));
            let forward = side(k, floor) == 0;
            ends.push((k, if forward { ruling } else { ruling.inverse() }));
        }
        let [top_d, top_f] = [d, f].map(|k| &crossings[&(pivot, k)]);
        let bevel = bevels[pivot].as_ref().unwrap();
        let faces = [common(pivot, d)?, common(pivot, f)?];
        let hints = [
            chart(bevels, pivot, faces[0], top_d.0)?,
            chart(bevels, pivot, faces[1], top_f.0)?,
        ];
        let (top, top_rail) = straight(&bevel.surface, hints).ok_or_else(failed)?;
        let on_floor = feet
            .each_ref()
            .map(|foot| supports[floor].search_parameter(foot.point(), None, 100));
        let [Some(p), Some(q)] = on_floor else {
            return Err(failed());
        };
        let (base, base_rail) = straight(&supports[floor], [p, q]).ok_or_else(failed)?;
        let edge = Edge::new(&top_d.1, &top_f.1, top);
        let forward = side(pivot, faces[0]) == 0;
        ends.push((pivot, if forward { edge } else { edge.inverse() }));
        let surface = BSplineSurface::homotopy(base_rail, top_rail);
        let base = Edge::new(&feet[0], &feet[1], base);
        (Surface::from(surface), Some(base))
    } else {
        let corners = [(k0, k1), (k1, k2), (k2, k0)].map(|pair| crossings[&pair].1.point());
        let plane = Plane::new(corners[0], corners[1], corners[2]);
        if (corners[1] - corners[0])
            .cross(corners[2] - corners[0])
            .so_small()
        {
            return Err(failed());
        }
        let plane = Surface::Plane(plane);
        for k in chosen {
            let mut others = chosen.into_iter().filter(|&j| j != k);
            let mut others = [others.next().unwrap(), others.next().unwrap()];
            if common(k, others[0])? != data.sides[k][0] {
                others.swap(0, 1);
            }
            let [from, to] = others.map(|j| &crossings[&(k, j)]);
            let bevel = bevels[k].as_ref().unwrap();
            let start = bevel.chart(0, from.0).ok_or_else(failed)?;
            let on_plane = plane
                .search_parameter(from.1.point(), None, 100)
                .ok_or_else(failed)?;
            let points = [from.1.point(), to.1.point()];
            let curve = section([&bevel.surface, &plane], [start, on_plane], points, step);
            let edge = Edge::new(&from.1, &to.1, curve.ok_or_else(failed)?);
            ends.push((k, edge));
        }
        (plane, None)
    };

    // The bevels run forward along their front ends.
    let uses = ends.iter().map(|(k, edge)| match end(*k) {
        0 => edge.inverse(),
        _ => edge.clone(),
    });
    let wire = chain(uses.chain(base.clone()).collect()).ok_or_else(failed)?;
    for (k, edge) in ends {
        bevels[k].as_mut().unwrap().ends[end(k)] = vec![edge];
    }
    let outward: Vector3 = incident_normals(data, v, supports).ok_or_else(failed)?;
    let refused = || error(Code::OutsideNeighbour, "validate_corner");
    let surface = facing(surface, &wire, outward).ok_or_else(refused)?;
    let boundaries = vec![wire];
    if !valid_loops(&surface, &[], &boundaries, step, tol) {
        return Err(planar::trim_error(&boundaries, step, refused()));
    }
    let face = Face::try_new(boundaries, surface)
        .map_err(|e| error(Code::InvalidOutputTopology, "construct_corner").with_coded_source(e))?;
    Ok((face, base))
}

/// The edge at `v` that bends the other way than the other two, if there is one. Returns `None`
/// where a support cannot be evaluated or an edge does not bend.
fn odd_edge(data: &Neighborhood, v: usize, supports: &[Surface]) -> Option<Option<usize>> {
    let bends: Vec<_> = data.incident[v]
        .iter()
        .map(|&k| Some((k, bend_at(data, k, v, supports)?)))
        .collect::<Option<_>>()?;
    if bends.iter().any(|(_, bend)| bend.abs() <= TOLERANCE) {
        return None;
    }
    let odd = [true, false].into_iter().find_map(|sign| {
        let mut alike = bends.iter().filter(|(_, bend)| (*bend > 0.) == sign);
        let first = alike.next()?;
        alike.next().is_none().then_some(first.0)
    });
    Some(odd)
}

/// The sum of the normals of the supports at the vertex `v`.
fn incident_normals(data: &Neighborhood, v: usize, supports: &[Surface]) -> Option<Vector3> {
    let mut faces: Vec<_> = data.incident[v]
        .iter()
        .flat_map(|&k| data.sides[k])
        .collect();
    faces.sort_unstable();
    faces.dedup();
    let normal = |&f: &usize| {
        let (u, w) = supports[f].search_parameter(data.vertices[v].point(), None, 100)?;
        Some(supports[f].normal(u, w))
    };
    faces.iter().map(normal).sum()
}

/// The curve on `surface` that is straight in its parameters, and a spline that follows it closely.
fn straight(
    surface: &Surface,
    [from, to]: [(f64, f64); 2],
) -> Option<(Curve, BSplineCurve<Point3>)> {
    let from = Point2::from(from);
    let to = unwrap_parameters(surface, to.into(), from);
    let line = BSplineCurve::new(KnotVec::bezier_knot(1), vec![from, to]);
    let curve = PCurve::new(line, surface.clone());
    let rail = follow(|t| Some(curve.subs(t)))?;
    Some((curve.to_same_geometry(), rail))
}

/// One closed wire of all `edges`. The last one may have to be turned round.
fn chain(mut edges: Vec<Edge>) -> Option<Wire> {
    let mut wire = Wire::from(vec![edges.swap_remove(0)]);
    while !edges.is_empty() {
        let last = wire.back_vertex()?.clone();
        let i = edges.iter().position(|e| e.front() == &last).or_else(|| {
            let free = edges.len() - 1;
            (edges[free].back() == &last).then(|| edges[free].invert())?;
            Some(free)
        })?;
        wire.push_back(edges.remove(i));
    }
    wire.is_closed().then_some(wire)
}

/// `surface` turned to the side that `wire` runs around, if that is the side of `outward` and it
/// does not fold.
fn facing(mut surface: Surface, wire: &Wire, outward: Vector3) -> Option<Surface> {
    let corners: Vec<_> = wire.iter().map(|edge| edge.front().point()).collect();
    let area = planar::polygon_area(&corners);
    if area.dot(outward) <= 0. {
        return None;
    }
    let normals = |surface: &Surface| -> Vec<Vector3> {
        let (us, vs) = surface.try_range_tuple();
        let (us, vs) = (us.unwrap_or((0., 1.)), vs.unwrap_or((0., 1.)));
        let at = |(a, b): (f64, f64), i: usize| a + (b - a) * i as f64 / 8.;
        (0..81)
            .map(|i| surface.normal(at(us, i / 9), at(vs, i % 9)))
            .collect()
    };
    if normals(&surface)[40].dot(area) < 0. {
        surface.invert();
    }
    normals(&surface)
        .iter()
        .all(|n| n.dot(area) > 0.)
        .then_some(surface)
}
