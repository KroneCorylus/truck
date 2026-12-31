//! Replays a captured physical selection; successful construction is not a parity verdict.
use serde_json::{json, Value};
use std::cell::Cell;
use std::collections::HashSet;
use std::path::Path;
use std::result::Result;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_shapeops::SplitClosedEdgesAndFaces;
use truck_stepio::r#in::repair::{RepairBudget, Repaired};
use truck_stepio::{out::*, r#in::Table};

#[path = "replay_shell/mod.rs"]
mod replay_shell;

const TOL: f64 = 0.001;
const CHAMFER_STEP_TOL: f64 = TOLERANCE / 10.;

// Only captured inputs may be reconstructed. Output round trips stay strict.
const INPUT_BUDGET: RepairBudget = RepairBudget {
    vertex: 1.1e-4,
    edge: 5e-6,
};

#[cfg(test)]
fn import(path: &str) -> Result<Solid, String> { read_step(path, None).map(|(solid, _)| solid) }

fn read_step(path: &str, budget: Option<RepairBudget>) -> Result<(Solid, Vec<Repaired>), String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let table = Table::from_step(&text).ok_or("STEP parse failed")?;
    if table.manifold_solid_brep.len() != 1 {
        return Err("Replay currently requires one manifold solid".into());
    }
    let entity = table.manifold_solid_brep.values().next().unwrap();
    let (mut compressed, repairs) = if let Some(budget) = budget {
        table
            .to_repaired_solid(entity, budget)
            .map_err(|e| e.to_string())?
    } else {
        let (solid, skipped) = table
            .to_compressed_solid(entity)
            .map_err(|e| format!("{e:?}"))?;
        if !skipped.is_empty() {
            return Err(format!("STEP skipped entities: {skipped:?}"));
        }
        (solid, Vec::new())
    };
    compressed.split_closed_edges_and_faces(TOL / 100.);
    let modeling = compressed
        .try_mapped(
            |p| Some(*p),
            |c| Curve::try_from(c).ok(),
            |s| Surface::try_from(s).ok(),
        )
        .ok_or("Unsupported imported geometry")?;
    let solid = Solid::extract(modeling).map_err(|e| format!("{e:?}"))?;
    Ok((solid, repairs))
}

/// The faces that a selection is matched against.
trait Input {
    fn face_iter(&self) -> impl Iterator<Item = &Face>;
    fn edge_iter(&self) -> impl Iterator<Item = Edge> { self.face_iter().flat_map(Face::edge_iter) }
}

impl Input for Solid {
    fn face_iter(&self) -> impl Iterator<Item = &Face> { self.boundaries().iter().flatten() }
}

impl Input for Shell {
    fn face_iter(&self) -> impl Iterator<Item = &Face> { self.iter() }
}

fn segment_distance(point: Point3, a: Point3, b: Point3) -> f64 {
    let delta = b - a;
    let u = if delta.magnitude2() > 0. {
        ((point - a).dot(delta) / delta.magnitude2()).clamp(0., 1.)
    } else {
        0.
    };
    point.distance(a + u * delta)
}

type SelectionStation = (Point3, f64, usize);

fn nearest_selection_station(point: Point3, points: &[Point3]) -> SelectionStation {
    let (index, distance) = points
        .windows(2)
        .enumerate()
        .map(|(i, p)| (i, segment_distance(point, p[0], p[1])))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    (point, distance, index)
}

fn selection_covers_chord(
    a: SelectionStation,
    b: SelectionStation,
    points: &[Point3],
    tol: f64,
) -> bool {
    let mut pending = vec![(a, b, 0)];
    while let Some((a, b, depth)) = pending.pop() {
        if !a.1.is_finite() || !b.1.is_finite() || a.1 > tol || b.1 > tol {
            return false;
        }
        // A segment capsule is convex. Otherwise the distance to the complete
        // polyline is 1-Lipschitz, giving a bound from both endpoint distances.
        if segment_distance(b.0, points[a.2], points[a.2 + 1]) <= tol
            || segment_distance(a.0, points[b.2], points[b.2 + 1]) <= tol
            || a.1 + b.1 + a.0.distance(b.0) <= 2. * tol
        {
            continue;
        }
        let middle = a.0 + (b.0 - a.0) * 0.5;
        if depth == 48 || middle == a.0 || middle == b.0 {
            return false;
        }
        let middle = nearest_selection_station(middle, points);
        pending.push((a, middle, depth + 1));
        pending.push((middle, b, depth + 1));
    }
    true
}

fn match_selection(input: &impl Input, selection: &Value) -> Result<Vec<Edge>, String> {
    let points = selection["points"]
        .as_array()
        .ok_or("Missing selection points")?
        .iter()
        .map(|p| {
            Ok(Point3::new(
                p[0].as_f64().ok_or("invalid x")?,
                p[1].as_f64().ok_or("invalid y")?,
                p[2].as_f64().ok_or("invalid z")?,
            ))
        })
        .collect::<Result<Vec<_>, String>>()?;
    match_edges(input.edge_iter().collect(), &points)
}

fn match_edges(edges: Vec<Edge>, points: &[Point3]) -> Result<Vec<Edge>, String> {
    if points.len() < 2 || !points.iter().all(|p| p.to_vec().is_finite()) {
        return Err("Insufficient or nonfinite selection points".into());
    }
    let mut seen = HashSet::new();
    let candidates: Vec<_> = edges
        .into_iter()
        .filter(|e| seen.insert(e.id()))
        .filter(|e| {
            let curve = e.oriented_curve();
            let (a, b) = curve.range_tuple();
            let (_, samples) = curve.parameter_division((a, b), TOL / 100.);
            let stations: Vec<_> = samples
                .into_iter()
                .map(|p| nearest_selection_station(p, points))
                .collect();
            stations
                .windows(2)
                .all(|p| selection_covers_chord(p[0], p[1], points, TOL * 0.09))
        })
        .collect();
    if candidates.is_empty() {
        return Err("No matching physical edge".into());
    }
    if !points.iter().all(|p| {
        candidates.iter().any(|e| {
            let curve = e.oriented_curve();
            let (a, b) = curve.range_tuple();
            curve
                .search_nearest_parameter(*p, None, 100)
                .is_some_and(|t| curve.subs(t.clamp(a, b)).distance(*p) <= TOL / 10.)
        })
    }) {
        return Err("Imported edges do not cover the complete physical selection".into());
    }
    for (i, edge) in candidates.iter().enumerate() {
        let curve = edge.oriented_curve();
        let (a, b) = curve.range_tuple();
        for other in candidates.iter().skip(i + 1) {
            let other = other.oriented_curve();
            let (c, d) = other.range_tuple();
            for station in 1..4 {
                let p = curve.subs(a + (b - a) * station as f64 / 4.);
                if other
                    .search_nearest_parameter(p, None, 100)
                    .is_some_and(|t| t > c && t < d && other.subs(t).distance(p) <= TOL / 10.)
                {
                    return Err("Ambiguous overlapping physical edges".into());
                }
            }
        }
    }
    Ok(candidates)
}

fn as_wire(edges: &[Edge]) -> Option<Wire> {
    let mut remaining = edges.to_vec();
    let start = remaining
        .iter()
        .position(|e| {
            [e.front(), e.back()].iter().any(|v| {
                remaining
                    .iter()
                    .filter(|e| e.front() == *v || e.back() == *v)
                    .count()
                    == 1
            })
        })
        .unwrap_or(0);
    let mut edge = remaining.get(start)?.clone();
    let degree = |v: &Vertex| {
        remaining
            .iter()
            .filter(|e| e.front() == v || e.back() == v)
            .count()
    };
    if degree(edge.front()) != 1 && degree(edge.back()) == 1 {
        edge.invert();
    }
    remaining.remove(start);
    let mut wire = wire![edge];
    while !remaining.is_empty() {
        let last = wire.back_vertex()?;
        let candidates: Vec<_> = remaining
            .iter()
            .enumerate()
            .filter(|(_, e)| e.front() == last || e.back() == last)
            .map(|(i, _)| i)
            .collect();
        if candidates.len() != 1 {
            return None;
        }
        let mut edge = remaining.remove(candidates[0]);
        if edge.front() != last {
            edge.invert();
        }
        wire.push_back(edge);
    }
    Some(wire)
}

fn captured_vector(value: &Value) -> Option<Vector3> {
    let values = value.as_array()?;
    if values.len() != 3 {
        return None;
    }
    let v = Vector3::new(
        values[0].as_f64()?,
        values[1].as_f64()?,
        values[2].as_f64()?,
    );
    v.is_finite().then_some(v)
}

fn longitudinal_cylinders(input: &impl Input, edge: &Edge) -> Option<[Option<f64>; 2]> {
    let Curve::Line(line) = edge.curve() else {
        return None;
    };
    let direction = (line.1 - line.0).normalize();
    if !direction.is_finite() {
        return None;
    }
    let adjacent: Vec<_> = input
        .face_iter()
        .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
        .map(|f| f.oriented_surface().elementary())
        .collect();
    if adjacent.len() != 2 {
        return None;
    }
    let mut radii = [None; 2];
    for (side, support) in adjacent.into_iter().enumerate() {
        match support?.0 {
            Elementary::Plane(plane) if plane.normal().dot(direction).abs() < 1e-8 => {}
            Elementary::Cylinder { axis, radius, .. }
                if direction.cross(axis).magnitude() < 1e-8 =>
            {
                radii[side] = Some(radius);
            }
            _ => return None,
        }
    }
    radii.iter().any(Option::is_some).then_some(radii)
}

fn parallel_cylinder_angle_chord(
    reference: &Face,
    other: &Face,
    edge: EdgeID,
    chord: f64,
    angle: f64,
) -> Option<f64> {
    let cylinder = |face: &Face| {
        let (
            Elementary::Cylinder {
                origin,
                axis,
                radius,
            },
            forward,
        ) = face.oriented_surface().elementary()?
        else {
            return None;
        };
        Some((origin, axis, radius, if forward { 1. } else { -1. }))
    };
    let (origin, axis, radius, orientation) = cylinder(reference)?;
    let (other_origin, other_axis, other_radius, other_orientation) = cylinder(other)?;
    let ratio = chord / (2. * radius);
    if !(ratio > 0. && ratio < std::f64::consts::FRAC_1_SQRT_2) {
        return None;
    }
    let boundary = reference.edge_iter().find(|e| e.id() == edge)?;
    let start = boundary.front().point();
    let spine = (boundary.back().point() - start).normalize();
    let radial = (start - origin - axis * (start - origin).dot(axis)).normalize();
    let other_radial =
        (start - other_origin - other_axis * (start - other_origin).dot(other_axis)).normalize();
    let normal = radial * orientation;
    let other_normal = other_radial * other_orientation;
    let sense = normal.cross(other_normal).dot(spine).signum();
    let inward = normal.cross(spine).normalize();
    let psi = 2. * ratio.asin();
    let contact_radial = radial * psi.cos() + inward * psi.sin();
    let contact = start + radius * (contact_radial - radial);
    let contact_normal = contact_radial * orientation;
    let direction = -contact_normal.cross(spine).normalize() * angle.cos()
        - sense * contact_normal * angle.sin();
    let offset = contact - other_origin - other_axis * (contact - other_origin).dot(other_axis);
    let direction = direction - other_axis * direction.dot(other_axis);
    let a = direction.magnitude2();
    let b = offset.dot(direction);
    let c = offset.magnitude2() - other_radius * other_radius;
    let discriminant = b * b - a * c;
    if !discriminant.is_finite() || discriminant <= 0. || a <= 0. {
        return None;
    }
    // The first forward intersection stays on the local bevel branch when both roots are positive.
    let parameter = [
        (-b - discriminant.sqrt()) / a,
        (-b + discriminant.sqrt()) / a,
    ]
    .into_iter()
    .filter(|t| t.is_finite() && *t > 0.)
    .min_by(f64::total_cmp)?;
    let point = contact + parameter * direction;
    let other_boundary = other.edge_iter().find(|e| e.id() == edge)?;
    let other_spine = (other_boundary.back().point() - other_boundary.front().point()).normalize();
    let inset = (point - start).dot(other_normal.cross(other_spine).normalize());
    let radial_projection = (point - other_origin).dot(other_radial);
    let distance = point.distance(start);
    (inset > 0.
        && radial_projection > 0.
        && distance.is_finite()
        && distance < std::f64::consts::SQRT_2 * other_radius)
        .then_some(distance)
}

fn longitudinal_cylinder_angle_setback(
    plane_face: &Face,
    cylinder_face: &Face,
    edge: EdgeID,
    chord: f64,
    angle: f64,
) -> Option<f64> {
    let (Elementary::Plane(plane), plane_forward) = plane_face.oriented_surface().elementary()?
    else {
        return None;
    };
    let (
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        },
        cylinder_forward,
    ) = cylinder_face.oriented_surface().elementary()?
    else {
        return None;
    };
    let ratio = chord / (2. * radius);
    if !(ratio > 0. && ratio < std::f64::consts::FRAC_1_SQRT_2) {
        return None;
    }
    let psi = 2. * ratio.asin();
    let boundary = cylinder_face.edge_iter().find(|e| e.id() == edge)?;
    let start = boundary.front().point();
    let spine = (boundary.back().point() - start).normalize();
    let radial = (start - origin - axis * (start - origin).dot(axis)).normalize();
    let orientation = if cylinder_forward { 1. } else { -1. };
    let inward = (radial * orientation).cross(spine).normalize();
    let contact_radial = radial * psi.cos() + inward * psi.sin();
    let contact = start + radius * (contact_radial - radial);
    let normal = contact_radial * orientation;
    let tangent = normal.cross(spine).normalize();
    // The angle belongs to the cylinder tangent at the new contact.
    let direction = -tangent * angle.cos() - normal * angle.sin();
    let plane_normal = plane.normal() * if plane_forward { 1. } else { -1. };
    let parameter = (start - contact).dot(plane_normal) / direction.dot(plane_normal);
    if !parameter.is_finite() || parameter <= 0. {
        return None;
    }
    let plane_boundary = plane_face.edge_iter().find(|e| e.id() == edge)?;
    let plane_spine = (plane_boundary.back().point() - plane_boundary.front().point()).normalize();
    let plane_inward = plane_normal.cross(plane_spine).normalize();
    let setback = (contact + parameter * direction - start).dot(plane_inward);
    (setback.is_finite() && setback > 0.).then_some(setback)
}

fn longitudinal_plane_angle_chord(
    plane_face: &Face,
    cylinder_face: &Face,
    edge: EdgeID,
    distance: f64,
    angle: f64,
) -> Option<f64> {
    let (Elementary::Plane(plane), plane_forward) = plane_face.oriented_surface().elementary()?
    else {
        return None;
    };
    let (
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        },
        cylinder_forward,
    ) = cylinder_face.oriented_surface().elementary()?
    else {
        return None;
    };
    let boundary = plane_face.edge_iter().find(|e| e.id() == edge)?;
    let start = boundary.front().point();
    let spine = (boundary.back().point() - start).normalize();
    let normal = plane.normal() * if plane_forward { 1. } else { -1. };
    let inward = normal.cross(spine).normalize();
    let p = start + distance * inward;
    let direction = -inward * angle.cos() - normal * angle.sin();
    let radial = p - origin - axis * (p - origin).dot(axis);
    let transverse = direction - axis * direction.dot(axis);
    let a = transverse.magnitude2();
    let b = radial.dot(transverse);
    let c = radial.magnitude2() - radius * radius;
    let discriminant = b * b - a * c;
    if a <= 0. || discriminant < 0. || !discriminant.is_finite() {
        return None;
    }
    let root = discriminant.sqrt();
    let parameter = [(-b - root) / a, (-b + root) / a]
        .into_iter()
        .filter(|t| t.is_finite() && *t > 0.)
        .min_by(f64::total_cmp)?;
    let contact = p + parameter * direction;
    let seed_radial = start - origin - axis * (start - origin).dot(axis);
    let contact_radial = contact - origin - axis * (contact - origin).dot(axis);
    let cylinder_boundary = cylinder_face.edge_iter().find(|e| e.id() == edge)?;
    let cylinder_spine =
        (cylinder_boundary.back().point() - cylinder_boundary.front().point()).normalize();
    let cylinder_normal = seed_radial.normalize() * if cylinder_forward { 1. } else { -1. };
    let cylinder_inward = cylinder_normal.cross(cylinder_spine);
    if contact_radial.dot(seed_radial) <= 0. || contact_radial.dot(cylinder_inward) <= 0. {
        return None;
    }
    let chord = contact.distance(start);
    (chord.is_finite() && chord > 0.).then_some(chord)
}

fn linear_chamfer_section(first: &Face, second: &Face) -> Option<(f64, f64)> {
    match (
        &first.oriented_surface().elementary(),
        &second.oriented_surface().elementary(),
    ) {
        (Some((Elementary::Plane(a), forward_a)), Some((Elementary::Plane(b), forward_b))) => {
            let a = a.normal() * if *forward_a { 1. } else { -1. };
            let b = b.normal() * if *forward_b { 1. } else { -1. };
            Some((-a.dot(b), a.cross(b).magnitude()))
        }
        (Some((Elementary::Plane(p), _)), Some((Elementary::Cylinder { axis, .. }, _)))
        | (Some((Elementary::Cylinder { axis, .. }, _)), Some((Elementary::Plane(p), _)))
            if p.normal().cross(*axis).magnitude() < 1e-8 =>
        {
            Some((0., 1.))
        }
        (
            Some((Elementary::Plane(p), plane_forward)),
            Some((
                Elementary::Cone {
                    axis, half_angle, ..
                },
                cone_forward,
            )),
        )
        | (
            Some((
                Elementary::Cone {
                    axis, half_angle, ..
                },
                cone_forward,
            )),
            Some((Elementary::Plane(p), plane_forward)),
        ) if p.normal().cross(*axis).magnitude() < 1e-8 => {
            let sign = if plane_forward == cone_forward {
                1.
            } else {
                -1.
            };
            Some((
                sign * p.normal().dot(*axis) * half_angle.0.sin(),
                half_angle.0.cos(),
            ))
        }
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum ChamferParameters {
    Distances([f64; 2]),
    Angle {
        distance: f64,
        radians: f64,
        reference: FaceID,
    },
}

fn chamfer_selection(
    input: &impl Input,
    selection: &[Value],
    native_contours: bool,
) -> Result<Vec<(Edge, ChamferParameters)>, Value> {
    let invalid = |reason: &str| json!({"status":"harness-error","error":reason});
    let unsupported = |reason: &str| json!({"status":"unhandled-intent","reason":reason});
    if selection.is_empty() {
        return Err(invalid("Missing chamfer selections"));
    }
    let mut selected = Vec::new();
    let mut assignments = std::collections::HashMap::new();
    for chosen in selection {
        let contour = if native_contours {
            let applied = chosen["native_applied"]
                .as_bool()
                .ok_or_else(|| invalid("Missing native chamfer assignment state"))?;
            let contour = chosen["contour_edges"]
                .as_array()
                .ok_or_else(|| invalid("Missing native chamfer contour scope"))?;
            if !applied {
                if !contour.is_empty()
                    || !matches!(
                        chosen["ignored_reason"].as_str(),
                        Some("already-selected" | "invalid-parameters" | "not-added")
                    )
                {
                    return Err(invalid("Contradictory ignored native chamfer assignment"));
                }
                if chosen["ignored_reason"] == "already-selected" {
                    let seed = match_selection(input, chosen)
                        .map_err(|error| json!({"status":"selection-unmatched","error":error}))?;
                    if seed.iter().any(|e| !assignments.contains_key(&e.id())) {
                        return Err(invalid(
                            "Ignored seed is not covered by an earlier native assignment",
                        ));
                    }
                }
                continue;
            }
            if contour.is_empty() || !chosen["ignored_reason"].is_null() {
                return Err(invalid(
                    "Empty or contradictory active native chamfer contour",
                ));
            }
            Some(contour)
        } else {
            None
        };
        let mode = chosen["mode"].as_str().unwrap_or("");
        let positive = |v: &Value| {
            v.as_f64()
                .filter(|v| v.is_finite() && *v > 0.)
                .ok_or_else(|| invalid("Invalid captured chamfer distance"))
        };
        let mut distances = match mode {
            "equal-distance" => [positive(&chosen["distance"])?; 2],
            "two-distances" => [
                positive(&chosen["distances"][0])?,
                positive(&chosen["distances"][1])?,
            ],
            "distance-angle" => {
                let d = positive(&chosen["distance"])?;
                let angle = chosen["angle_degrees"]
                    .as_f64()
                    .filter(|a| a.is_finite() && *a > 0. && *a < 90.)
                    .ok_or_else(|| invalid("Invalid captured chamfer angle"))?;
                [d, d * angle.to_radians().tan()]
            }
            _ => return Err(unsupported("Unsupported chamfer parameter mode")),
        };
        if distances.iter().any(|d| !d.is_finite() || *d <= 0.) {
            return Err(invalid("Invalid derived chamfer distance"));
        }
        enum Reference {
            Plane(Point3, Vector3),
            Cylinder(Point3, Vector3, f64),
            Cone(Point3, Vector3, f64),
            Sample(Point3, Vector3),
        }
        let reference = if mode == "equal-distance" {
            None
        } else {
            let plane = &chosen["reference_plane"];
            let cylinder = &chosen["reference_cylinder"];
            let cone = &chosen["reference_cone"];
            let sample = &chosen["reference_sample"];
            if [plane, cylinder, cone, sample]
                .iter()
                .filter(|value| !value.is_null())
                .count()
                > 1
            {
                return Err(invalid("Ambiguous captured reference surface"));
            }
            if !sample.is_null() {
                let (Some(point), Some(normal)) = (
                    captured_vector(&sample["point"]),
                    captured_vector(&sample["normal"]),
                ) else {
                    return Err(invalid("Invalid reference surface sample"));
                };
                if !normal.magnitude2().is_finite() || normal.magnitude2() < TOLERANCE * TOLERANCE {
                    return Err(invalid("Invalid reference surface normal"));
                }
                Some(Reference::Sample(
                    Point3::from_vec(point),
                    normal.normalize(),
                ))
            } else if !cone.is_null() {
                let apex = captured_vector(&cone["apex"]);
                let axis = captured_vector(&cone["axis"]);
                let angle = cone["half_angle_radians"]
                    .as_f64()
                    .filter(|a| a.is_finite() && *a > 0. && *a < std::f64::consts::FRAC_PI_2);
                let (Some(apex), Some(axis), Some(angle)) = (apex, axis, angle) else {
                    return Err(invalid("Invalid reference cone"));
                };
                if !axis.magnitude2().is_finite() || axis.magnitude2() < TOLERANCE * TOLERANCE {
                    return Err(invalid("Invalid reference cone axis"));
                }
                Some(Reference::Cone(
                    Point3::from_vec(apex),
                    axis.normalize(),
                    angle,
                ))
            } else if !cylinder.is_null() {
                let origin = captured_vector(&cylinder["origin"]);
                let axis = captured_vector(&cylinder["axis"]);
                let radius = cylinder["radius"]
                    .as_f64()
                    .filter(|r| r.is_finite() && *r > 0.);
                let (Some(origin), Some(axis), Some(radius)) = (origin, axis, radius) else {
                    return Err(invalid("Invalid reference cylinder"));
                };
                if !axis.magnitude2().is_finite() || axis.magnitude2() < TOLERANCE * TOLERANCE {
                    return Err(invalid("Invalid reference cylinder axis"));
                }
                Some(Reference::Cylinder(
                    Point3::from_vec(origin),
                    axis.normalize(),
                    radius,
                ))
            } else {
                let p = captured_vector(&plane["origin"]);
                let n = captured_vector(&plane["normal"]);
                let (Some(p), Some(n)) = (p, n) else {
                    return Err(unsupported(
                        "Face-dependent chamfers require a captured reference plane, cylinder or cone",
                    ));
                };
                if n.magnitude2() < TOLERANCE * TOLERANCE {
                    return Err(invalid("Invalid reference plane normal"));
                }
                Some(Reference::Plane(Point3::from_vec(p), n.normalize()))
            }
        };
        let seed = match_selection(input, chosen)
            .map_err(|error| json!({"status":"selection-unmatched","error":error}))?;
        let matched = if let Some(contour) = contour {
            let mut edges = Vec::new();
            let mut seen = HashSet::new();
            for member in contour {
                for edge in match_selection(input, member)
                    .map_err(|error| json!({"status":"selection-unmatched","error":error}))?
                {
                    if seen.insert(edge.id()) {
                        edges.push(edge);
                    }
                }
            }
            if seed.iter().any(|e| !seen.contains(&e.id())) {
                return Err(invalid("Native chamfer contour does not contain its seed"));
            }
            if as_wire(&edges).is_none() {
                return Err(
                    json!({"status":"selection-unmatched","error":"Native contour does not match one connected unbranched wire"}),
                );
            }
            edges
        } else {
            seed.clone()
        };
        let wire = as_wire(&matched);
        let reference_side = if let Some(reference) = reference {
            let wire = wire.as_ref().ok_or_else(|| {
                unsupported("Reference propagation requires one connected contour")
            })?;
            let mut reference_side = None;
            for seed in &seed {
                let edge = wire.iter().find(|e| e.id() == seed.id()).unwrap();
                let sides: Vec<_> = input
                    .face_iter()
                    .filter_map(|face| {
                        let boundary = face.edge_iter().find(|e| e.id() == edge.id())?;
                        let surface = face.oriented_surface();
                        let matches = if let Reference::Sample(point, normal) = &reference {
                            surface
                                .search_parameter(*point, None, 100)
                                .is_some_and(|(u, v)| {
                                    surface.normal(u, v).cross(*normal).magnitude() < 1e-6
                                })
                        } else {
                            let (surface, _) = surface.elementary()?;
                            match (&reference, surface) {
                                (Reference::Plane(origin, normal), Elementary::Plane(plane)) => {
                                    plane.normal().cross(*normal).magnitude() < 1e-8
                                        && (plane.origin() - origin).dot(*normal).abs() < TOL / 10.
                                }
                                (
                                    Reference::Cylinder(origin, axis, radius),
                                    Elementary::Cylinder {
                                        origin: actual_origin,
                                        axis: actual_axis,
                                        radius: actual_radius,
                                    },
                                ) => {
                                    actual_axis.cross(*axis).magnitude() < 1e-8
                                        && (actual_origin - origin).cross(*axis).magnitude()
                                            < TOL / 10.
                                        && (actual_radius - radius).abs() < TOL / 10.
                                }
                                (
                                    Reference::Cone(apex, axis, angle),
                                    Elementary::Cone {
                                        apex: actual_apex,
                                        axis: actual_axis,
                                        half_angle,
                                    },
                                ) => {
                                    (actual_axis - axis).magnitude() < 1e-8
                                        && actual_apex.distance(*apex) < TOL / 10.
                                        && (half_angle.0 - angle).abs() < 1e-8
                                }
                                _ => false,
                            }
                        };
                        matches.then_some(boundary.front() != edge.front())
                    })
                    .collect();
                let [side] = sides.as_slice() else {
                    return Err(
                        json!({"status":"selection-unmatched","error":"Reference surface does not uniquely match an adjacent seed face"}),
                    );
                };
                if reference_side
                    .replace(*side)
                    .is_some_and(|previous| previous != *side)
                {
                    return Err(unsupported("Seed pieces have inconsistent reference sides"));
                }
            }
            reference_side
        } else {
            None
        };
        let variable_angle = mode == "distance-angle"
            && matched.iter().any(|edge| {
                if longitudinal_cylinders(input, edge).is_some() {
                    return false;
                }
                let adjacent: Vec<_> = input
                    .face_iter()
                    .filter(|face| face.edge_iter().any(|e| e.id() == edge.id()))
                    .collect();
                let [first, second] = adjacent.as_slice() else {
                    return true;
                };
                linear_chamfer_section(first, second).is_none()
            });
        let requested = distances;
        for edge in matched {
            let longitudinal = longitudinal_cylinders(input, &edge);
            distances = requested;
            let mut angle_constraint = None;
            if let Some(reference_side) = reference_side {
                let oriented = wire
                    .as_ref()
                    .unwrap()
                    .iter()
                    .find(|e| e.id() == edge.id())
                    .unwrap();
                let adjacent: Vec<_> = input
                    .face_iter()
                    .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                    .collect();
                if adjacent.len() != 2 {
                    return Err(unsupported(
                        "Reference propagation requires two adjacent faces",
                    ));
                }
                let sides: Vec<_> = adjacent
                    .iter()
                    .enumerate()
                    .filter_map(|(index, face)| {
                        let boundary = face.edge_iter().find(|e| e.id() == edge.id()).unwrap();
                        ((boundary.front() != oriented.front()) == reference_side).then_some(index)
                    })
                    .collect();
                let [side] = sides.as_slice() else {
                    return Err(unsupported(
                        "Contour faces do not define unique oriented sides",
                    ));
                };
                let linear_section = linear_chamfer_section(adjacent[0], adjacent[1]);
                if mode == "distance-angle" {
                    let tangent = requested[1] / requested[0];
                    if variable_angle {
                        angle_constraint = Some(ChamferParameters::Angle {
                            distance: requested[0],
                            radians: tangent.atan(),
                            reference: adjacent[*side].id(),
                        });
                    } else if let Some((cos_beta, sin_beta)) = linear_section {
                        // Sine rule in the corner section: d1 = d0 sin(alpha) / sin(beta + alpha).
                        let denominator = sin_beta + cos_beta * tangent;
                        if sin_beta <= 1e-12 || denominator <= 1e-12 {
                            return Err(invalid(
                                "Chamfer angle has no finite positive setback on these supports",
                            ));
                        }
                        distances[1] = requested[1] / denominator;
                    } else if let Some(radii) = longitudinal {
                        distances[1] = if radii.iter().all(Option::is_some) {
                            parallel_cylinder_angle_chord(
                                adjacent[*side],
                                adjacent[1 - *side],
                                edge.id(),
                                requested[0],
                                tangent.atan(),
                            )
                        } else {
                            let cylinder = usize::from(radii[0].is_none());
                            if *side == cylinder {
                                longitudinal_cylinder_angle_setback(
                                    adjacent[1 - cylinder],
                                    adjacent[cylinder],
                                    edge.id(),
                                    requested[0],
                                    tangent.atan(),
                                )
                            } else {
                                longitudinal_plane_angle_chord(
                                    adjacent[*side],
                                    adjacent[cylinder],
                                    edge.id(),
                                    requested[0],
                                    tangent.atan(),
                                )
                            }
                        }
                        .ok_or_else(|| {
                            unsupported("Longitudinal angle has no supported local contact")
                        })?;
                    } else {
                        angle_constraint = Some(ChamferParameters::Angle {
                            distance: requested[0],
                            radians: tangent.atan(),
                            reference: adjacent[*side].id(),
                        });
                    }
                    if !distances[1].is_finite() || distances[1] <= 0. {
                        return Err(invalid("Invalid derived chamfer distance"));
                    }
                }
                if *side == 1 {
                    distances.swap(0, 1);
                }
            }
            if let Some(radii) = longitudinal.filter(|_| angle_constraint.is_none()) {
                for (side, radius) in radii.into_iter().enumerate() {
                    let Some(radius) = radius else { continue };
                    let ratio = distances[side] / radius / 2.;
                    if !(ratio > 0. && ratio < std::f64::consts::FRAC_1_SQRT_2) {
                        return Err(unsupported(
                            "Cylinder chord exceeds the local tangent-projection branch",
                        ));
                    }
                    // OCCT measures a chord; the kernel projects a tangent offset onto the cylinder.
                    distances[side] = radius * (2. * ratio.asin()).tan();
                    if !distances[side].is_finite() || distances[side] <= 0. {
                        return Err(unsupported("Cylinder chord has no finite tangent offset"));
                    }
                }
            }
            let parameters = angle_constraint.unwrap_or(ChamferParameters::Distances(distances));
            if let Some(previous) = assignments.insert(edge.id(), parameters) {
                if previous != parameters {
                    return Err(invalid(
                        "Conflicting chamfer distances for the same physical edge",
                    ));
                }
            } else {
                selected.push((edge, parameters));
            }
        }
    }
    if selected.is_empty() {
        return Err(unsupported("No native-effective chamfer selections"));
    }
    Ok(selected)
}

/// The reference face, distance and angle in radians, if they are the same along the wire.
fn angle_request(
    input: &impl Input,
    selected: &[(Edge, ChamferParameters)],
    wire: &Wire,
) -> Option<(FaceID, f64, f64)> {
    let mut request: Option<(f64, f64, bool, FaceID)> = None;
    for (edge, parameters) in selected {
        let ChamferParameters::Angle {
            distance,
            radians,
            reference,
        } = *parameters
        else {
            return None;
        };
        let face = input.face_iter().find(|f| f.id() == reference)?;
        let boundary = face.edge_iter().find(|e| e.id() == edge.id())?;
        let oriented = wire.iter().find(|e| e.id() == edge.id())?;
        let side = boundary.front() != oriented.front();
        if let Some((d, angle, previous, _)) = request {
            if (distance - d).abs() > 1e-12 * d
                || (radians - angle).abs() > 1e-12 * angle
                || side != previous
            {
                return None;
            }
        } else {
            request = Some((distance, radians, side, reference));
        }
    }
    request.map(|(distance, radians, _, reference)| (reference, distance, radians))
}

fn chamfer_angle_wire(
    input: &Solid,
    selected: &[(Edge, ChamferParameters)],
) -> Result<BlendResult, truck_base::diagnostics::Diagnostic> {
    use truck_base::diagnostics::{Code, Diagnostic};
    let edges: Vec<_> = selected.iter().map(|(edge, _)| edge.clone()).collect();
    let request = as_wire(&edges).and_then(|wire| {
        let request = angle_request(input, selected, &wire)?;
        Some((wire, request))
    });
    let (wire, (reference, distance, radians)) = request.ok_or_else(|| {
        Diagnostic::new(
            Code::UnsupportedTopology,
            "chamfer_solid_along_wire_angle",
            "validate_wire",
        )
    })?;
    try_chamfer_solid_along_wire_angle(input, &wire, reference, distance, Rad(radians), TOL)
}

/// The edges with constant distances, first the one on the first face of the input that holds them.
fn assignments(selected: &[(Edge, ChamferParameters)]) -> Vec<(EdgeID, [f64; 2])> {
    let distances = |(edge, parameters): &(Edge, ChamferParameters)| match parameters {
        ChamferParameters::Distances(distances) => Some((edge.id(), *distances)),
        ChamferParameters::Angle { .. } => None,
    };
    selected.iter().filter_map(distances).collect()
}

/// Whether the captured distances are chords in normal sections of curved supports.
fn measures_normal_sections(input: &impl Input, selection: &[Value], edges: &[Edge]) -> bool {
    selection.iter().all(|s| s["mode"] == "two-distances")
        && edges.iter().all(|edge| {
            longitudinal_cylinders(input, edge).is_none()
                && input.face_iter().any(|face| {
                    face.edge_iter().any(|e| e.id() == edge.id())
                        && face.oriented_surface().elementary().is_none()
                })
        })
}

/// The distances along and against the wire, if they are the same for all its edges.
fn wire_distances(
    input: &impl Input,
    wire: &Wire,
    assignments: &[(EdgeID, [f64; 2])],
) -> Option<[f64; 2]> {
    let ordered: Vec<_> = wire
        .iter()
        .map(|edge| {
            let mut distances = assignments.iter().find(|(id, _)| *id == edge.id())?.1;
            let boundary = input
                .face_iter()
                .find_map(|face| face.edge_iter().find(|e| e.id() == edge.id()))?;
            if boundary.front() != edge.front() {
                distances.swap(0, 1);
            }
            Some(distances)
        })
        .collect::<Option<_>>()?;
    let [d0, d1] = *ordered.first()?;
    ordered
        .iter()
        .all(|d| (d[0] - d0).abs() <= 1e-12 * d0 && (d[1] - d1).abs() <= 1e-12 * d1)
        .then_some([d0, d1])
}

#[cfg(test)]
fn chamfer_distance_selection(
    input: &Solid,
    selection: &[Value],
    native_contours: bool,
) -> Result<Vec<(Edge, [f64; 2])>, Value> {
    chamfer_selection(input, selection, native_contours).map(|selected| {
        selected
            .into_iter()
            .map(|(edge, parameters)| {
                let ChamferParameters::Distances(distances) = parameters else {
                    panic!("expected constant distance assignments")
                };
                (edge, distances)
            })
            .collect()
    })
}

fn fillet_contour_selection(input: &impl Input, task: &Value) -> Result<Vec<(Edge, f64)>, Value> {
    let invalid = |reason: &str| json!({"status":"harness-error","error":reason});
    let unsupported = |reason: &str| json!({"status":"unhandled-intent","reason":reason});
    let config = task["native_settings"]
        .as_object()
        .ok_or_else(|| invalid("Missing native fillet settings"))?;
    for key in [
        "angular_tolerance",
        "spine_tolerance",
        "parametric_tolerance",
        "approximation_3d_tolerance",
        "deflection",
        "continuity_angle",
    ] {
        if !config
            .get(key)
            .and_then(Value::as_f64)
            .is_some_and(f64::is_finite)
        {
            return Err(invalid("Invalid native fillet tolerance"));
        }
    }
    if !matches!(
        config.get("continuity").and_then(Value::as_str),
        Some("C0" | "C1" | "C2")
    ) {
        return Err(invalid("Invalid native fillet continuity"));
    }
    if config["continuity"] != "C1" {
        return Err(unsupported(
            "Native fillet approximation continuity is not supported",
        ));
    }
    match config.get("representation").and_then(Value::as_str) {
        Some("rational") => {}
        Some("quasi-angular" | "polynomial") => {
            return Err(unsupported("Native fillet representation is not supported"))
        }
        _ => return Err(invalid("Invalid native fillet representation")),
    }
    let contours = task["contours"]
        .as_array()
        .ok_or_else(|| invalid("Missing native fillet contours"))?;
    let seeds = task["selection"]
        .as_array()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| invalid("Missing fillet selections"))?;
    let mut selected = Vec::new();
    let mut owners = std::collections::HashMap::new();
    let mut indices = HashSet::new();
    for contour in contours {
        let index = contour["index"]
            .as_u64()
            .filter(|i| *i > 0)
            .ok_or_else(|| invalid("Invalid native fillet contour index"))?;
        if !indices.insert(index) {
            return Err(invalid("Duplicate native fillet contour index"));
        }
        let law = contour
            .get("constant_radius")
            .ok_or_else(|| invalid("Missing native fillet radius law"))?;
        if law.is_null() {
            return Err(unsupported(
                "Variable-radius native fillet contours are not supported",
            ));
        }
        let radius = law
            .as_f64()
            .filter(|r| r.is_finite())
            .ok_or_else(|| invalid("Invalid native fillet radius law"))?;
        if radius <= 0. {
            return Err(unsupported("Nonpositive effective native fillet radius"));
        }
        let members = contour["edges"]
            .as_array()
            .filter(|e| !e.is_empty())
            .ok_or_else(|| invalid("Empty native fillet contour"))?;
        let mut edges = Vec::new();
        for member in members {
            for edge in match_selection(input, member)
                .map_err(|error| json!({"status":"selection-unmatched","error":error}))?
            {
                if let Some(previous) = owners.insert(edge.id(), index) {
                    if previous != index {
                        return Err(invalid(
                            "Physical edge belongs to multiple native fillet contours",
                        ));
                    }
                } else {
                    selected.push((edge.clone(), radius));
                    edges.push(edge);
                }
            }
        }
        if as_wire(&edges).is_none() {
            return Err(
                json!({"status":"selection-unmatched","error":"Native fillet contour does not match one connected unbranched wire"}),
            );
        }
    }
    let mut used = HashSet::new();
    for seed in seeds {
        if !seed["radius"].as_f64().is_some_and(f64::is_finite) {
            return Err(invalid("Invalid captured fillet seed radius"));
        }
        let index = seed["contour_index"]
            .as_u64()
            .ok_or_else(|| invalid("Missing native fillet seed contour index"))?;
        if index != 0 && !indices.contains(&index) {
            return Err(invalid("Fillet seed refers to a missing native contour"));
        }
        let matched = match_selection(input, seed)
            .map_err(|error| json!({"status":"selection-unmatched","error":error}))?;
        if matched
            .iter()
            .any(|e| owners.get(&e.id()).copied().unwrap_or(0) != index)
        {
            return Err(invalid("Native fillet contour does not contain its seed"));
        }
        if index != 0 {
            used.insert(index);
        }
    }
    if used != indices {
        return Err(invalid("Native fillet contour has no selected seed"));
    }
    if selected.is_empty() {
        return Err(unsupported("No native-effective fillet selections"));
    }
    Ok(selected)
}

#[cfg(test)]
fn replay(prefix: &str, stage: &Cell<&'static str>) -> Result<Value, String> {
    replay_with_preferences(prefix, stage, None)
}

#[cfg(test)]
fn replay_with_preferences(
    prefix: &str,
    stage: &Cell<&'static str>,
    preference_path: Option<&str>,
) -> Result<Value, String> {
    replay_input(prefix, stage, preference_path, false)
}

fn replay_input(
    prefix: &str,
    stage: &Cell<&'static str>,
    preference_path: Option<&str>,
    shell: bool,
) -> Result<Value, String> {
    let task: Value = serde_json::from_str(
        &std::fs::read_to_string(format!("{prefix}.input.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if task["operation"] != "fillet" && task["operation"] != "chamfer" {
        return Ok(json!({"status":"unhandled-intent","reason":"Unsupported captured operation"}));
    }
    let schema = match task.get("schema_version") {
        None => 1,
        Some(value) => value.as_u64().ok_or("Invalid capture schema version")?,
    };
    let scope = match (task["operation"].as_str(), schema) {
        (Some("chamfer"), 2) | (Some("fillet"), 3) => "native-contours",
        (Some("fillet" | "chamfer"), 1) => "seed-only",
        _ => {
            return Ok(
                json!({"status":"harness-error","error":"Unsupported capture schema version"}),
            )
        }
    };
    let step_tol = if task["operation"] == "chamfer" {
        CHAMFER_STEP_TOL
    } else {
        TOL / 20.
    };
    let preference_file: Option<Value> = preference_path
        .map(|path| {
            serde_json::from_str(&std::fs::read_to_string(path).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())
        })
        .transpose()?;
    if let Some(record) = &preference_file {
        let step =
            std::fs::read_to_string(format!("{prefix}.input.step")).map_err(|e| e.to_string())?;
        if record["input_step"].as_str() != Some(step.as_str())
            || record["input_json"].as_str()
                != Some(
                    std::fs::read_to_string(format!("{prefix}.input.json"))
                        .map_err(|e| e.to_string())?
                        .as_str(),
                )
        {
            return Err("Preference input identity mismatch".into());
        }
        if task["operation"] != "chamfer" {
            return Err("Preferences require chamfer".into());
        }
    }
    let mut report = if shell {
        replay_shell::replay(prefix, stage, &task, schema, step_tol)?
    } else {
        replay_task(
            prefix,
            stage,
            &task,
            schema,
            step_tol,
            preference_file.as_ref(),
        )?
    };
    report["explicit_corner_preferences"] = json!(preference_file.is_some());
    report["selection_scope"] = json!(scope);
    report["step_fitting_tolerance"] = json!(step_tol);
    Ok(report)
}

fn resolve_corner_preferences(
    input: &Solid,
    record: &Value,
) -> Result<Vec<ChamferCornerPreference>, String> {
    let records = record["preferences"]
        .as_array()
        .ok_or("Missing preferences")?;
    if records.is_empty() {
        return Err("Empty preference annotation".into());
    }
    records
        .iter()
        .map(|item| {
            let p = &item["vertex"];
            let point = Point3::new(
                p[0].as_f64().ok_or("Invalid vertex x")?,
                p[1].as_f64().ok_or("Invalid vertex y")?,
                p[2].as_f64().ok_or("Invalid vertex z")?,
            );
            if !point.to_vec().is_finite() {
                return Err("Nonfinite preference vertex".into());
            }
            let mut seen = HashSet::new();
            let vertices: Vec<_> = input
                .vertex_iter()
                .filter(|v| seen.insert(v.id()) && v.point().distance(point) <= TOL / 100.)
                .collect();
            if vertices.len() != 1 {
                return Err("Preference vertex must resolve uniquely".into());
            }
            let edges = match_selection(input, &item["edge"])?;
            if edges.len() != 1 {
                return Err("Preference edge must resolve uniquely".into());
            }
            Ok(ChamferCornerPreference {
                vertex: vertices[0].id(),
                edge: edges[0].id(),
            })
        })
        .collect()
}

fn replay_task(
    prefix: &str,
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
    step_tol: f64,
    preference_file: Option<&Value>,
) -> Result<Value, String> {
    stage.set("import-and-preprocess");
    let (input, repairs) = match read_step(&format!("{prefix}.input.step"), Some(INPUT_BUDGET)) {
        Ok(imported) => imported,
        Err(error) => return Ok(json!({"status":"input-import-failed","error":error})),
    };
    let mut report = blend(
        prefix,
        stage,
        task,
        schema,
        step_tol,
        preference_file,
        input,
    )?;
    report["input_repairs"] = json!(repairs);
    Ok(report)
}

fn blend(
    prefix: &str,
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
    step_tol: f64,
    preference_file: Option<&Value>,
    input: Solid,
) -> Result<Value, String> {
    stage.set("input-consistency");
    if !input.is_geometric_consistent() {
        return Ok(json!({"status":"input-inconsistent"}));
    }
    let preferences = preference_file
        .map(|record| resolve_corner_preferences(&input, record))
        .transpose()?
        .unwrap_or_default();
    let before = serde_json::to_string(&input.compress()).map_err(|e| e.to_string())?;
    let Blended {
        selected,
        result,
        attempt_errors,
    } = match select_and_blend(stage, task, schema, &preferences, &input)? {
        Ok(blended) => blended,
        Err(report) => return Ok(report),
    };
    let unchanged =
        before == serde_json::to_string(&input.compress()).map_err(|e| e.to_string())?;
    let result = match result {
        Ok(result) => result,
        Err(error) => {
            return Ok(
                json!({"status":"operation-failed","code":format!("{:?}",error.code),"error":error.to_string(),"input_unchanged":unchanged,"selected_edges":selected,"attempt_errors":attempt_errors}),
            )
        }
    };
    stage.set("mesh");
    let mut mesh = result.solid.triangulation(TOL).to_polygon();
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    stage.set("step-export");
    let prepared = prepare_for_step(&result.solid.compress(), step_tol);
    if let Some(prepared) = &prepared {
        let design = StepDesign::from_model(StepModel::from(prepared));
        std::fs::write(
            format!("{prefix}.truck.step"),
            StepDisplay::new(Default::default(), design).to_string(),
        )
        .map_err(|e| e.to_string())?;
    }
    stage.set("output-consistency");
    Ok(
        json!({"status":"operation-succeeded","input_unchanged":unchanged,
        "geometry_consistent":result.solid.is_geometric_consistent(),
        "mesh_closed":mesh.shell_condition()==ShellCondition::Closed,
        "mesh_volume":mesh.volume(),"step_prepared":prepared.is_some(),"selected_edges":selected,"attempt_errors":attempt_errors}),
    )
}

/// The outcome of the operation on a solid.
struct Blended {
    selected: usize,
    result: Result<BlendResult, truck_base::diagnostics::Diagnostic>,
    attempt_errors: Vec<Value>,
}

/// Blends the captured selection, or reports why it does not reach an operation.
fn select_and_blend(
    stage: &Cell<&'static str>,
    task: &Value,
    schema: u64,
    preferences: &[ChamferCornerPreference],
    input: &Solid,
) -> Result<Result<Blended, Value>, String> {
    let selection = task["selection"].as_array().ok_or("Missing selection")?;
    let mut attempt_errors = Vec::new();
    let (ids, result) = if task["operation"] == "chamfer" {
        stage.set("physical-selection");
        let selected = match chamfer_selection(input, selection, schema == 2) {
            Ok(selected) => selected,
            Err(report) => return Ok(Err(report)),
        };
        stage.set("blend");
        let angle_result = selected
            .iter()
            .any(|(_, parameters)| matches!(parameters, ChamferParameters::Angle { .. }))
            .then(|| chamfer_angle_wire(input, &selected));
        let assignments = assignments(&selected);
        let edges: Vec<_> = selected.into_iter().map(|(e, _)| e).collect();
        let ids: Vec<_> = edges.iter().map(|e| e.id()).collect();
        stage.set("blend");
        let normal_section = measures_normal_sections(input, selection, &edges);
        let result = if !preferences.is_empty() {
            if assignments.len() != edges.len() {
                return Err("Preferences require distance chamfers".into());
            }
            try_chamfer_solid_edges_with_distances(input, &assignments, preferences, TOL)
        } else if let Some(result) = angle_result {
            result
        } else {
            (if normal_section {
                Err(truck_base::diagnostics::Diagnostic::new(
                    truck_base::diagnostics::Code::UnsupportedTopology,
                    "chamfer_solid_along_wire",
                    "validate_wire",
                ))
            } else {
                try_chamfer_solid_edges_with_distances(input, &assignments, &[], TOL)
            })
            .or_else(|error| {
                if let Some(wire) = as_wire(&edges) {
                    if let Some([d0, d1]) = wire_distances(input, &wire, &assignments) {
                        return if normal_section {
                            try_chamfer_solid_along_wire_chord(input, &wire, d0, d1, TOL)
                        } else {
                            try_chamfer_solid_along_wire(input, &wire, d0, d1, TOL)
                        };
                    }
                }
                Err(error)
            })
        };
        (ids, result)
    } else {
        stage.set("physical-selection");
        let (edges, selected) = if schema == 3 {
            let assignments = match fillet_contour_selection(input, task) {
                Ok(selected) => selected,
                Err(report) => return Ok(Err(report)),
            };
            let selected = assignments
                .iter()
                .map(|(e, radius)| (e.id(), *radius))
                .collect::<Vec<_>>();
            let edges = assignments.into_iter().map(|(e, _)| e).collect::<Vec<_>>();
            (edges, selected)
        } else {
            let radius = selection
                .first()
                .and_then(|s| s["radius"].as_f64())
                .ok_or("Missing radius")?;
            if !radius.is_finite() || radius <= 0. {
                return Err("Invalid captured radius".into());
            }
            let mut edges = Vec::new();
            let mut selected = Vec::new();
            let mut radii = std::collections::HashMap::new();
            stage.set("physical-selection");
            for chosen in selection {
                let chosen_radius = chosen["radius"].as_f64().ok_or("Missing radius")?;
                if !chosen_radius.is_finite() || chosen_radius <= 0. {
                    return Err("Invalid captured radius".into());
                }
                match match_selection(input, chosen) {
                    Ok(matched) => {
                        for edge in matched {
                            if let Some(previous) = radii.insert(edge.id(), chosen_radius) {
                                if previous != chosen_radius {
                                    return Err(
                                        "Conflicting radii for the same physical edge".into()
                                    );
                                }
                            } else {
                                selected.push((edge.id(), chosen_radius));
                                edges.push(edge);
                            }
                        }
                    }
                    Err(error) => {
                        return Ok(Err(json!({"status":"selection-unmatched","error":error})))
                    }
                }
            }
            (edges, selected)
        };
        let radius = selected[0].1;
        let ids: Vec<_> = edges.iter().map(|e| e.id()).collect();
        let equal = selected.iter().all(|&(_, r)| r == radius);
        stage.set("blend");
        let result = fillet_with_fallback(
            try_fillet_solid_edges_with_radii(input, &selected, TOL),
            || {
                equal
                    .then(|| as_wire(&edges))
                    .flatten()
                    .map(|wire| try_fillet_solid_along_wire(input, &wire, radius, TOL))
            },
            &mut attempt_errors,
        );
        (ids, result)
    };
    Ok(Ok(Blended {
        selected: ids.len(),
        result,
        attempt_errors,
    }))
}

fn fillet_with_fallback<T>(
    first: Result<T, truck_base::diagnostics::Diagnostic>,
    fallback: impl FnOnce() -> Option<Result<T, truck_base::diagnostics::Diagnostic>>,
    errors: &mut Vec<Value>,
) -> Result<T, truck_base::diagnostics::Diagnostic> {
    first.or_else(|error| {
        errors.push(json!({"attempt":"multi-edge", "code":format!("{:?}", error.code), "error":error.to_string()}));
        match fallback() {
            Some(result) => result.inspect_err(|error| {
                errors.push(json!({"attempt":"along-wire", "code":format!("{:?}", error.code), "error":error.to_string()}));
            }),
            None => Err(error),
        }
    })
}

fn main() {
    let mut args = std::env::args().skip(1);
    let usage = "usage: replay_occt_blend captured-prefix [preferences.json | --shell]";
    let prefix = args.next().expect(usage);
    let option = args.next();
    let shell = option.as_deref() == Some("--shell");
    let preferences = option.filter(|_| !shell);
    let stage = Cell::new("read-intent");
    let result = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        replay_input(&prefix, &stage, preferences.as_deref(), shell)
    })) {
        Ok(Ok(value)) => value,
        Ok(Err(error)) => json!({"status":"harness-error","error":error}),
        Err(_) => json!({"status":"panic"}),
    };
    let report = json!({"schema_version":1,"tolerance":TOL,"comparison":"unverified","stage":stage.get(),"result":result});
    std::fs::write(
        Path::new(&format!("{prefix}.truck.json")),
        serde_json::to_string_pretty(&report).unwrap(),
    )
    .unwrap();
    println!("{report}");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fillet_replay_keeps_both_attempt_errors() {
        use truck_base::diagnostics::{Code, Diagnostic};
        let first = Diagnostic::new(Code::UnsupportedGeometry, "replay", "first attempt");
        let fallback = Diagnostic::new(Code::InvalidParameter, "replay", "not tangent continuous");
        let mut errors = Vec::new();
        let result = fillet_with_fallback::<()>(Err(first), || Some(Err(fallback)), &mut errors);
        assert_eq!(result.unwrap_err().code, Code::InvalidParameter);
        let report: Value = serde_json::from_str(&serde_json::to_string(&errors).unwrap()).unwrap();
        assert_eq!(report.as_array().unwrap().len(), 2);
        assert_eq!(report[0]["attempt"], "multi-edge");
        assert_eq!(report[0]["code"], "UnsupportedGeometry");
        assert!(report[0]["error"]
            .as_str()
            .unwrap()
            .contains("first attempt"));
        assert_eq!(report[1]["attempt"], "along-wire");
        assert_eq!(report[1]["code"], "InvalidParameter");
        assert!(report[1]["error"]
            .as_str()
            .unwrap()
            .contains("not tangent continuous"));
        let mut errors = Vec::new();
        assert!(
            fillet_with_fallback(Ok(()), || panic!("unexpected fallback"), &mut errors).is_ok()
        );
        assert!(errors.is_empty());
        let first = Diagnostic::new(Code::UnsupportedGeometry, "replay", "first attempt");
        assert!(fillet_with_fallback::<()>(Err(first), || None, &mut errors).is_err());
        assert_eq!(errors.len(), 1);
        let first = Diagnostic::new(Code::UnsupportedGeometry, "replay", "first attempt");
        errors.clear();
        assert!(fillet_with_fallback(Err(first), || Some(Ok(())), &mut errors).is_ok());
        assert_eq!(errors.len(), 1);
    }

    #[test]
    fn physical_selection_accepts_split_edges_and_ignores_order() {
        let vertices: Vec<_> = (0..=2)
            .map(|x| builder::vertex(Point3::new(x as f64, 0., 0.)))
            .collect();
        let first = builder::line(&vertices[0], &vertices[1]);
        let second = builder::line(&vertices[1], &vertices[2]);
        let selected = match_edges(
            vec![second.inverse(), first.clone(), first.inverse()],
            &[vertices[0].point(), vertices[2].point()],
        )
        .unwrap();
        assert_eq!(selected.len(), 2);
        let wire = as_wire(&selected).unwrap();
        assert!(wire.is_continuous());
        assert_eq!(wire.len(), 2);
    }

    #[test]
    fn physical_selection_rejects_incomplete_and_ambiguous_matches() {
        let a = builder::vertex(Point3::origin());
        let b = builder::vertex(Point3::new(2., 0., 0.));
        let middle = builder::vertex(Point3::new(1., 0., 0.));
        assert!(
            match_edges(vec![builder::line(&a, &middle)], &[a.point(), b.point()])
                .unwrap_err()
                .contains("complete")
        );
        assert!(match_edges(
            vec![builder::line(&a, &b), builder::line(&a, &b)],
            &[a.point(), b.point()],
        )
        .unwrap_err()
        .contains("Ambiguous"));
        assert!(match_edges(
            vec![builder::line(&a, &b)],
            &[a.point(), Point3::new(f64::NAN, 0., 0.)]
        )
        .is_err());
    }

    #[test]
    fn wire_route_rejects_branches_and_disconnected_selection() {
        let center = builder::vertex(Point3::origin());
        let tips: Vec<_> = [Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z()]
            .into_iter()
            .map(|v| builder::vertex(Point3::from_vec(v)))
            .collect();
        let star: Vec<_> = tips.iter().map(|v| builder::line(&center, v)).collect();
        assert!(as_wire(&star).is_none());
        let detached = builder::line(
            &builder::vertex(Point3::new(3., 0., 0.)),
            &builder::vertex(Point3::new(4., 0., 0.)),
        );
        assert!(as_wire(&[star[0].clone(), detached]).is_none());
    }
}

#[cfg(test)]
mod curved_selection_tests {
    use super::*;

    #[test]
    fn curved_selection_excludes_the_straight_chord_between_its_endpoints() {
        let curve = Curve::BSplineCurve(BSplineCurve::new(
            KnotVec::bezier_knot(2),
            vec![
                Point3::new(1., -2., 0.),
                Point3::new(-1., 0., 0.),
                Point3::new(1., 2., 0.),
            ],
        ));
        let a = builder::vertex(curve.front());
        let b = builder::vertex(curve.back());
        let points = curve.parameter_division(curve.range_tuple(), TOL / 1000.).1;
        let arc = Edge::new(&a, &b, curve);
        let selected = match_edges(vec![builder::line(&a, &b), arc.inverse()], &points).unwrap();
        assert_eq!(selected.len(), 1);
        assert_eq!(selected[0].id(), arc.id());
        assert!(!as_wire(&selected).unwrap().is_cyclic());
    }

    #[test]
    fn matching_endpoints_and_midpoint_do_not_establish_physical_coverage() {
        let points = vec![
            Point3::new(0., 0., 0.),
            Point3::new(2., 1., 0.),
            Point3::new(5., 0., 0.),
            Point3::new(8., -1., 0.),
            Point3::new(10., 0., 0.),
        ];
        let curve = Curve::BSplineCurve(BSplineCurve::new(
            KnotVec::uniform_knot(1, 4),
            points.clone(),
        ));
        let a = builder::vertex(curve.front());
        let b = builder::vertex(curve.back());
        let bent = Edge::new(&a, &b, curve);
        let selected = match_edges(vec![builder::line(&a, &b), bent.clone()], &points).unwrap();
        assert_eq!(selected.len(), 1);
        assert_eq!(selected[0].id(), bent.id());
    }
}

#[cfg(test)]
#[path = "../tests/fixtures/unequal-radii/model.rs"]
mod unequal_fixture;

#[cfg(test)]
mod unequal_radius_tests {
    use super::*;

    fn check(name: &str) {
        let case = unequal_fixture::case(name);
        let directory = std::env::temp_dir().join(format!(
            "truck-unequal-replay-{}-{name}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(format!("{prefix}.input.step"), case.step).unwrap();
        let selection: Vec<_> = case
            .edges
            .iter()
            .map(|(a, b, r)| json!({"radius":r,"points":[[a.x,a.y,a.z],[b.x,b.y,b.z]]}))
            .collect();
        let task = json!({"operation":"fillet","selection":selection});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert!(
            (result["mesh_volume"].as_f64().unwrap() - case.volume).abs() < 0.001 * case.volume
        );
        assert_eq!(
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
            case.step
        );
        let mut duplicate = task.clone();
        let same = duplicate["selection"][0].clone();
        duplicate["selection"].as_array_mut().unwrap().push(same);
        std::fs::write(format!("{prefix}.input.json"), duplicate.to_string()).unwrap();
        assert_eq!(replay(prefix, &Cell::new("start")).unwrap(), result);
        duplicate["selection"][2]["radius"] = json!(case.edges[0].2 + 1.);
        std::fs::write(format!("{prefix}.input.json"), duplicate.to_string()).unwrap();
        assert!(replay(prefix, &Cell::new("start"))
            .unwrap_err()
            .contains("Conflicting radii"));
        let mut invalid = task;
        invalid["selection"][1]["radius"] = json!(0.);
        std::fs::write(format!("{prefix}.input.json"), invalid.to_string()).unwrap();
        assert!(replay(prefix, &Cell::new("start"))
            .unwrap_err()
            .contains("Invalid captured radius"));
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn unequal_box_radii_reach_the_solid_solver() { check("A2"); }
    #[test]
    fn unequal_wedge_radii_reach_the_solid_solver() { check("B5"); }
    #[test]
    fn unequal_cylindrical_lip_radii_reach_the_solid_solver() { check("C4"); }
}

#[cfg(test)]
#[path = "../tests/common/mod.rs"]
mod replay_common;

#[cfg(test)]
mod chamfer_replay_tests {
    use super::*;

    fn check(name: &str, parameters: Value, d0: f64, d1: f64) {
        let directory = std::env::temp_dir().join(format!(
            "truck-chamfer-replay-{}-{name}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let step = unequal_fixture::case("A2").step;
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        let mut chosen = parameters;
        chosen["points"] = json!([[0., 0., 30.], [10., 0., 30.]]);
        let task = json!({"operation":"chamfer","selection":[chosen.clone()]});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert!((result["mesh_volume"].as_f64().unwrap() - (6000. - 5. * d0 * d1)).abs() < 1e-6);
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, 6000. - 5. * d0 * d1, &[0], TOL);
        replay_common::blend::assert_step(&output, 6000. - 5. * d0 * d1, TOL);
        let a = Point3::new(5., 0., 30. - d0);
        let b = Point3::new(5., d1, 30.);
        let expected = Vector3::new(0., -d0, d1).normalize();
        assert!(output.face_iter().any(|f| {
            let s = f.oriented_surface();
            let pa = s.search_parameter(a, None, 20);
            let pb = s.search_parameter(b, None, 20);
            pa.zip(pb)
                .is_some_and(|((u, v), _)| s.normal(u, v).dot(expected) > 1. - 1e-6)
        }));
        assert_eq!(
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
            step
        );
        let mut duplicate = task.clone();
        duplicate["selection"].as_array_mut().unwrap().push(chosen);
        std::fs::write(format!("{prefix}.input.json"), duplicate.to_string()).unwrap();
        assert_eq!(replay(prefix, &Cell::new("start")).unwrap(), result);
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn equal_distance_chamfers_use_physical_edges() {
        check(
            "equal",
            json!({"mode":"equal-distance","distance":2.}),
            2.,
            2.,
        );
    }

    #[test]
    fn unequal_chamfer_distances_preserve_the_reference_face() {
        for normal in [[0., -1., 0.], [0., 1., 0.]] {
            check(
                if normal[1] < 0. {
                    "unequal"
                } else {
                    "inverted-plane"
                },
                json!({"mode":"two-distances","distances":[2.,3.],
                    "reference_plane":{"origin":[0.,0.,0.],"normal":normal}}),
                2.,
                3.,
            );
        }
        check(
            "other-side",
            json!({"mode":"two-distances","distances":[2.,3.],
            "reference_plane":{"origin":[0.,0.,30.],"normal":[0.,0.,1.]}}),
            3.,
            2.,
        );
    }

    #[test]
    fn perpendicular_distance_angle_chamfers_preserve_the_angle() {
        check(
            "angle",
            json!({"mode":"distance-angle","distance":2.,"angle_degrees":30.,
            "reference_plane":{"origin":[0.,0.,0.],"normal":[0.,-1.,0.]}}),
            2.,
            2. * (std::f64::consts::PI / 6.).tan(),
        );
    }
    fn check_wedge_angle(acute: bool) {
        let directory = std::env::temp_dir().join(format!(
            "truck-chamfer-wedge-{}-{acute}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            unequal_fixture::case("B5").step,
        )
        .unwrap();
        let base = import(&format!("{prefix}.input.step")).unwrap();
        let (corner, rays, angle): (Point3, [Vector3; 2], f64) = if acute {
            (
                Point3::new(5., 1., 0.),
                [-Vector3::unit_x(), Vector3::new(-4., -1., 0.).normalize()],
                30.,
            )
        } else {
            (
                Point3::new(1., 0., 0.),
                [Vector3::new(4., 1., 0.).normalize(), -Vector3::unit_x()],
                5.,
            )
        };
        let beta = rays[0].dot(rays[1]).acos();
        let alpha = angle.to_radians();
        let d = 0.1;
        let other = d * alpha.sin() / (beta + alpha).sin();
        let volume = 15. - 2.5 * d * other * beta.sin();
        for transform in [
            Matrix4::identity(),
            Matrix4::from_translation(Vector3::new(12., -9., 7.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73)),
        ] {
            let input = builder::transformed(&base, transform);
            let prepared = prepare_for_step(&input.compress(), TOL / 20.).unwrap();
            let step = StepDisplay::new(
                Default::default(),
                StepDesign::from_model(StepModel::from(&prepared)),
            )
            .to_string();
            std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
            for side in 0..2 {
                for sign in [-1., 1.] {
                    let point = transform.transform_point(corner);
                    let end = transform.transform_point(corner + 5. * Vector3::unit_z());
                    let normal =
                        transform.transform_vector(rays[side].cross(Vector3::unit_z()) * sign);
                    let chosen = json!({"mode":"distance-angle", "distance":d, "angle_degrees":angle,
                        "reference_plane":{"origin":[point.x,point.y,point.z], "normal":[normal.x,normal.y,normal.z]},
                        "points":[[point.x,point.y,point.z],[end.x,end.y,end.z]]});
                    std::fs::write(
                        format!("{prefix}.input.json"),
                        json!({"operation":"chamfer", "selection":[chosen]}).to_string(),
                    )
                    .unwrap();
                    let result = replay(prefix, &Cell::new("start")).unwrap();
                    assert_eq!(result["status"], "operation-succeeded", "{result}");
                    for field in [
                        "input_unchanged",
                        "geometry_consistent",
                        "mesh_closed",
                        "step_prepared",
                    ] {
                        assert_eq!(result[field], true, "{field}: {result}");
                    }
                    assert!((result["mesh_volume"].as_f64().unwrap() - volume).abs() < 1e-6);
                    let output = import(&format!("{prefix}.truck.step")).unwrap();
                    replay_common::assert_solid(&output, volume, &[0], TOL);
                    replay_common::blend::assert_step(&output, volume, TOL);
                    let a = transform
                        .transform_point(corner + d * rays[side] + 2.5 * Vector3::unit_z());
                    let b = transform
                        .transform_point(corner + other * rays[1 - side] + 2.5 * Vector3::unit_z());
                    let mut expected = (b - a)
                        .cross(transform.transform_vector(Vector3::unit_z()))
                        .normalize();
                    if expected.dot(point + 2.5 * transform.transform_vector(Vector3::unit_z()) - a)
                        < 0.
                    {
                        expected = -expected;
                    }
                    assert!(output.face_iter().any(|f| {
                        let surface = f.oriented_surface();
                        surface
                            .search_parameter(a, None, 20)
                            .zip(surface.search_parameter(b, None, 20))
                            .is_some_and(|((u, v), _)| {
                                surface.normal(u, v).dot(expected) > 1. - 1e-6
                            })
                    }));
                    assert_eq!(
                        std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                        step
                    );
                }
            }
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn acute_distance_angle_chamfers_preserve_the_angle() { check_wedge_angle(true); }

    #[test]
    fn obtuse_distance_angle_chamfers_preserve_the_angle() { check_wedge_angle(false); }

    #[test]
    fn impossible_distance_angle_chamfers_do_not_construct() {
        let directory =
            std::env::temp_dir().join(format!("truck-chamfer-impossible-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            unequal_fixture::case("B5").step,
        )
        .unwrap();
        for angle in [0.25_f64.atan().to_degrees(), 30.] {
            let chosen = json!({"mode":"distance-angle", "distance":0.1, "angle_degrees":angle,
                "reference_plane":{"origin":[0.,0.,0.], "normal":[0.,-1.,0.]},
                "points":[[1.,0.,0.],[1.,0.,5.]]});
            std::fs::write(
                format!("{prefix}.input.json"),
                json!({"operation":"chamfer", "selection":[chosen]}).to_string(),
            )
            .unwrap();
            let result = replay(prefix, &Cell::new("start")).unwrap();
            assert_eq!(result["status"], "harness-error", "{result}");
            assert!(!Path::new(&format!("{prefix}.truck.step")).exists());
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn invalid_ambiguous_and_unsupported_chamfer_intents_do_not_construct() {
        let directory =
            std::env::temp_dir().join(format!("truck-chamfer-invalid-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            unequal_fixture::case("A2").step,
        )
        .unwrap();
        let equal =
            json!({"mode":"equal-distance","distance":2.,"points":[[0.,0.,30.],[10.,0.,30.]]});
        let mut invalid = equal.clone();
        invalid["distance"] = json!(-1.);
        let mut conflict = equal.clone();
        conflict["distance"] = json!(3.);
        let mut missing = equal.clone();
        missing["mode"] = json!("two-distances");
        missing["distances"] = json!([2., 3.]);
        let mut wrong = missing.clone();
        wrong["reference_plane"] = json!({"origin":[0.,20.,0.],"normal":[0.,1.,0.]});
        let mut angle = equal.clone();
        angle["mode"] = json!("distance-angle");
        angle["angle_degrees"] = json!(90.);
        for (selection, status) in [
            (json!([invalid]), "harness-error"),
            (json!([equal, conflict]), "harness-error"),
            (json!([missing]), "unhandled-intent"),
            (json!([wrong]), "selection-unmatched"),
            (json!([angle]), "harness-error"),
        ] {
            std::fs::write(
                format!("{prefix}.input.json"),
                json!({"operation":"chamfer","selection":selection}).to_string(),
            )
            .unwrap();
            let result = replay(prefix, &Cell::new("start")).unwrap();
            assert_eq!(result["status"], status, "{result}");
            assert!(!Path::new(&format!("{prefix}.truck.step")).exists());
        }
        std::fs::remove_dir_all(directory).unwrap();
    }
}

#[cfg(test)]
mod native_contour_tests {
    use super::*;

    fn task() -> Value {
        let mut original: Value = serde_json::from_str(include_str!(
            "../tests/fixtures/chamfer-contours/A4-seed.json"
        ))
        .unwrap();
        let expanded: Value = serde_json::from_str(include_str!(
            "../tests/fixtures/chamfer-contours/A4-expanded.json"
        ))
        .unwrap();
        original["schema_version"] = json!(2);
        original["selection"][0]["native_applied"] = json!(true);
        original["selection"][0]["ignored_reason"] = Value::Null;
        original["selection"][0]["contour_edges"] = expanded["selection"].clone();
        original
    }

    fn run(name: &str, task: &Value) -> Value { run_with_volume(name, task, 0.5630665232959563) }

    fn run_with_volume(name: &str, task: &Value, volume: f64) -> Value {
        let directory = std::env::temp_dir().join(format!(
            "truck-native-contour-{}-{name}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let step = include_str!("../tests/fixtures/chamfer-contours/A4.step");
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        if matches!(
            task["selection"][0]["mode"].as_str(),
            Some("two-distances" | "distance-angle")
        ) {
            let input = import(&format!("{prefix}.input.step")).unwrap();
            let assignments =
                chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                    .unwrap();
            let top_distance = if task["selection"][0]["mode"] == "two-distances" {
                0.04
            } else {
                0.03 * 60_f64.to_radians().tan()
            };
            for (edge, distances) in assignments {
                let adjacent: Vec<_> = input
                    .face_iter()
                    .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                    .collect();
                for (face, distance) in adjacent.iter().zip(distances) {
                    let is_top = matches!(face.oriented_surface().elementary(), Some((Elementary::Plane(p), _)) if p.normal().z.abs() > 0.99);
                    assert!((distance - if is_top { top_distance } else { 0.03 }).abs() < 1e-12);
                }
            }
        }
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
            step
        );
        if result["status"] == "operation-succeeded" && result["selected_edges"] == 3 {
            let output = import(&format!("{prefix}.truck.step")).unwrap();
            replay_common::assert_solid(&output, volume, &[0], TOL);
            replay_common::blend::assert_step(&output, volume, TOL);
        }
        std::fs::remove_dir_all(directory).unwrap();
        result
    }

    fn check_reference_contour(name: &str, source: &str, volume: f64) {
        for reverse in [false, true] {
            for flip in [false, true] {
                let mut task: Value = serde_json::from_str(source).unwrap();
                let selection = &mut task["selection"][0];
                if reverse {
                    selection["contour_edges"].as_array_mut().unwrap().reverse();
                    for member in selection["contour_edges"].as_array_mut().unwrap() {
                        member["points"].as_array_mut().unwrap().reverse();
                    }
                    selection["points"].as_array_mut().unwrap().reverse();
                }
                if flip {
                    for n in selection["reference_plane"]["normal"]
                        .as_array_mut()
                        .unwrap()
                    {
                        *n = json!(-n.as_f64().unwrap());
                    }
                }
                let result = run_with_volume(&format!("{name}-{reverse}-{flip}"), &task, volume);
                assert_eq!(result["status"], "operation-succeeded", "{result}");
                assert_eq!(result["selected_edges"], 3, "{result}");
                for field in [
                    "input_unchanged",
                    "geometry_consistent",
                    "mesh_closed",
                    "step_prepared",
                ] {
                    assert_eq!(result[field], true, "{result}");
                }
            }
        }
    }

    #[test]
    fn unequal_contour_propagates_the_seed_reference_side() {
        check_reference_contour(
            "unequal",
            include_str!("../tests/fixtures/chamfer-contours/A4-dist_dist_sequence.json"),
            0.5628218039597621,
        );
    }

    #[test]
    fn angle_contour_propagates_the_seed_reference_side() {
        check_reference_contour(
            "angle",
            include_str!("../tests/fixtures/chamfer-contours/A4-dist_angle_sequence.json"),
            0.5625311455212756,
        );
    }

    #[test]
    fn explicit_complete_contour_preserves_the_step_round_trip() {
        let expanded: Value = serde_json::from_str(include_str!(
            "../tests/fixtures/chamfer-contours/A4-expanded.json"
        ))
        .unwrap();
        let result = run("explicit-round-trip", &expanded);
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 3, "{result}");
    }

    #[test]
    fn native_contour_scope_expands_the_seed_to_all_three_edges() {
        let result = run("complete", &task());
        assert_eq!(result["selection_scope"], "native-contours", "{result}");
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 3, "{result}");
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{result}");
        }
    }

    #[test]
    fn native_contour_scope_cannot_fall_back_to_a_seed() {
        for field in ["native_applied", "contour_edges"] {
            let mut task = task();
            task["selection"][0].as_object_mut().unwrap().remove(field);
            assert_eq!(run(field, &task)["status"], "harness-error");
        }
        let mut task = task();
        task["selection"][0]["contour_edges"] = json!([]);
        assert_eq!(run("empty", &task)["status"], "harness-error");
    }

    #[test]
    fn native_contour_scope_requires_seed_membership() {
        let mut task = task();
        task["selection"][0]["contour_edges"]
            .as_array_mut()
            .unwrap()
            .pop();
        let result = run("missing-seed", &task);
        assert_eq!(result["status"], "harness-error", "{result}");
    }

    #[test]
    fn native_first_assignment_ignores_later_contour_parameters() {
        let mut task = task();
        let mut ignored = task["selection"][0].clone();
        ignored["distance"] = json!(-2.);
        ignored["native_applied"] = json!(false);
        ignored["ignored_reason"] = json!("already-selected");
        ignored["contour_edges"] = json!([]);
        task["selection"].as_array_mut().unwrap().push(ignored);
        let result = run("ignored-duplicate", &task);
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 3, "{result}");
    }

    #[test]
    fn native_contour_assignments_deduplicate_and_reject_conflicts() {
        let mut task = task();
        let member = task["selection"][0]["contour_edges"][0].clone();
        task["selection"][0]["contour_edges"]
            .as_array_mut()
            .unwrap()
            .push(member);
        let duplicate = task["selection"][0].clone();
        task["selection"].as_array_mut().unwrap().push(duplicate);
        let result = run("active-duplicate", &task);
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 3, "{result}");
        task["selection"][1]["distance"] = json!(0.02);
        let result = run("active-conflict", &task);
        assert_eq!(result["status"], "harness-error", "{result}");
    }

    #[test]
    fn ignored_native_assignments_require_consistent_scope() {
        for reason in [
            Value::Null,
            json!("invented-reason"),
            json!("already-selected"),
        ] {
            let mut task = task();
            task["selection"][0]["native_applied"] = json!(false);
            task["selection"][0]["ignored_reason"] = reason;
            let result = run("contradictory-ignored", &task);
            assert_eq!(result["status"], "harness-error", "{result}");
        }
        let mut task = task();
        task["selection"][0]["native_applied"] = json!(false);
        task["selection"][0]["ignored_reason"] = json!("invalid-parameters");
        task["selection"][0]["contour_edges"] = json!([]);
        task["selection"][0]["distance"] = json!(0.);
        let result = run("no-effective-selection", &task);
        assert_eq!(result["status"], "unhandled-intent", "{result}");
    }

    #[test]
    fn unknown_capture_schemas_do_not_replay() {
        let mut task = task();
        task["schema_version"] = json!(3);
        let result = run("unknown-schema", &task);
        assert_eq!(result["status"], "harness-error", "{result}");
    }

    #[test]
    fn legacy_native_seeds_are_explicitly_labeled() {
        let mut task = task();
        task["schema_version"] = json!(1);
        for field in ["native_applied", "ignored_reason", "contour_edges"] {
            task["selection"][0].as_object_mut().unwrap().remove(field);
        }
        let result = run("legacy", &task);
        assert_eq!(result["selection_scope"], "seed-only", "{result}");
        assert_ne!(
            result["selected_edges"], 3,
            "Legacy replay cannot silently expand its seed"
        );
    }
}

#[cfg(test)]
mod fillet_step_tolerance_tests {
    use super::*;

    #[test]
    fn fillet_replay_preserves_its_supported_step_fitting_budget() {
        let directory =
            std::env::temp_dir().join(format!("truck-fillet-export-budget-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let step = include_str!("../tests/fixtures/replay-step-tolerances/D4.step");
        let task = include_str!("../tests/fixtures/replay-step-tolerances/D4.json");
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        std::fs::write(format!("{prefix}.input.json"), task).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selection_scope"], "seed-only", "{result}");
        assert_eq!(result["selected_edges"], 1, "{result}");
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
            step
        );
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_topology(&output, &[0]);
        replay_common::blend::assert_step(&output, 3435781.0157892024, TOL);
        std::fs::remove_dir_all(directory).unwrap();
    }
}

#[cfg(test)]
mod fillet_contour_tests {
    use super::*;

    fn fixture(name: &str) -> Value {
        serde_json::from_str(match name {
            "box" => include_str!("../tests/fixtures/fillet-contours/box-replaced.json"),
            "single" => include_str!("../tests/fixtures/fillet-contours/A4-single.json"),
            "replaced" => include_str!("../tests/fixtures/fillet-contours/A4-replaced.json"),
            "zero" => include_str!("../tests/fixtures/fillet-contours/A4-zero-replaced.json"),
            "variable" => include_str!("../tests/fixtures/fillet-contours/A4-variable.json"),
            _ => unreachable!(),
        })
        .unwrap()
    }

    fn run(name: &str, task: &Value, is_box: bool, volume: f64) -> Value {
        let directory = std::env::temp_dir().join(format!(
            "truck-fillet-contour-{}-{name}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let step = if is_box {
            include_str!("../tests/fixtures/fillet-contours/box.step")
        } else {
            include_str!("../tests/fixtures/fillet-contours/A4.step")
        };
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
            step
        );
        if result["status"] == "operation-succeeded" {
            for field in [
                "input_unchanged",
                "geometry_consistent",
                "mesh_closed",
                "step_prepared",
            ] {
                assert_eq!(result[field], true, "{result}");
            }
            let input = import(&format!("{prefix}.input.step")).unwrap();
            let mut selected = Vec::new();
            for contour in task["contours"].as_array().unwrap() {
                let radius = contour["constant_radius"].as_f64().unwrap();
                for member in contour["edges"].as_array().unwrap() {
                    selected.extend(
                        match_selection(&input, member)
                            .unwrap()
                            .into_iter()
                            .map(|e| (e, radius)),
                    );
                }
            }
            let assignments: Vec<_> = selected.iter().map(|(e, r)| (e.id(), *r)).collect();
            let edges: Vec<_> = selected.iter().map(|(e, _)| e.clone()).collect();
            let solid = try_fillet_solid_edges_with_radii(&input, &assignments, TOL)
                .or_else(|_| {
                    try_fillet_solid_along_wire(
                        &input,
                        &as_wire(&edges).unwrap(),
                        selected[0].1,
                        TOL,
                    )
                })
                .unwrap()
                .solid;
            replay_common::assert_solid(&solid, volume, &[0], TOL);
            let output = import(&format!("{prefix}.truck.step")).unwrap();
            replay_common::assert_topology(&output, &[0]);
            replay_common::blend::assert_step(&output, volume, TOL);
        }
        std::fs::remove_dir_all(directory).unwrap();
        result
    }

    #[test]
    fn native_fillet_contour_reaches_the_solver_in_full() {
        for (name, volume) in [
            ("single", 0.5634899567596924),
            ("replaced", 0.5632421564730637),
            ("zero", 0.5634899567596924),
        ] {
            let mut task = fixture(name);
            for reverse in [false, true] {
                if reverse {
                    task["contours"][0]["edges"]
                        .as_array_mut()
                        .unwrap()
                        .reverse();
                    for edge in task["contours"][0]["edges"].as_array_mut().unwrap() {
                        edge["points"].as_array_mut().unwrap().reverse();
                    }
                }
                let result = run(&format!("{name}-{reverse}"), &task, false, volume);
                assert_eq!(result["status"], "operation-succeeded", "{result}");
                assert_eq!(result["selection_scope"], "native-contours");
                assert_eq!(result["selected_edges"], 3, "{result}");
                assert_eq!(result["input_unchanged"], true, "{result}");
            }
        }
    }

    #[test]
    fn final_native_radius_replaces_earlier_seed_assignments() {
        let volume = 6000. - (1. - std::f64::consts::PI / 4.) * 3_f64.powi(2) * 30.;
        let result = run("box", &fixture("box"), true, volume);
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 1, "{result}");
    }

    #[test]
    fn variable_native_fillet_contours_never_replay_only_their_seeds() {
        let result = run("variable", &fixture("variable"), false, 0.);
        assert_eq!(result["status"], "unhandled-intent", "{result}");
        assert_eq!(
            result["reason"],
            "Variable-radius native fillet contours are not supported"
        );
    }

    #[test]
    fn nonrational_native_fillet_representations_are_explicitly_unhandled() {
        for mode in ["quasi-angular", "polynomial"] {
            let mut task = fixture("single");
            task["native_settings"]["representation"] = json!(mode);
            assert_eq!(run(mode, &task, false, 0.)["status"], "unhandled-intent");
        }
    }

    #[test]
    fn unsupported_native_fillet_continuity_is_explicit() {
        for continuity in ["C0", "C2"] {
            let mut task = fixture("single");
            task["native_settings"]["continuity"] = json!(continuity);
            assert_eq!(
                run(continuity, &task, false, 0.)["status"],
                "unhandled-intent"
            );
        }
    }

    #[test]
    fn incomplete_native_fillet_scope_cannot_fall_back_to_seeds() {
        for field in ["contours", "native_settings"] {
            let mut task = fixture("single");
            task.as_object_mut().unwrap().remove(field);
            assert_eq!(run(field, &task, false, 0.)["status"], "harness-error");
        }
        let mut task = fixture("single");
        task["contours"][0]["edges"] = json!([]);
        assert_eq!(run("empty", &task, false, 0.)["status"], "harness-error");
        let mut task = fixture("single");
        task["selection"][0]["contour_index"] = json!(2);
        assert_eq!(
            run("wrong-index", &task, false, 0.)["status"],
            "harness-error"
        );
        let mut task = fixture("single");
        task["selection"][0]["contour_index"] = json!(0);
        assert_eq!(
            run("ignored-active-seed", &task, false, 0.)["status"],
            "harness-error"
        );
        let mut task = fixture("single");
        let points = task["selection"][0]["points"].clone();
        let edges = task["contours"][0]["edges"].as_array_mut().unwrap();
        let seed_index = edges.iter().position(|e| e["points"] == points).unwrap();
        edges.remove(seed_index);
        assert_eq!(
            run("missing-seed", &task, false, 0.)["status"],
            "harness-error"
        );
        let mut task = fixture("single");
        task["contours"][0]
            .as_object_mut()
            .unwrap()
            .remove("constant_radius");
        assert_eq!(
            run("missing-law", &task, false, 0.)["status"],
            "harness-error"
        );
    }
}

#[cfg(test)]
mod cylindrical_reference_tests {
    use super::*;

    fn chosen() -> Value {
        let task: Value = serde_json::from_str(include_str!(
            "../tests/fixtures/chamfer-cylinder-reference/half-cylinder.json"
        ))
        .unwrap();
        let mut chosen = task["selection"][0].clone();
        chosen["reference_plane"] = Value::Null;
        chosen["reference_cylinder"] = json!({"origin":[0.,0.,0.],"axis":[0.,0.,1.],"radius":5.});
        chosen["distances"] = json!([0.3, 0.7]);
        chosen
    }

    fn transform_points(member: &mut Value, transform: Matrix4, reverse: bool) {
        let points = member["points"].as_array_mut().unwrap();
        for p in points.iter_mut() {
            let point = transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
            *p = json!([point.x, point.y, point.z]);
        }
        if reverse {
            points.reverse();
        }
    }

    fn check(angle: bool, moved: bool, flip_axis: bool) {
        let scale: f64 = if moved { 0.2 } else { 1. };
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let directory = std::env::temp_dir().join(format!(
            "truck-cylinder-reference-{}-{angle}-{moved}-{flip_axis}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            include_str!("../tests/fixtures/chamfer-cylinder-reference/half-cylinder.step"),
        )
        .unwrap();
        let input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        replay_common::assert_solid(
            &input,
            std::f64::consts::PI * 125. * scale.powi(3),
            &[0],
            TOL,
        );
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let mut chosen = chosen();
        transform_points(&mut chosen, transform, moved);
        for member in chosen["contour_edges"].as_array_mut().unwrap() {
            transform_points(member, transform, moved);
        }
        let origin =
            transform.transform_point(Point3::new(0., 0., if flip_axis { 37. } else { 0. }));
        let axis = transform.transform_vector(Vector3::unit_z() * if flip_axis { -7. } else { 1. });
        chosen["reference_cylinder"] = json!({"origin":[origin.x,origin.y,origin.z],
            "axis":[axis.x,axis.y,axis.z],"radius":5.*scale});
        let vertical = 0.3;
        let radial = if angle {
            vertical * 60_f64.to_radians().tan()
        } else {
            0.7
        };
        if angle {
            chosen["mode"] = json!("distance-angle");
            chosen["distance"] = json!(vertical * scale);
            chosen["angle_degrees"] = json!(60.);
            chosen.as_object_mut().unwrap().remove("distances");
        } else {
            chosen["distances"] = json!([vertical * scale, radial * scale]);
        }
        let before = serde_json::to_string(&input.compress()).unwrap();
        let assignments = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap();
        assert_eq!(assignments.len(), 1);
        for (edge, distances) in assignments {
            let adjacent: Vec<_> = input
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            for (face, distance) in adjacent.iter().zip(distances) {
                let expected = match face.oriented_surface().elementary().unwrap().0 {
                    Elementary::Cylinder { .. } => vertical,
                    Elementary::Plane(_) => radial,
                    _ => panic!("unexpected support"),
                } * scale;
                assert!((distance - expected).abs() < 1e-12);
            }
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        let task = json!({"schema_version":2,"operation":"chamfer","selection":[chosen]});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 1);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let expected = (std::f64::consts::PI * 125.
            - std::f64::consts::PI / 2.
                * (5. * radial * vertical - radial * radial * vertical / 3.))
            * scale.powi(3);
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn cylindrical_reference_preserves_unequal_sides() {
        for moved in [false, true] {
            for flip_axis in [false, true] {
                check(false, moved, flip_axis);
            }
        }
    }

    #[test]
    fn cylindrical_reference_preserves_distance_angle() {
        for moved in [false, true] {
            for flip_axis in [false, true] {
                check(true, moved, flip_axis);
            }
        }
    }

    fn with_input(check: impl FnOnce(Solid)) {
        let path = std::env::temp_dir().join(format!(
            "truck-cylinder-reference-guards-{}.step",
            std::process::id()
        ));
        std::fs::write(
            &path,
            include_str!("../tests/fixtures/chamfer-cylinder-reference/half-cylinder.step"),
        )
        .unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        std::fs::remove_file(path).unwrap();
        check(input);
    }

    #[test]
    fn cylindrical_reference_rejects_wrong_and_invalid_descriptors() {
        with_input(|input| {
            let before = serde_json::to_string(&input.compress()).unwrap();
            for (field, value, status) in [
                ("radius", json!(4.), "selection-unmatched"),
                ("axis", json!([0., 1., 0.]), "selection-unmatched"),
                ("origin", json!([1., 0., 0.]), "selection-unmatched"),
                ("radius", json!(-5.), "harness-error"),
                ("radius", Value::Null, "harness-error"),
                ("axis", json!([0., 0., 0.]), "harness-error"),
                ("origin", json!([0., 0.]), "harness-error"),
            ] {
                let mut chosen = chosen();
                chosen["reference_cylinder"][field] = value;
                let error = chamfer_distance_selection(&input, &[chosen], true).unwrap_err();
                assert_eq!(error["status"], status, "{error}");
            }
            let mut missing = chosen();
            missing
                .as_object_mut()
                .unwrap()
                .remove("reference_cylinder");
            assert_eq!(
                chamfer_distance_selection(&input, &[missing], true).unwrap_err()["status"],
                "unhandled-intent"
            );
            let mut conflict = chosen();
            conflict["reference_plane"] = json!({"origin":[0.,0.,10.],"normal":[0.,0.,1.]});
            assert_eq!(
                chamfer_distance_selection(&input, &[conflict], true).unwrap_err()["status"],
                "harness-error"
            );
            assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        });
    }
}

#[cfg(test)]
mod conical_reference_tests {
    use super::*;

    fn fixture(widening: bool) -> (&'static str, &'static str) {
        if widening {
            (
                include_str!("../tests/fixtures/chamfer-cone-reference/widening.step"),
                include_str!("../tests/fixtures/chamfer-cone-reference/widening.json"),
            )
        } else {
            (
                include_str!("../tests/fixtures/chamfer-cone-reference/narrowing.step"),
                include_str!("../tests/fixtures/chamfer-cone-reference/narrowing.json"),
            )
        }
    }

    fn chosen(widening: bool, cone: bool) -> Value {
        let task: Value = serde_json::from_str(fixture(widening).1).unwrap();
        let mut chosen = task["selection"][0].clone();
        if cone {
            chosen["reference_plane"] = Value::Null;
            chosen["reference_cone"] = json!({
                "apex":[0.,0.,if widening {-15.} else {25.}],
                "axis":[0.,0.,if widening {1.} else {-1.}],
                "half_angle_radians":0.2_f64.atan()});
        }
        chosen
    }

    fn transform_points(member: &mut Value, transform: Matrix4, reverse: bool) {
        let points = member["points"].as_array_mut().unwrap();
        for p in points.iter_mut() {
            let point = transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
            *p = json!([point.x, point.y, point.z]);
        }
        if reverse {
            points.reverse();
        }
    }

    fn check(angle: bool, moved: bool, widening: bool, cone: bool) {
        let scale: f64 = if moved { 0.2 } else { 1. };
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let directory = std::env::temp_dir().join(format!(
            "truck-cone-reference-{}-{angle}-{moved}-{widening}-{cone}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(format!("{prefix}.input.step"), fixture(widening).0).unwrap();
        let input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        let input_volume = std::f64::consts::PI * 10. * 49. / 3.;
        replay_common::assert_solid(&input, input_volume * scale.powi(3), &[0], TOL);
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let mut chosen = chosen(widening, cone);
        transform_points(&mut chosen, transform, moved);
        for member in chosen["contour_edges"].as_array_mut().unwrap() {
            transform_points(member, transform, moved);
        }
        if cone {
            let apex =
                transform.transform_point(Point3::new(0., 0., if widening { -15. } else { 25. }));
            let axis =
                transform.transform_vector(Vector3::unit_z() * if widening { 7. } else { -7. });
            chosen["reference_cone"]["apex"] = json!([apex.x, apex.y, apex.z]);
            chosen["reference_cone"]["axis"] = json!([axis.x, axis.y, axis.z]);
        } else {
            let p =
                Point3::from_vec(captured_vector(&chosen["reference_plane"]["origin"]).unwrap());
            let n = captured_vector(&chosen["reference_plane"]["normal"]).unwrap();
            let p = transform.transform_point(p);
            let n = transform.transform_vector(n);
            chosen["reference_plane"] = json!({"origin":[p.x,p.y,p.z],"normal":[n.x,n.y,n.z]});
        }
        let slope: f64 = if widening { 0.2 } else { -0.2 };
        let g = (1. + slope * slope).sqrt();
        let d0 = 0.3;
        let d1 = if angle {
            d0 * 30_f64.to_radians().tan() * g / (1. + slope * 30_f64.to_radians().tan())
        } else {
            0.7
        };
        let (radial, along) = if cone { (d1, d0) } else { (d0, d1) };
        if angle {
            chosen["mode"] = json!("distance-angle");
            chosen["distance"] = json!(d0 * scale);
            chosen["angle_degrees"] = json!(30.);
            chosen.as_object_mut().unwrap().remove("distances");
        } else {
            chosen["distances"] = json!([d0 * scale, d1 * scale]);
        }
        let before = serde_json::to_string(&input.compress()).unwrap();
        let assignments = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap();
        assert_eq!(assignments.len(), 2);
        for (edge, distances) in assignments {
            let adjacent: Vec<_> = input
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            for (face, distance) in adjacent.iter().zip(distances) {
                let expected = match face.oriented_surface().elementary().unwrap().0 {
                    Elementary::Cone { .. } => along,
                    Elementary::Plane(_) => radial,
                    _ => panic!("unexpected support"),
                } * scale;
                assert!((distance - expected).abs() < 1e-12);
            }
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        let task = json!({"schema_version":2,"operation":"chamfer","selection":[chosen]});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 2);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let vertical = along / g;
        let top = if widening { 5. } else { 3. };
        let expected = (input_volume
            - std::f64::consts::PI
                * (top * radial * vertical
                    - slope * radial * vertical * vertical / 3.
                    - radial * radial * vertical / 3.))
            * scale.powi(3);
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn conical_reference_preserves_unequal_sides() {
        for moved in [false, true] {
            for widening in [false, true] {
                for cone in [false, true] {
                    check(false, moved, widening, cone);
                }
            }
        }
    }
    #[test]
    fn conical_reference_preserves_distance_angle() {
        for moved in [false, true] {
            for widening in [false, true] {
                for cone in [false, true] {
                    check(true, moved, widening, cone);
                }
            }
        }
    }
    #[test]
    fn conical_reference_rejects_wrong_and_invalid_descriptors() {
        let path = std::env::temp_dir().join(format!(
            "truck-cone-reference-guards-{}.step",
            std::process::id()
        ));
        std::fs::write(&path, fixture(false).0).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        std::fs::remove_file(path).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        for (field, value, status) in [
            ("apex", json!([0., 0., 26.]), "selection-unmatched"),
            ("axis", json!([0., 0., 1.]), "selection-unmatched"),
            ("half_angle_radians", json!(0.3), "selection-unmatched"),
            ("apex", json!([0., 0.]), "harness-error"),
            ("axis", json!([0., 0., 0.]), "harness-error"),
            ("axis", json!([0., 0., 1e308]), "harness-error"),
            ("half_angle_radians", json!(-0.2), "harness-error"),
            (
                "half_angle_radians",
                json!(std::f64::consts::FRAC_PI_2),
                "harness-error",
            ),
            ("half_angle_radians", Value::Null, "harness-error"),
        ] {
            let mut chosen = chosen(false, true);
            chosen["reference_cone"][field] = value;
            let error = chamfer_distance_selection(&input, &[chosen], true).unwrap_err();
            assert_eq!(error["status"], status, "{error}");
        }
        for name in ["reference_plane", "reference_cylinder"] {
            let mut conflict = chosen(false, true);
            conflict[name] = json!({});
            assert_eq!(
                chamfer_distance_selection(&input, &[conflict], true).unwrap_err()["status"],
                "harness-error"
            );
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
    }
}

#[cfg(test)]
mod cone_setback_tests {
    use super::*;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, PI, TAU};

    type Rz = (f64, f64);

    /// Body of revolution about `axis` through `origin`, with a 45 degree cone.
    struct Body {
        step: &'static str,
        origin: Point3,
        axis: Vector3,
        radial: Vector3,
        apex: f64,
        turn: f64,
        volume: f64,
    }

    /// A circular edge at `(r, z)` with the directions of its plane and cone supports.
    /// `sign` is negative where the chamfer removes material.
    struct Rim {
        at: Rz,
        plane: f64,
        cone: Rz,
        sign: f64,
    }

    fn revolved_triangle(p: [Rz; 3], turn: f64) -> f64 {
        let area = ((p[1].0 - p[0].0) * (p[2].1 - p[0].1) - (p[2].0 - p[0].0) * (p[1].1 - p[0].1))
            .abs()
            / 2.;
        turn * area * (p[0].0 + p[1].0 + p[2].0) / 3.
    }

    /// Replays one captured case and checks it against the exact meridian section. Each request
    /// is a rim, whether the cone is the reference face, and the two distances.
    fn check(name: &str, body: &Body, requests: &[(&Rim, bool, [f64; 2])]) {
        let point = |r: f64, z: f64, angle: f64| {
            let side = body.axis.cross(body.radial);
            body.origin + z * body.axis + r * (angle.cos() * body.radial + angle.sin() * side)
        };
        let mut volume = body.volume;
        let mut contacts = Vec::new();
        let selection: Vec<_> = requests
            .iter()
            .map(|&(rim, cone, distances)| {
                let points: Vec<_> = (0..=800)
                    .map(|i| {
                        let p = point(rim.at.0, rim.at.1, body.turn * i as f64 / 800.);
                        json!([p.x, p.y, p.z])
                    })
                    .collect();
                let [on_plane, on_cone] = if cone {
                    [distances[1], distances[0]]
                } else {
                    distances
                };
                let (r, z) = rim.at;
                let p = (r + rim.plane * on_plane, z);
                let q = (r + rim.cone.0 * on_cone, z + rim.cone.1 * on_cone);
                volume += rim.sign * revolved_triangle([rim.at, p, q], body.turn);
                contacts.extend([p, q]);
                let mut chosen = json!({
                    "mode":"two-distances", "distances":distances, "points":points,
                    "native_applied":true, "ignored_reason":null,
                    "contour_edges":[{"points":points}]});
                let (n, o) = (body.axis, point(0., z, 0.));
                if cone {
                    let apex = point(0., body.apex, 0.);
                    chosen["reference_cone"] = json!({
                        "apex":[apex.x, apex.y, apex.z], "axis":[-n.x, -n.y, -n.z],
                        "half_angle_radians":FRAC_PI_4});
                } else {
                    chosen["reference_plane"] =
                        json!({"origin":[o.x, o.y, o.z], "normal":[n.x, n.y, n.z]});
                }
                chosen
            })
            .collect();
        let directory =
            std::env::temp_dir().join(format!("truck-cone-setback-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(format!("{prefix}.input.step"), body.step).unwrap();
        let task = json!({"schema_version":2, "operation":"chamfer", "selection":selection});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{name}: {result}");
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{name} {field}: {result}");
        }
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, volume, &[0], 1e-4);
        for (r, z) in contacts {
            assert!(
                output.vertex_iter().any(|v| {
                    let d = v.point() - body.origin;
                    let along = d.dot(body.axis);
                    let radius = (d - along * body.axis).magnitude();
                    (radius - r).abs() < 1e-9 && (along - z).abs() < 1e-9
                }),
                "{name}: missing contact at radius {r}, height {z}"
            );
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    const S: f64 = FRAC_1_SQRT_2;
    const BASE: Rim = Rim {
        at: (1., 0.),
        plane: -1.,
        cone: (-S, S),
        sign: -1.,
    };

    #[test]
    fn frustum_rims_keep_both_requested_setbacks() {
        let body = Body {
            step: include_str!("../tests/fixtures/chamfer-cone-setbacks/frustum.step"),
            origin: Point3::origin(),
            axis: Vector3::unit_z(),
            radial: Vector3::unit_x(),
            apex: 1.,
            turn: TAU,
            volume: PI * 0.875 / 3.,
        };
        let top = Rim {
            at: (0.5, 0.5),
            plane: -1.,
            cone: (S, -S),
            sign: -1.,
        };
        let d = [0.1, 0.06];
        check("B3", &body, &[(&top, false, d), (&BASE, false, d)]);
        check("B4", &body, &[(&top, false, d), (&BASE, true, d)]);
        check("C1", &body, &[(&BASE, true, [0.1, 0.05])]);
    }

    #[test]
    fn undercut_pit_rims_keep_both_requested_setbacks() {
        let body = Body {
            step: include_str!("../tests/fixtures/chamfer-cone-setbacks/pit.step"),
            origin: Point3::new(1., 1., 0.),
            axis: Vector3::unit_z(),
            radial: Vector3::unit_x(),
            apex: 1.25,
            turn: TAU,
            volume: 4. - PI * (0.125 - 0.015625) / 3.,
        };
        let mouth = Rim {
            at: (0.25, 1.),
            plane: 1.,
            cone: (S, -S),
            sign: -1.,
        };
        let floor = Rim {
            at: (0.5, 0.75),
            plane: -1.,
            cone: (-S, S),
            sign: 1.,
        };
        for (name, cone, d) in [
            ("C2", true, [0.1, 0.06]),
            ("C3", false, [0.1, 0.06]),
            ("C4", true, [0.1, 0.05]),
        ] {
            check(name, &body, &[(&mouth, cone, d), (&floor, cone, d)]);
        }
    }

    #[test]
    fn quarter_cone_rims_keep_both_requested_setbacks() {
        for (names, step) in [
            (
                ["C6", "C7"],
                include_str!("../tests/fixtures/chamfer-cone-setbacks/quarter-c6.step"),
            ),
            (
                ["D1", "D2"],
                include_str!("../tests/fixtures/chamfer-cone-setbacks/quarter-d1.step"),
            ),
            (
                ["D5", "D6"],
                include_str!("../tests/fixtures/chamfer-cone-setbacks/quarter-d5.step"),
            ),
            (
                ["D9", "E1"],
                include_str!("../tests/fixtures/chamfer-cone-setbacks/quarter-d9.step"),
            ),
        ] {
            let body = Body {
                step,
                origin: Point3::origin(),
                axis: Vector3::unit_x(),
                radial: Vector3::unit_y(),
                apex: 1.,
                turn: TAU / 4.,
                volume: PI / 12.,
            };
            check(names[0], &body, &[(&BASE, true, [0.2, 0.1])]);
            check(names[1], &body, &[(&BASE, false, [0.2, 0.1])]);
        }
    }
}

#[cfg(test)]
mod longitudinal_chamfer_distance_tests {
    use super::*;

    fn task(mode: &str, cylinder_reference: bool) -> Value {
        let text = match (mode, cylinder_reference) {
            ("equal", _) => include_str!("../tests/fixtures/chamfer-longitudinal/001.json"),
            ("unequal", false) => include_str!("../tests/fixtures/chamfer-longitudinal/002.json"),
            ("unequal", true) => include_str!("../tests/fixtures/chamfer-longitudinal/003.json"),
            _ => unreachable!(),
        };
        serde_json::from_str(text).unwrap()
    }

    fn transform_points(member: &mut Value, transform: Matrix4) {
        let points = member["points"].as_array_mut().unwrap();
        for p in points.iter_mut() {
            let point = transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
            *p = json!([point.x, point.y, point.z]);
        }
        points.reverse();
    }

    fn check(mode: &str, cylinder_reference: bool, moved: bool) {
        let scale: f64 = if moved { 0.2 } else { 1. };
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let directory = std::env::temp_dir().join(format!(
            "truck-longitudinal-distance-{}-{mode}-{cylinder_reference}-{moved}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            include_str!("../tests/fixtures/chamfer-longitudinal/half-cylinder.step"),
        )
        .unwrap();
        let mut input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        if moved {
            input = Solid::new(
                input
                    .boundaries()
                    .iter()
                    .map(|s| s.iter().cloned().rev().collect())
                    .collect(),
            );
        }
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let mut task = task(mode, cylinder_reference);
        let chosen = &mut task["selection"][0];
        transform_points(chosen, transform);
        for member in chosen["contour_edges"].as_array_mut().unwrap() {
            transform_points(member, transform);
        }
        let (planar, chord): (f64, f64) = if mode == "equal" {
            (0.5, 0.5)
        } else {
            (0.7, 1.5)
        };
        if mode == "equal" {
            chosen["distance"] = json!(chord * scale);
        } else {
            chosen["distances"] = if cylinder_reference {
                json!([chord * scale, planar * scale])
            } else {
                json!([planar * scale, chord * scale])
            };
            if cylinder_reference {
                let origin = transform.transform_point(Point3::new(0., 0., 37.));
                let axis = transform.transform_vector(-Vector3::unit_z() * 7.);
                chosen["reference_cylinder"] = json!({"origin":[origin.x,origin.y,origin.z],"axis":[axis.x,axis.y,axis.z],"radius":5.*scale});
            } else {
                let origin = transform.transform_point(Point3::origin());
                let normal = transform.transform_vector(Vector3::unit_y()).normalize();
                chosen["reference_plane"] = json!({"origin":[origin.x,origin.y,origin.z],"normal":[normal.x,normal.y,normal.z]});
            }
        }
        let before = serde_json::to_string(&input.compress()).unwrap();
        let psi = 2. * (chord / 10.).asin();
        let assignments = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap();
        assert_eq!(assignments.len(), 1);
        for (edge, distances) in assignments {
            let adjacent: Vec<_> = input
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            for (face, distance) in adjacent.iter().zip(distances) {
                let expected = match face.oriented_surface().elementary().unwrap().0 {
                    Elementary::Cylinder { .. } => 5. * psi.tan(),
                    Elementary::Plane(_) => planar,
                    _ => panic!("unexpected support"),
                } * scale;
                assert!(
                    (distance - expected).abs() < 1e-12,
                    "{distance} != {expected}"
                );
            }
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 1);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let expected = (std::f64::consts::PI * 125.
            - 5. * (25. * psi - 5. * (5. - planar) * psi.sin()))
            * scale.powi(3);
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        let inverse = transform.invert().unwrap();
        let q = Point3::new(5. * psi.cos(), 5. * psi.sin(), 0.);
        let p = Point3::new(5. - planar, 0., 0.);
        for target in [
            p,
            q,
            p + 10. * Vector3::unit_z(),
            q + 10. * Vector3::unit_z(),
        ] {
            assert!(output
                .vertex_iter()
                .any(|v| inverse.transform_point(v.point()).distance(target) < 1e-6));
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn equal_chamfer_uses_native_cylinder_chord_distance() {
        for moved in [false, true] {
            check("equal", false, moved);
        }
    }
    #[test]
    fn unequal_longitudinal_chamfers_preserve_both_reference_sides() {
        for moved in [false, true] {
            for cylinder_reference in [false, true] {
                check("unequal", cylinder_reference, moved);
            }
        }
    }
    #[test]
    fn longitudinal_chord_conversion_rejects_nonlocal_contacts() {
        let path = std::env::temp_dir().join(format!(
            "truck-longitudinal-guards-{}.step",
            std::process::id()
        ));
        std::fs::write(
            &path,
            include_str!("../tests/fixtures/chamfer-longitudinal/half-cylinder.step"),
        )
        .unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        for distance in [8., 10., 11., 1e300] {
            let mut task = task("equal", false);
            task["selection"][0]["distance"] = json!(distance);
            let error =
                chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                    .unwrap_err();
            assert_eq!(error["status"], "unhandled-intent");
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        std::fs::remove_file(path).unwrap();
    }
}

#[cfg(test)]
mod longitudinal_plane_angle_tests {
    use super::*;

    fn fixture(index: usize) -> (&'static str, Value) {
        let (step, task) = match index {
            0 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/001.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/001.json"),
            ),
            1 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/003.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/003.json"),
            ),
            2 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/005.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/005.json"),
            ),
            3 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/007.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/007.json"),
            ),
            4 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/009.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/009.json"),
            ),
            5 => (
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/011.step"),
                include_str!("../tests/fixtures/chamfer-longitudinal-angle/011.json"),
            ),
            _ => unreachable!(),
        };
        (step, serde_json::from_str(task).unwrap())
    }

    fn transform_points(member: &mut Value, transform: Matrix4) {
        let points = member["points"].as_array_mut().unwrap();
        for p in points.iter_mut() {
            let point = transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
            *p = json!([point.x, point.y, point.z]);
        }
        points.reverse();
    }

    fn check(index: usize, moved: bool, degrees: f64) {
        check_reference(index, moved, degrees, false);
    }

    fn check_reference(index: usize, moved: bool, degrees: f64, cylinder_reference: bool) {
        let convex = index < 3;
        let h: f64 = [-2., 0., 2.][index % 3];
        let scale: f64 = if moved { 0.2 } else { 1. };
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let inverse = transform.invert().unwrap();
        let directory = std::env::temp_dir().join(format!(
            "truck-longitudinal-angle-{}-{index}-{moved}-{degrees}-{cylinder_reference}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let (step, task) = fixture(index);
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        let mut input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        if moved {
            input = Solid::new(
                input
                    .boundaries()
                    .iter()
                    .map(|s| s.iter().cloned().rev().collect())
                    .collect(),
            );
        }
        let x = (25. - h * h).sqrt();
        let original_area = 25. * (h / 5.).acos() - h * x;
        let original_volume = (if convex {
            original_area
        } else {
            16. * (8. - h) - original_area
        }) * 10.;
        replay_common::assert_solid(&input, original_volume * scale.powi(3), &[0], TOL);
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let mut chosen = task["selection"][0].clone();
        transform_points(&mut chosen, transform);
        for member in chosen["contour_edges"].as_array_mut().unwrap() {
            transform_points(member, transform);
        }
        let origin = transform.transform_point(Point3::from_vec(
            captured_vector(&chosen["reference_plane"]["origin"]).unwrap(),
        ));
        let normal = transform
            .transform_vector(captured_vector(&chosen["reference_plane"]["normal"]).unwrap())
            .normalize();
        chosen["reference_plane"] =
            json!({"origin":[origin.x,origin.y,origin.z],"normal":[normal.x,normal.y,normal.z]});
        chosen["distance"] = json!(0.7 * scale);
        chosen["angle_degrees"] = json!(degrees);
        let sign = if convex { -1. } else { 1. };
        let alpha = degrees.to_radians();
        let (p, q, u) = if cylinder_reference {
            chosen["reference_plane"] = Value::Null;
            let origin = transform.transform_point(Point3::origin());
            let axis = transform.transform_vector(Vector3::unit_z()).normalize();
            chosen["reference_cylinder"] = json!({
                "origin": [origin.x, origin.y, origin.z],
                "axis": [axis.x, axis.y, axis.z], "radius": 5. * scale
            });
            chosen["distance"] = json!(1.5 * scale);
            let phi = (h / 5.).asin() + 2. * (1.5_f64 / 10.).asin();
            let q = Point3::new(5. * phi.cos(), 5. * phi.sin(), 0.);
            let radial = q.to_vec() / 5.;
            let tangent = Vector3::new(-radial.y, radial.x, 0.);
            let direction = -tangent * alpha.cos() + sign * radial * alpha.sin();
            let p = q + ((h - q.y) / direction.y) * direction;
            assert!((p.x - x) * sign > 0.);
            (p, q, -direction)
        } else {
            let p = Point3::new(x + sign * 0.7, h, 0.);
            let u = Vector3::new(-sign * alpha.cos(), alpha.sin(), 0.);
            let dot = p.to_vec().dot(u);
            let root = (dot * dot + 25. - p.to_vec().magnitude2()).sqrt();
            let parameter = [-dot - root, -dot + root]
                .into_iter()
                .filter(|t| *t > 0.)
                .min_by(f64::total_cmp)
                .unwrap();
            let q = p + parameter * u;
            (p, q, u)
        };
        let psi = q.y.atan2(q.x) - (h / 5.).asin();
        let removed = (x * h - h * p.x + p.x * q.y - h * q.x - 25. * psi).abs() / 2.;
        let expected = (original_volume - 10. * removed) * scale.powi(3);
        let before = serde_json::to_string(&input.compress()).unwrap();
        let selected = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap();
        assert_eq!(selected.len(), 1);
        for (edge, distances) in selected {
            let adjacent: Vec<_> = input
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            for (face, distance) in adjacent.iter().zip(distances) {
                let expected = match face.oriented_surface().elementary().unwrap().0 {
                    Elementary::Plane(_) => (p.x - x).abs() * scale,
                    Elementary::Cylinder { .. } => 5. * psi.tan() * scale,
                    _ => panic!("unexpected support"),
                };
                assert!((distance - expected).abs() < 1e-11);
            }
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        let task = json!({"schema_version":2,"operation":"chamfer","selection":[chosen]});
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 1);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        for target in [
            p,
            q,
            p + 10. * Vector3::unit_z(),
            q + 10. * Vector3::unit_z(),
        ] {
            assert!(output
                .vertex_iter()
                .any(|v| inverse.transform_point(v.point()).distance(target) < 1e-6));
        }
        let reference_tangent = if cylinder_reference {
            Vector3::new(-q.y, q.x, 0.).normalize()
        } else {
            Vector3::unit_x()
        };
        assert!((u.normalize().dot(reference_tangent).abs().acos() - alpha).abs() < 1e-10);
        let expected_normal =
            Vector3::new(u.y, -u.x, 0.).normalize() * if convex { 1. } else { -1. };
        let bevels: Vec<_> = output
            .face_iter()
            .filter(|face| {
                matches!(
                    face.oriented_surface().elementary(),
                    Some((Elementary::Plane(_), _))
                ) && inverse
                    .transform_vector(face.oriented_surface().normal(0., 0.))
                    .normalize()
                    .dot(expected_normal)
                    > 1. - 1e-8
            })
            .collect();
        assert_eq!(bevels.len(), 1);
        for vertex in bevels[0].vertex_iter() {
            assert!(
                (inverse.transform_point(vertex.point()) - p)
                    .dot(expected_normal)
                    .abs()
                    < 1e-6
            );
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn convex_longitudinal_chamfers_preserve_the_requested_plane_angle() {
        for index in 0..3 {
            for moved in [false, true] {
                check(index, moved, 30.);
            }
        }
    }
    #[test]
    fn concave_longitudinal_chamfers_preserve_the_requested_plane_angle() {
        for index in 3..6 {
            for moved in [false, true] {
                check(index, moved, 30.);
            }
        }
    }
    #[test]
    fn longitudinal_plane_angles_preserve_shallow_and_steep_requests() {
        for index in [1, 4] {
            for degrees in [15., 60.] {
                for moved in [false, true] {
                    check(index, moved, degrees);
                }
            }
        }
    }

    #[test]
    fn convex_longitudinal_chamfers_preserve_the_cylinder_contact_angle() {
        for index in 0..3 {
            for moved in [false, true] {
                check_reference(index, moved, 30., true);
            }
        }
    }
    #[test]
    fn concave_longitudinal_chamfers_preserve_the_cylinder_contact_angle() {
        for index in 3..6 {
            for moved in [false, true] {
                check_reference(index, moved, 30., true);
            }
        }
    }
    #[test]
    fn longitudinal_cylinder_angles_preserve_shallow_and_steep_requests() {
        for index in [1, 4] {
            for degrees in [15., 45.] {
                for moved in [false, true] {
                    check_reference(index, moved, degrees, true);
                }
            }
        }
    }

    #[test]
    fn longitudinal_angles_reject_unsupported_references_and_contacts() {
        let path = std::env::temp_dir().join(format!(
            "truck-longitudinal-angle-guards-{}.step",
            std::process::id()
        ));
        for (index, cylinder_reference, distance, angle) in [
            (1, true, 8., 30.),
            (1, false, 6., 89.),
            (4, false, 0.7, 80.),
        ] {
            let (step, mut task) = fixture(index);
            std::fs::write(&path, step).unwrap();
            let input = import(path.to_str().unwrap()).unwrap();
            let before = serde_json::to_string(&input.compress()).unwrap();
            let chosen = &mut task["selection"][0];
            chosen["distance"] = json!(distance);
            chosen["angle_degrees"] = json!(angle);
            if cylinder_reference {
                chosen["reference_plane"] = Value::Null;
                chosen["reference_cylinder"] =
                    json!({"origin":[0.,0.,0.],"axis":[0.,0.,1.],"radius":5.});
            }
            let error = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap_err();
            assert_eq!(error["status"], "unhandled-intent");
            assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        }
        std::fs::remove_file(path).unwrap();
    }
}
#[cfg(test)]
mod parallel_cylinder_chord_tests {
    use super::*;

    fn fixture(index: usize) -> (&'static str, Value) {
        let (step, task) = match index {
            0 => (
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/001.step"),
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/001.json"),
            ),
            1 => (
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/004.step"),
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/004.json"),
            ),
            2 => (
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/007.step"),
                include_str!("../tests/fixtures/chamfer-parallel-cylinders/007.json"),
            ),
            _ => unreachable!(),
        };
        (step, serde_json::from_str(task).unwrap())
    }

    fn check(index: usize, reference: Option<usize>, moved: bool, angle: Option<f64>) {
        let (r1, r2, d, height): (f64, f64, f64, f64) =
            (5., if index == 1 { 4. } else { 5. }, 6., 10.);
        let joined = index == 2;
        let sigma = if joined { 1. } else { -1. };
        let x = (r1 * r1 - r2 * r2 + d * d) / (2. * d);
        let y = (r1 * r1 - x * x).sqrt();
        let initial_area = r1 * r1 * (x / r1).acos() + r2 * r2 * ((d - x) / r2).acos() - d * y;
        let initial = if joined {
            std::f64::consts::PI * (r1 * r1 + r2 * r2) - initial_area
        } else {
            initial_area
        } * height;
        let mut chords: [f64; 2] = if reference.is_some() {
            [0.8, 0.4]
        } else {
            [0.7, 0.7]
        };
        if let Some(angle) = angle {
            let side = reference.unwrap();
            let other = 1 - side;
            let radii = [r1, r2];
            let centers = [0., d];
            let rotation = sigma * if side == 0 { 1. } else { -1. };
            let phi =
                y.atan2(x - centers[side]) + rotation * 2. * (0.7 / (2. * radii[side])).asin();
            let radial = Vector3::new(phi.cos(), phi.sin(), 0.);
            let contact = Point3::new(centers[side], 0., 0.) + radii[side] * radial;
            let tangent = rotation * Vector3::new(-radial.y, radial.x, 0.);
            let alpha = angle.to_radians();
            let direction = -tangent * alpha.cos() + sigma * radial * alpha.sin();
            let offset = contact - Point3::new(centers[other], 0., 0.);
            let linear = offset.dot(direction);
            let discriminant = linear * linear - offset.magnitude2() + radii[other].powi(2);
            assert!(discriminant > 0.);
            let parameter = [-linear - discriminant.sqrt(), -linear + discriminant.sqrt()]
                .into_iter()
                .filter(|t| *t > 0.)
                .min_by(f64::total_cmp)
                .unwrap();
            let second = contact + parameter * direction;
            chords[side] = 0.7;
            chords[other] = second.distance(Point3::new(x, y, 0.));
        }
        let a = 2. * (chords[0] / (2. * r1)).asin();
        let b = 2. * (chords[1] / (2. * r2)).asin();
        let phi1 = y.atan2(x) + sigma * a;
        let phi2 = y.atan2(x - d) - sigma * b;
        let qa = Point3::new(r1 * phi1.cos(), r1 * phi1.sin(), 0.);
        let qb = Point3::new(d + r2 * phi2.cos(), r2 * phi2.sin(), 0.);
        let patch = (r1 * r1 * sigma * a + qa.x * qb.y - qa.y * qb.x
            + d * (y - qb.y)
            + r2 * r2 * sigma * b)
            .abs()
            / 2.;
        let scale: f64 = if moved { 0.2 } else { 1. };
        let expected = (initial + sigma * patch * height) * scale.powi(3);
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let inverse = transform.invert().unwrap();
        let directory = std::env::temp_dir().join(format!(
            "truck-parallel-cylinders-{}-{index}-{reference:?}-{moved}-{angle:?}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let (step, mut task) = fixture(index);
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        let mut input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        if moved {
            input = Solid::new(
                input
                    .boundaries()
                    .iter()
                    .map(|s| s.iter().cloned().rev().collect())
                    .collect(),
            );
        }
        replay_common::assert_solid(&input, initial * scale.powi(3), &[0], TOL);
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let chosen = &mut task["selection"][0];
        let transform_points = |member: &mut Value| {
            let points = member["points"].as_array_mut().unwrap();
            for p in points.iter_mut() {
                let q = transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
                *p = json!([q.x, q.y, q.z]);
            }
            if moved {
                points.reverse();
            }
        };
        transform_points(chosen);
        for member in chosen["contour_edges"].as_array_mut().unwrap() {
            transform_points(member);
        }
        if let Some(side) = reference {
            chosen["mode"] = json!(if angle.is_some() {
                "distance-angle"
            } else {
                "two-distances"
            });
            chosen["distance"] = angle.map_or(Value::Null, |_| json!(chords[side] * scale));
            if let Some(angle) = angle {
                chosen["angle_degrees"] = json!(angle);
            }
            chosen["distances"] = json!([chords[side] * scale, chords[1 - side] * scale]);
            let origin =
                transform.transform_point(Point3::new(if side == 0 { 0. } else { d }, 0., 0.));
            let axis = transform.transform_vector(Vector3::unit_z()).normalize()
                * if moved { -1. } else { 1. };
            chosen["reference_cylinder"] = json!({"origin":[origin.x,origin.y,origin.z],"axis":[axis.x,axis.y,axis.z],"radius":if side==0 {r1*scale}else{r2*scale}});
        } else {
            chosen["distance"] = json!(chords[0] * scale);
        }
        let before = serde_json::to_string(&input.compress()).unwrap();
        let selected = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap();
        assert_eq!(selected.len(), 1);
        for (edge, distances) in selected {
            let adjacent: Vec<_> = input
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            for (face, distance) in adjacent.iter().zip(distances) {
                let Elementary::Cylinder { origin, .. } =
                    face.oriented_surface().elementary().unwrap().0
                else {
                    panic!("unexpected support")
                };
                let first = inverse.transform_point(origin).x.abs() < 1e-6;
                let expected = if first { r1 * a.tan() } else { r2 * b.tan() } * scale;
                assert!(
                    (distance - expected).abs() < 1e-11,
                    "{distance} != {expected}"
                );
            }
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], 1);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        for target in [
            qa,
            qb,
            qa + height * Vector3::unit_z(),
            qb + height * Vector3::unit_z(),
        ] {
            assert!(output
                .vertex_iter()
                .any(|v| inverse.transform_point(v.point()).distance(target) < 1e-6));
        }
        let delta = qb - qa;
        let normal =
            Vector3::new(delta.y, -delta.x, 0.).normalize() * if joined { -1. } else { 1. };
        let bevels: Vec<_> = output
            .face_iter()
            .filter(|face| {
                matches!(
                    face.oriented_surface().elementary(),
                    Some((Elementary::Plane(_), _))
                ) && inverse
                    .transform_vector(face.oriented_surface().normal(0., 0.))
                    .normalize()
                    .dot(normal)
                    > 1. - 1e-8
            })
            .collect();
        assert_eq!(bevels.len(), 1);
        if let Some(angle) = angle {
            let side = reference.unwrap();
            let radial = if side == 0 {
                qa.to_vec() / r1
            } else {
                (qb - Point3::new(d, 0., 0.)) / r2
            };
            let actual_normal = inverse
                .transform_vector(bevels[0].oriented_surface().normal(0., 0.))
                .normalize();
            let actual = actual_normal
                .dot(radial)
                .abs()
                .clamp(0., 1.)
                .acos()
                .to_degrees();
            assert!((actual - angle).abs() < 1e-8, "{actual} != {angle}");
        }
        for v in bevels[0].vertex_iter() {
            assert!((inverse.transform_point(v.point()) - qa).dot(normal).abs() < 1e-6);
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn concave_parallel_cylinder_chamfer_preserves_subdivided_caps() {
        let (step, task) = fixture(2);
        let path = std::env::temp_dir().join(format!(
            "truck-parallel-cylinder-core-{}.step",
            std::process::id()
        ));
        std::fs::write(&path, step).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        let edges = match_selection(&input, &task["selection"][0]).unwrap();
        assert_eq!(edges.len(), 1);
        let angle = 2. * (0.7_f64 / 10.).asin();
        let distance = 5. * angle.tan();
        let output = try_chamfer_solid_edges_with_distances(
            &input,
            &[(edges[0].id(), [distance; 2])],
            &[],
            TOL,
        )
        .unwrap();
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        let phi = 4_f64.atan2(3.) + angle;
        let (x, y) = (5. * phi.cos(), 5. * phi.sin());
        let patch = (50. * angle + x * y - y * (6. - x) + 6. * (4. - y)).abs() / 2.;
        let expected = 1347.1487177940849 + patch * 10.;
        replay_common::assert_solid(&output.solid, expected, &[0], TOL);
        replay_common::blend::assert_step(&output.solid, expected, TOL);
        std::fs::remove_file(path).unwrap();
    }

    #[test]
    fn equal_parallel_cylinder_chamfers_preserve_both_chords() {
        for index in 0..3 {
            for moved in [false, true] {
                check(index, None, moved, None);
            }
        }
    }
    #[test]
    fn unequal_parallel_cylinder_chamfers_preserve_reference_sides() {
        for index in 0..3 {
            for reference in [0, 1] {
                for moved in [false, true] {
                    check(index, Some(reference), moved, None);
                }
            }
        }
    }
    #[test]
    fn convex_parallel_cylinder_angles_preserve_reference_contacts() {
        for index in 0..2 {
            for reference in [0, 1] {
                for angle in [30., 45.] {
                    for moved in [false, true] {
                        check(index, Some(reference), moved, Some(angle));
                    }
                }
            }
        }
    }
    #[test]
    fn concave_parallel_cylinder_angles_preserve_reference_contacts() {
        for reference in [0, 1] {
            for moved in [false, true] {
                check(2, Some(reference), moved, Some(30.));
            }
        }
    }
    #[test]
    fn parallel_cylinder_angles_reject_oversized_chord() {
        let (step, mut task) = fixture(0);
        let path = std::env::temp_dir().join(format!(
            "truck-parallel-cylinder-angle-size-{}.step",
            std::process::id()
        ));
        std::fs::write(&path, step).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        let chosen = &mut task["selection"][0];
        chosen["mode"] = json!("distance-angle");
        chosen["distance"] = json!(8.);
        chosen["angle_degrees"] = json!(30.);
        chosen["reference_cylinder"] = json!({"origin":[0.,0.,0.],"axis":[0.,0.,1.],"radius":5.});
        let error = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap_err();
        assert_eq!(error["status"], "unhandled-intent");
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn parallel_cylinder_angles_reject_missing_intersection() {
        let (step, mut task) = fixture(2);
        let path = std::env::temp_dir().join(format!(
            "truck-parallel-cylinder-angle-{}.step",
            std::process::id()
        ));
        std::fs::write(&path, step).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        let chosen = &mut task["selection"][0];
        chosen["mode"] = json!("distance-angle");
        chosen["angle_degrees"] = json!(45.);
        chosen["reference_cylinder"] = json!({"origin":[0.,0.,0.],"axis":[0.,0.,1.],"radius":5.});
        let error = chamfer_distance_selection(&input, &[chosen.clone()], true).unwrap_err();
        assert_eq!(error["status"], "unhandled-intent");
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn parallel_cylinder_chords_reject_either_oversized_side() {
        let (step, task) = fixture(1);
        let path = std::env::temp_dir().join(format!(
            "truck-parallel-cylinder-guards-{}.step",
            std::process::id()
        ));
        std::fs::write(&path, step).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        for distances in [[8., 0.4], [0.8, 7.]] {
            let mut chosen = task["selection"][0].clone();
            chosen["mode"] = json!("two-distances");
            chosen["distances"] = json!(distances);
            chosen["reference_cylinder"] =
                json!({"origin":[0.,0.,0.],"axis":[0.,0.,1.],"radius":5.});
            let error = chamfer_distance_selection(&input, &[chosen], true).unwrap_err();
            assert_eq!(error["status"], "unhandled-intent");
            assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        }
        std::fs::remove_file(path).unwrap();
    }
}

#[cfg(test)]
mod cylindrical_terminal_fan_tests {
    use super::*;

    fn check(split: bool, mode: usize, count: usize, moved: bool) {
        let (radius, halfwidth, level, height): (f64, f64, f64, f64) = (5., 2., 5., 10.);
        let planar: f64 = 0.7;
        let wall = [0.7, 0.5, 0.7 / 3_f64.sqrt()][mode];
        let initial = std::f64::consts::PI * radius * radius * height
            - level
                * (halfwidth * (radius * radius - halfwidth * halfwidth).sqrt()
                    + radius * radius * (halfwidth / radius).asin());
        let primitive = |y: f64| {
            (y * (radius * radius - y * y).sqrt() + radius * radius * (y / radius).asin()) / 2.
        };
        let moment = |y: f64| -(radius * radius - y * y).powf(1.5) / 3.;
        let lower = halfwidth - planar;
        let added = wall / planar
            * (moment(halfwidth)
                - moment(lower)
                - lower * (primitive(halfwidth) - primitive(lower)));
        let scale: f64 = if moved { 0.2 } else { 1. };
        let expected = (initial + count as f64 * added) * scale.powi(3);
        let transform = if moved {
            Matrix4::from_translation(Vector3::new(13., -7., 23.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
        } else {
            Matrix4::identity()
        } * Matrix4::from_scale(scale);
        let inverse = transform.invert().unwrap();
        let directory = std::env::temp_dir().join(format!(
            "truck-cylinder-terminal-{}-{split}-{mode}-{count}-{moved}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        let step = if split {
            include_str!("../tests/fixtures/chamfer-cylindrical-terminal-fan/split.step")
        } else {
            include_str!("../tests/fixtures/chamfer-cylindrical-terminal-fan/unsplit.step")
        };
        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
        let mut input =
            builder::transformed(&import(&format!("{prefix}.input.step")).unwrap(), transform);
        if moved {
            input = Solid::new(
                input
                    .boundaries()
                    .iter()
                    .map(|s| s.iter().cloned().rev().collect())
                    .collect(),
            );
        }
        replay_common::assert_solid(&input, initial * scale.powi(3), &[0], TOL);
        let prepared = prepare_for_step(&input.compress(), CHAMFER_STEP_TOL).unwrap();
        let step = StepDisplay::new(
            Default::default(),
            StepDesign::from_model(StepModel::from(&prepared)),
        )
        .to_string();
        std::fs::write(format!("{prefix}.input.step"), &step).unwrap();
        let mut task: Value = serde_json::from_str(
            [
                include_str!("../tests/fixtures/chamfer-cylindrical-terminal-fan/equal.json"),
                include_str!("../tests/fixtures/chamfer-cylindrical-terminal-fan/distances.json"),
                include_str!("../tests/fixtures/chamfer-cylindrical-terminal-fan/angle.json"),
            ][mode],
        )
        .unwrap();
        task["selection"].as_array_mut().unwrap().truncate(count);
        for chosen in task["selection"].as_array_mut().unwrap() {
            let transform_points = |member: &mut Value| {
                let points = member["points"].as_array_mut().unwrap();
                for p in points.iter_mut() {
                    let q =
                        transform.transform_point(Point3::from_vec(captured_vector(p).unwrap()));
                    *p = json!([q.x, q.y, q.z]);
                }
                if moved {
                    points.reverse();
                }
            };
            transform_points(chosen);
            for member in chosen["contour_edges"].as_array_mut().unwrap() {
                transform_points(member);
            }
            if let Some(d) = chosen["distance"].as_f64() {
                chosen["distance"] = json!(d * scale);
            }
            if let Some(distances) = chosen["distances"].as_array_mut() {
                for d in distances {
                    *d = json!(d.as_f64().unwrap() * scale);
                }
            }
            if chosen["reference_plane"].is_object() {
                let reference = &mut chosen["reference_plane"];
                let origin = transform.transform_point(Point3::from_vec(
                    captured_vector(&reference["origin"]).unwrap(),
                ));
                let normal = transform
                    .transform_vector(captured_vector(&reference["normal"]).unwrap())
                    .normalize();
                reference["origin"] = json!([origin.x, origin.y, origin.z]);
                reference["normal"] = json!([normal.x, normal.y, normal.z]);
            }
        }
        if moved {
            task["selection"].as_array_mut().unwrap().reverse();
        }
        let before = serde_json::to_string(&input.compress()).unwrap();
        let selected =
            chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                .unwrap();
        assert_eq!(selected.len(), count);
        let assignments: Vec<_> = selected.iter().map(|(edge, d)| (edge.id(), *d)).collect();
        let output =
            try_chamfer_solid_edges_with_distances(&input, &assignments, &[], TOL).unwrap();
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        replay_common::assert_solid(&output.solid, expected, &[0], TOL);
        replay_common::blend::assert_step(&output.solid, expected, TOL);
        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
        let result = replay(prefix, &Cell::new("start")).unwrap();
        assert_eq!(result["status"], "operation-succeeded", "{result}");
        assert_eq!(result["selected_edges"], count);
        for field in [
            "input_unchanged",
            "geometry_consistent",
            "mesh_closed",
            "step_prepared",
        ] {
            assert_eq!(result[field], true, "{field}: {result}");
        }
        assert_eq!(
            step,
            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap()
        );
        let output = import(&format!("{prefix}.truck.step")).unwrap();
        replay_common::assert_solid(&output, expected, &[0], TOL);
        replay_common::blend::assert_step(&output, expected, TOL);
        for sign in [1., -1.].into_iter().take(count) {
            let targets = [
                Point3::new(0., sign * halfwidth, level - wall),
                Point3::new(
                    (radius * radius - halfwidth * halfwidth).sqrt(),
                    sign * halfwidth,
                    level - wall,
                ),
                Point3::new(0., sign * lower, level),
                Point3::new(
                    (radius * radius - lower * lower).sqrt(),
                    sign * lower,
                    level,
                ),
            ];
            for target in targets {
                assert!(output
                    .vertex_iter()
                    .any(|v| inverse.transform_point(v.point()).distance(target) < 1e-6));
            }
            let normal = Vector3::new(0., -sign * wall / planar, -1.).normalize();
            let bevels: Vec<_> = output
                .face_iter()
                .filter(|f| {
                    matches!(
                        f.oriented_surface().elementary(),
                        Some((Elementary::Plane(_), _))
                    ) && inverse
                        .transform_vector(f.oriented_surface().normal(0., 0.))
                        .normalize()
                        .dot(normal)
                        > 1. - 1e-8
                })
                .collect();
            assert_eq!(bevels.len(), 1);
            for point in bevels[0].vertex_iter() {
                assert!(
                    (inverse.transform_point(point.point()) - targets[0])
                        .dot(normal)
                        .abs()
                        < 1e-6
                );
            }
        }
        std::fs::remove_dir_all(directory).unwrap();
    }

    #[test]
    fn split_cylindrical_terminal_fans_preserve_chamfer_material() {
        for mode in 0..3 {
            for count in [1, 2] {
                for moved in [false, true] {
                    check(true, mode, count, moved);
                }
            }
        }
    }
    #[test]
    fn unsplit_cylindrical_ends_preserve_chamfer_material() {
        for mode in 0..3 {
            for count in [1, 2] {
                for moved in [false, true] {
                    check(false, mode, count, moved);
                }
            }
        }
    }
}

#[cfg(test)]
mod tilted_cap_distance_tests {
    use super::*;

    #[test]
    fn imported_tilted_angle_contacts_join_and_preserve_material() {
        let (step, task) = fixture(2);
        for reverse in [false, true] {
            let directory = std::env::temp_dir().join(format!(
                "truck-tilted-angle-{}-{reverse}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let prefix = directory.join("001");
            let prefix = prefix.to_str().unwrap();
            std::fs::write(format!("{prefix}.input.step"), step).unwrap();
            let mut task = task.clone();
            let chosen = &mut task["selection"][0];
            chosen["mode"] = json!("distance-angle");
            chosen["distance"] = json!(0.1);
            chosen["angle_degrees"] = json!(60.);
            chosen.as_object_mut().unwrap().remove("reference_plane");
            chosen.as_object_mut().unwrap().remove("distances");
            chosen["reference_cylinder"] =
                json!({"origin":[0.6,0.4,0.],"axis":[0.,0.,1.],"radius":0.4});
            if reverse {
                chosen["points"].as_array_mut().unwrap().reverse();
                for edge in chosen["contour_edges"].as_array_mut().unwrap() {
                    edge["points"].as_array_mut().unwrap().reverse();
                }
                chosen["contour_edges"].as_array_mut().unwrap().reverse();
            }
            std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
            let result = replay(prefix, &Cell::new("start")).unwrap();
            assert_eq!(result["status"], "operation-succeeded", "{result}");
            assert_eq!(result["selected_edges"], 3);
            for field in [
                "input_unchanged",
                "geometry_consistent",
                "mesh_closed",
                "step_prepared",
            ] {
                assert_eq!(result[field], true, "{field}: {result}");
            }
            let output = import(&format!("{prefix}.truck.step")).unwrap();
            replay_common::assert_solid(&output, 0.7237600653608591, &[0], 0.0001);
            replay_common::blend::assert_step(&output, 0.7237600653608591, 0.0001);
            assert_eq!(
                std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                step
            );
            std::fs::remove_dir_all(directory).unwrap();
        }
    }

    fn fixture(degrees: i32) -> (&'static str, Value) {
        let (step, task) = match degrees {
            0 => (
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle0.step"),
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle0.json"),
            ),
            2 => (
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle2.step"),
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle2.json"),
            ),
            -2 => (
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle-2.step"),
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle-2.json"),
            ),
            10 => (
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle10.step"),
                include_str!("../tests/fixtures/tilted-cap-chamfers/angle10.json"),
            ),
            _ => unreachable!(),
        };
        (step, serde_json::from_str(task).unwrap())
    }

    fn same_support(a: &Elementary, b: &Elementary) -> bool {
        match (a, b) {
            (Elementary::Plane(a), Elementary::Plane(b)) => {
                a.normal().cross(b.normal()).magnitude() < 1e-8
                    && (a.origin() - b.origin()).dot(a.normal()).abs() < 1e-8
            }
            (
                Elementary::Cylinder {
                    origin: a,
                    axis: u,
                    radius: r,
                },
                Elementary::Cylinder {
                    origin: b,
                    axis: v,
                    radius: s,
                },
            ) => {
                u.cross(*v).magnitude() < 1e-8
                    && (a - b).cross(*u).magnitude() < 1e-8
                    && (r - s).abs() < 1e-8
            }
            _ => false,
        }
    }

    fn assert_contacts(
        input: &Solid,
        output: &Solid,
        selected: &[(Edge, [f64; 2])],
        cap: f64,
        wall: f64,
    ) {
        let originals: Vec<_> = input
            .face_iter()
            .filter_map(|f| f.oriented_surface().elementary())
            .collect();
        let selected_supports: Vec<_> = input
            .face_iter()
            .filter(|f| {
                f.edge_iter()
                    .any(|e| selected.iter().any(|(q, _)| q.id() == e.id()))
            })
            .filter_map(|f| f.oriented_surface().elementary())
            .collect();
        let supports: Vec<_> = output
            .face_iter()
            .filter_map(|f| {
                let (surface, _) = f.oriented_surface().elementary()?;
                originals
                    .iter()
                    .any(|(s, _)| same_support(&surface, s))
                    .then_some((f.id(), surface))
            })
            .collect();
        let mut seen = HashSet::new();
        let mut samples = [0; 2];
        for edge in output.edge_iter().filter(|e| seen.insert(e.id())) {
            let adjacent: Vec<_> = output
                .face_iter()
                .filter(|f| f.edge_iter().any(|e| e.id() == edge.id()))
                .collect();
            let retained: Vec<_> = adjacent
                .iter()
                .filter_map(|f| supports.iter().find(|(id, _)| *id == f.id()))
                .collect();
            if retained.len() != 1 {
                continue;
            }
            if !selected_supports
                .iter()
                .any(|(s, _)| same_support(s, &retained[0].1))
            {
                continue;
            }
            let cap_side =
                matches!(&retained[0].1, Elementary::Plane(p) if p.normal().z.abs() > 0.9);
            let expected = if cap_side { cap } else { wall };
            let curve = edge.oriented_curve();
            let (a, b) = curve.range_tuple();
            for i in 0..=32 {
                let point = curve.subs(a + (b - a) * i as f64 / 32.);
                let distance = selected
                    .iter()
                    .map(|(e, _)| {
                        let c = e.oriented_curve();
                        let (a, b) = c.range_tuple();
                        let t = c
                            .search_nearest_parameter(point, None, 100)
                            .unwrap()
                            .clamp(a, b);
                        point.distance(c.subs(t))
                    })
                    .fold(f64::INFINITY, f64::min);
                assert!(
                    (distance - expected).abs() < TOL,
                    "contact setback {distance}, expected {expected}, support {:?}, point {point:?}", retained[0].1
                );
                samples[usize::from(cap_side)] += 1;
            }
        }
        assert_eq!(samples, [99, 99]);
    }

    fn check(degrees: i32, cap: f64, wall: f64, expected: f64, tolerance: f64) {
        let (step, task) = fixture(degrees);
        for cylinder_reference in [false, true] {
            for reverse in [false, true] {
                let directory = std::env::temp_dir().join(format!(
                    "truck-tilted-two-distance-{}-{degrees}-{cap}-{wall}-{cylinder_reference}-{reverse}",
                    std::process::id()
                ));
                std::fs::create_dir_all(&directory).unwrap();
                let prefix = directory.join("001");
                let prefix = prefix.to_str().unwrap();
                std::fs::write(format!("{prefix}.input.step"), step).unwrap();
                let mut task = task.clone();
                let chosen = &mut task["selection"][0];
                chosen["distances"] = json!([cap, wall]);
                if cylinder_reference {
                    chosen.as_object_mut().unwrap().remove("reference_plane");
                    chosen["reference_cylinder"] = json!({
                        "origin":[0.6,0.4,0.], "axis":[0.,0.,1.], "radius":0.4
                    });
                    chosen["distances"] = json!([wall, cap]);
                }
                if reverse {
                    chosen["points"].as_array_mut().unwrap().reverse();
                    for edge in chosen["contour_edges"].as_array_mut().unwrap() {
                        edge["points"].as_array_mut().unwrap().reverse();
                    }
                    chosen["contour_edges"].as_array_mut().unwrap().reverse();
                }
                let input = import(&format!("{prefix}.input.step")).unwrap();
                let before = serde_json::to_string(&input.compress()).unwrap();
                let selected =
                    chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                        .expect(
                            "tilted two-distance requests have explicit reference-side assignments",
                        );
                assert_eq!(selected.len(), 3);
                for (edge, distances) in &selected {
                    let cap_face = input
                        .face_iter()
                        .find(|f| {
                            f.edge_iter().any(|e| e.id() == edge.id())
                                && matches!(f.oriented_surface().elementary(),
                                    Some((Elementary::Plane(p), _)) if p.normal().z.abs() > 0.9)
                        })
                        .unwrap();
                    let boundary = cap_face.edge_iter().find(|e| e.id() == edge.id()).unwrap();
                    let side = usize::from(boundary.front() != edge.front());
                    assert_eq!(distances[side], cap);
                    assert_eq!(distances[1 - side], wall);
                }
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
                let result = replay(prefix, &Cell::new("start")).unwrap();
                assert_eq!(result["status"], "operation-succeeded", "{result}");
                assert_eq!(result["selected_edges"], 3);
                for field in [
                    "input_unchanged",
                    "geometry_consistent",
                    "mesh_closed",
                    "step_prepared",
                ] {
                    assert_eq!(result[field], true, "{field}: {result}");
                }
                let output = import(&format!("{prefix}.truck.step")).unwrap();
                assert_contacts(&input, &output, &selected, cap, wall);
                let volume = if degrees == 0 {
                    // Exact cones/circles and fitted supports can choose different
                    // chords. Compare both meshes to the independent material integral.
                    let coarse = result["mesh_volume"].as_f64().unwrap();
                    assert!(
                        (coarse - expected).abs() < expected * TOL,
                        "coarse volume {coarse}, expected {expected}"
                    );
                    output.triangulation(tolerance).to_polygon().volume()
                } else {
                    result["mesh_volume"].as_f64().unwrap()
                };
                assert!((volume - expected).abs() < expected * tolerance);
                replay_common::assert_solid(&output, expected, &[0], tolerance);
                replay_common::blend::assert_step(&output, expected, tolerance);
                assert_eq!(
                    std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                    step
                );
                std::fs::remove_dir_all(directory).unwrap();
            }
        }
    }

    #[test]
    fn tilted_two_distance_requests_preserve_reference_sides_and_material() {
        for (degrees, first, second) in [
            (2, 0.7215788135717496, 0.7220729149682258),
            (-2, 0.7542779686410115, 0.7548021492349541),
            (10, 0.6554324578649225, 0.655806718429273),
        ] {
            check(degrees, 0.1, 0.2, first, 0.001);
            check(degrees, 0.2, 0.1, second, 0.001);
        }
    }

    #[test]
    fn horizontal_two_distance_requests_preserve_independent_material() {
        let radius = 0.4;
        let input = 0.782539615254126 * (1. - radius * radius * (1. - std::f64::consts::PI / 4.));
        for (cap, wall) in [(0.1, 0.2), (0.2, 0.1)] {
            let removed = cap * wall / 2. * (1.2 + std::f64::consts::PI / 2. * (radius - cap / 3.));
            check(0, cap, wall, input - removed, 1e-6);
        }
    }

    #[test]
    fn tilted_distance_angle_requests_preserve_variable_section_constraints() {
        for degrees in [-2, 2, 10] {
            let (step, mut task) = fixture(degrees);
            let directory = std::env::temp_dir().join(format!(
                "truck-tilted-angle-{}-{degrees}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let solid = import(path.to_str().unwrap()).unwrap();
            let before = serde_json::to_string(&solid.compress()).unwrap();
            let chosen = &mut task["selection"][0];
            chosen["mode"] = json!("distance-angle");
            chosen["distance"] = json!(0.1);
            chosen["angle_degrees"] = json!(60.);
            chosen.as_object_mut().unwrap().remove("distances");
            let selected =
                chamfer_selection(&solid, task["selection"].as_array().unwrap(), true).unwrap();
            assert_eq!(selected.len(), 3);
            for (edge, parameters) in selected {
                let ChamferParameters::Angle {
                    distance,
                    radians,
                    reference,
                } = parameters
                else {
                    panic!("expected variable angle constraint")
                };
                assert_eq!(distance, 0.1);
                assert!((radians - 60_f64.to_radians()).abs() < 1e-12);
                let face = solid.face_iter().find(|f| f.id() == reference).unwrap();
                assert!(face.edge_iter().any(|e| e.id() == edge.id()));
                assert!(
                    matches!(face.oriented_surface().elementary(),Some((Elementary::Plane(p),_)) if p.normal().z.abs()>0.9)
                );
            }
            assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
            assert_eq!(std::fs::read_to_string(path).unwrap(), step);
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod normal_section_reference_tests {
    use super::*;
    fn fixture(index: usize) -> (&'static str, Value) {
        let (step, task) = match index {
            0 => (
                include_str!("../tests/fixtures/normal-section-chamfer/0.input.step"),
                include_str!("../tests/fixtures/normal-section-chamfer/0.input.json"),
            ),
            1 => (
                include_str!("../tests/fixtures/normal-section-chamfer/1.input.step"),
                include_str!("../tests/fixtures/normal-section-chamfer/1.input.json"),
            ),
            2 => (
                include_str!("../tests/fixtures/normal-section-chamfer/2.input.step"),
                include_str!("../tests/fixtures/normal-section-chamfer/2.input.json"),
            ),
            3 => (
                include_str!("../tests/fixtures/normal-section-chamfer/3.input.step"),
                include_str!("../tests/fixtures/normal-section-chamfer/3.input.json"),
            ),
            _ => unreachable!(),
        };
        (step, serde_json::from_str(task).unwrap())
    }
    #[test]
    fn sampled_references_preserve_normal_section_distances_and_material() {
        for index in 0..4 {
            let (step, task) = fixture(index);
            let matrix = if index % 2 == 0 {
                Matrix4::identity()
            } else {
                Matrix4::from_translation(Vector3::new(0.3, -0.2, 0.1))
                    * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7))
            };
            let inverse = matrix.invert().unwrap();
            let curvature: f64 = if index < 2 { 0.8 } else { -0.4 };
            for wall_reference in [false, true] {
                for reverse in [false, true] {
                    for (cap, wall) in [(0.3_f64, 0.2), (0.2, 0.3), (0.2, 0.2)] {
                        let dir=std::env::temp_dir().join(format!("truck-normal-section-{}-{index}-{wall_reference}-{reverse}-{cap}-{wall}",std::process::id()));
                        std::fs::create_dir_all(&dir).unwrap();
                        let prefix = dir.join("001");
                        let prefix = prefix.to_str().unwrap();
                        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
                        let mut task = task.clone();
                        let chosen = &mut task["selection"][0];
                        chosen["distances"] = json!([cap, wall]);
                        if wall_reference {
                            chosen.as_object_mut().unwrap().remove("reference_sample");
                            let p = matrix.transform_point(Point3::origin());
                            let n = matrix.transform_vector(Vector3::unit_x());
                            chosen["reference_plane"] =
                                json!({"origin":[p.x,p.y,p.z],"normal":[n.x,n.y,n.z]});
                            chosen["distances"] = json!([wall, cap]);
                        }
                        if reverse {
                            chosen["points"].as_array_mut().unwrap().reverse();
                            for edge in chosen["contour_edges"].as_array_mut().unwrap() {
                                edge["points"].as_array_mut().unwrap().reverse();
                            }
                            if !chosen["reference_sample"].is_null() {
                                for q in
                                    chosen["reference_sample"]["normal"].as_array_mut().unwrap()
                                {
                                    *q = json!(-q.as_f64().unwrap());
                                }
                            }
                        }
                        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
                        let result = replay(prefix, &Cell::new("start")).unwrap();
                        assert_eq!(result["status"], "operation-succeeded", "{result}");
                        assert_eq!(result["selected_edges"], 1);
                        for field in [
                            "input_unchanged",
                            "geometry_consistent",
                            "mesh_closed",
                            "step_prepared",
                        ] {
                            assert_eq!(result[field], true, "{field}: {result}");
                        }
                        let output = import(&format!("{prefix}.truck.step")).unwrap();
                        let x = cap
                            * (2. / (1. + (1. + 4. * curvature * curvature * cap * cap).sqrt()))
                                .sqrt();
                        let expected =
                            1. + curvature / 3. - wall * x / 2. + curvature * x.powi(3) / 6.;
                        replay_common::assert_solid(&output, expected, &[0], 1e-6);
                        replay_common::blend::assert_step(&output, expected, 2e-6);
                        let mut seen = HashSet::new();
                        let mut counts = [0; 2];
                        for edge in output.edge_iter().filter(|e| seen.insert(e.id())) {
                            let c = edge.oriented_curve();
                            let (a, b) = c.range_tuple();
                            let mid = inverse.transform_point(c.subs((a + b) / 2.));
                            let side = if mid.x.abs() < 1e-6 && (mid.z - (1. - wall)).abs() < 1e-6 {
                                0
                            } else if (mid.x - x).abs() < 1e-6
                                && (mid.z - (1. + curvature * x * x)).abs() < 1e-6
                            {
                                1
                            } else {
                                continue;
                            };
                            for i in 0..=32 {
                                let p =
                                    inverse.transform_point(c.subs(a + (b - a) * i as f64 / 32.));
                                let distance = p.distance(Point3::new(0., p.y, 1.));
                                assert!(
                                    (distance - if side == 0 { wall } else { cap }).abs() < 1e-6
                                );
                                counts[side] += 1;
                            }
                        }
                        assert_eq!(counts, [33, 33]);
                        assert_eq!(
                            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                            step
                        );
                        std::fs::remove_dir_all(dir).unwrap();
                    }
                }
            }
        }
    }
    #[test]
    fn sampled_references_reject_missing_ambiguous_and_invalid_witnesses() {
        let (step, task) = fixture(0);
        let dir = std::env::temp_dir().join(format!(
            "truck-normal-section-guards-{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("input.step");
        std::fs::write(&path, step).unwrap();
        let input = import(path.to_str().unwrap()).unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        for kind in ["missing", "zero-normal", "other-face", "ambiguous", "angle"] {
            let mut task = task.clone();
            let q = &mut task["selection"][0];
            let expected = match kind {
                "missing" => {
                    q.as_object_mut().unwrap().remove("reference_sample");
                    "unhandled-intent"
                }
                "zero-normal" => {
                    q["reference_sample"]["normal"] = json!([0., 0., 0.]);
                    "harness-error"
                }
                "other-face" => {
                    q["reference_sample"]["point"] = json!([5., 5., 5.]);
                    "selection-unmatched"
                }
                "ambiguous" => {
                    q["reference_plane"] = json!({"origin":[0.,0.,0.],"normal":[1.,0.,0.]});
                    "harness-error"
                }
                "angle" => {
                    q["mode"] = json!("distance-angle");
                    q["distance"] = json!(0.3);
                    q["angle_degrees"] = json!(30.);
                    "unhandled-intent"
                }
                _ => unreachable!(),
            };
            if kind == "angle" {
                let selected =
                    chamfer_selection(&input, task["selection"].as_array().unwrap(), true).unwrap();
                assert_eq!(selected.len(), 1);
                let ChamferParameters::Angle {
                    distance,
                    radians,
                    reference,
                } = selected[0].1
                else {
                    panic!("expected variable angle constraint")
                };
                assert_eq!(distance, 0.3);
                assert!((radians - 30_f64.to_radians()).abs() < 1e-12);
                let face = input.face_iter().find(|f| f.id() == reference).unwrap();
                assert!(face.edge_iter().any(|e| e.id() == selected[0].0.id()));
                assert!(face.oriented_surface().elementary().is_none());
            } else {
                let result =
                    chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                        .unwrap_err();
                assert_eq!(result["status"], expected, "{kind}: {result}");
            }
            assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        }
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn sampled_reference_angles_preserve_contacts_and_material() {
        for index in 0..4 {
            let (step, task) = fixture(index);
            let matrix = if index % 2 == 0 {
                Matrix4::identity()
            } else {
                Matrix4::from_translation(Vector3::new(0.3, -0.2, 0.1))
                    * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7))
            };
            let inverse = matrix.invert().unwrap();
            let curvature: f64 = if index < 2 { 0.8 } else { -0.4 };
            for wall_reference in [false, true] {
                for reverse in [false, true] {
                    for degrees in [30_f64, 45., 60.] {
                        let d = 0.1_f64;
                        let tangent = degrees.to_radians().tan();
                        let x = if wall_reference {
                            2. * d
                                / (1. / tangent
                                    + (1. / (tangent * tangent) - 4. * curvature * d).sqrt())
                        } else {
                            d * (2. / (1. + (1. + 4. * curvature * curvature * d * d).sqrt()))
                                .sqrt()
                        };
                        let wall = if wall_reference {
                            d
                        } else {
                            x * (2. * curvature * x + tangent) / (1. - 2. * curvature * x * tangent)
                                - curvature * x * x
                        };
                        let cap = (x * x + curvature * curvature * x.powi(4)).sqrt();
                        let dir = std::env::temp_dir().join(format!(
                            "truck-normal-angle-{}-{index}-{wall_reference}-{reverse}-{cap}-{wall}",
                            std::process::id()
                        ));
                        std::fs::create_dir_all(&dir).unwrap();
                        let prefix = dir.join("001");
                        let prefix = prefix.to_str().unwrap();
                        std::fs::write(format!("{prefix}.input.step"), step).unwrap();
                        let mut task = task.clone();
                        let chosen = &mut task["selection"][0];
                        chosen["mode"] = json!("distance-angle");
                        chosen["distance"] = json!(d);
                        chosen["angle_degrees"] = json!(degrees);
                        chosen.as_object_mut().unwrap().remove("distances");
                        if wall_reference {
                            chosen.as_object_mut().unwrap().remove("reference_sample");
                            let p = matrix.transform_point(Point3::origin());
                            let n = matrix.transform_vector(Vector3::unit_x());
                            chosen["reference_plane"] =
                                json!({"origin":[p.x,p.y,p.z],"normal":[n.x,n.y,n.z]});
                        }
                        if reverse {
                            chosen["points"].as_array_mut().unwrap().reverse();
                            for edge in chosen["contour_edges"].as_array_mut().unwrap() {
                                edge["points"].as_array_mut().unwrap().reverse();
                            }
                            if !chosen["reference_sample"].is_null() {
                                for q in
                                    chosen["reference_sample"]["normal"].as_array_mut().unwrap()
                                {
                                    *q = json!(-q.as_f64().unwrap());
                                }
                            }
                        }
                        std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
                        let result = replay(prefix, &Cell::new("start")).unwrap();
                        assert_eq!(result["status"], "operation-succeeded", "{result}");
                        assert_eq!(result["selected_edges"], 1);
                        for field in [
                            "input_unchanged",
                            "geometry_consistent",
                            "mesh_closed",
                            "step_prepared",
                        ] {
                            assert_eq!(result[field], true, "{field}: {result}");
                        }
                        let output = import(&format!("{prefix}.truck.step")).unwrap();
                        let x = cap
                            * (2. / (1. + (1. + 4. * curvature * curvature * cap * cap).sqrt()))
                                .sqrt();
                        let expected =
                            1. + curvature / 3. - wall * x / 2. + curvature * x.powi(3) / 6.;
                        replay_common::assert_solid(&output, expected, &[0], 1e-6);
                        replay_common::blend::assert_step(&output, expected, 2e-6);
                        let mut seen = HashSet::new();
                        let mut counts = [0; 2];
                        for edge in output.edge_iter().filter(|e| seen.insert(e.id())) {
                            let c = edge.oriented_curve();
                            let (a, b) = c.range_tuple();
                            let mid = inverse.transform_point(c.subs((a + b) / 2.));
                            let side = if mid.x.abs() < 1e-6 && (mid.z - (1. - wall)).abs() < 1e-6 {
                                0
                            } else if (mid.x - x).abs() < 1e-6
                                && (mid.z - (1. + curvature * x * x)).abs() < 1e-6
                            {
                                1
                            } else {
                                continue;
                            };
                            for i in 0..=32 {
                                let p =
                                    inverse.transform_point(c.subs(a + (b - a) * i as f64 / 32.));
                                let distance = p.distance(Point3::new(0., p.y, 1.));
                                assert!(
                                    (distance - if side == 0 { wall } else { cap }).abs() < 1e-6
                                );
                                assert!((p.x - if side == 0 { 0. } else { x }).abs() < 1e-6);
                                assert!(
                                    (p.z - if side == 0 {
                                        1. - wall
                                    } else {
                                        1. + curvature * x * x
                                    })
                                    .abs()
                                        < 1e-6
                                );
                                counts[side] += 1;
                            }
                        }
                        assert_eq!(counts, [33, 33]);
                        assert_eq!(
                            std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                            step
                        );
                        std::fs::remove_dir_all(dir).unwrap();
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod curved_terminal_junction_tests {
    use super::*;

    #[test]
    fn native_curved_terminals_preserve_corner_material_and_selection() {
        let fixtures = [
            (
                "B1",
                include_str!("../tests/fixtures/curved-terminal-junctions/B1.input.step"),
                include_str!("../tests/fixtures/curved-terminal-junctions/B1.input.json"),
                192228.5689376752,
            ),
            (
                "B5",
                include_str!("../tests/fixtures/curved-terminal-junctions/B5.input.step"),
                include_str!("../tests/fixtures/curved-terminal-junctions/B5.input.json"),
                589069.0945907312,
            ),
            (
                "B9",
                include_str!("../tests/fixtures/curved-terminal-junctions/B9.input.step"),
                include_str!("../tests/fixtures/curved-terminal-junctions/B9.input.json"),
                517493.9339978154,
            ),
            (
                "C4",
                include_str!("../tests/fixtures/curved-terminal-junctions/C4.input.step"),
                include_str!("../tests/fixtures/curved-terminal-junctions/C4.input.json"),
                1568360.953636779,
            ),
        ];
        check(&fixtures);
    }

    fn check(fixtures: &[(&str, &str, &str, f64)]) {
        for &(name, step, intent, expected) in fixtures {
            for reverse in [false, true] {
                let directory = std::env::temp_dir().join(format!(
                    "truck-curved-terminal-{}-{name}-{reverse}",
                    std::process::id()
                ));
                std::fs::create_dir_all(&directory).unwrap();
                let prefix = directory.join("001");
                let prefix = prefix.to_str().unwrap();
                let mut task: Value = serde_json::from_str(intent).unwrap();
                if reverse {
                    task["selection"].as_array_mut().unwrap().reverse();
                    for selected in task["selection"].as_array_mut().unwrap() {
                        selected["points"].as_array_mut().unwrap().reverse();
                    }
                    task["contours"].as_array_mut().unwrap().reverse();
                    for contour in task["contours"].as_array_mut().unwrap() {
                        contour["edges"].as_array_mut().unwrap().reverse();
                        for edge in contour["edges"].as_array_mut().unwrap() {
                            edge["points"].as_array_mut().unwrap().reverse();
                        }
                    }
                }
                std::fs::write(format!("{prefix}.input.step"), step).unwrap();
                std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
                let result = replay(prefix, &Cell::new("start")).unwrap();
                assert_eq!(result["status"], "operation-succeeded", "{name}: {result}");
                assert_eq!(result["selected_edges"], 3);
                assert_eq!(result["selection_scope"], "native-contours");
                for field in [
                    "input_unchanged",
                    "geometry_consistent",
                    "mesh_closed",
                    "step_prepared",
                ] {
                    assert_eq!(result[field], true, "{name} {field}: {result}");
                }
                let input = import(&format!("{prefix}.input.step")).unwrap();
                let selected = fillet_contour_selection(&input, &task).unwrap();
                let assignments: Vec<_> = selected
                    .iter()
                    .map(|(edge, radius)| (edge.id(), *radius))
                    .collect();
                let solid = try_fillet_solid_edges_with_radii(&input, &assignments, TOL)
                    .unwrap()
                    .solid;
                replay_common::assert_solid(&solid, expected, &[0], TOL);
                replay_common::blend::assert_step(&solid, expected, TOL);
                let output = import(&format!("{prefix}.truck.step")).unwrap();
                replay_common::assert_topology(&output, &[0]);
                replay_common::blend::assert_step(&output, expected, TOL);
                let tight =
                    replay_task(prefix, &Cell::new("start"), &task, 3, TOLERANCE / 10., None)
                        .unwrap();
                assert_eq!(tight["status"], "operation-succeeded", "{name}: {tight}");
                assert_eq!(tight["step_prepared"], true);
                let output = import(&format!("{prefix}.truck.step")).unwrap();
                replay_common::assert_solid(&output, expected, &[0], TOL);
                replay_common::blend::assert_step(&output, expected, TOL);
                assert_eq!(
                    std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                    step
                );
                std::fs::remove_dir_all(directory).unwrap();
            }
        }
    }

    #[test]
    fn native_separated_corner_and_rim_preserve_material_and_selection() {
        check(&[(
            "Q2",
            include_str!("../tests/fixtures/separated-fillet-components/Q2.input.step"),
            include_str!("../tests/fixtures/separated-fillet-components/Q2.input.json"),
            2.1864163191624213,
        )]);
    }

    #[test]
    fn native_cylindrical_corners_preserve_material_and_selection() {
        check(&[
            (
                "B3",
                include_str!("../tests/fixtures/cylindrical-corner-junctions/B3.input.step"),
                include_str!("../tests/fixtures/cylindrical-corner-junctions/B3.input.json"),
                190760.57996317057,
            ),
            (
                "B7",
                include_str!("../tests/fixtures/cylindrical-corner-junctions/B7.input.step"),
                include_str!("../tests/fixtures/cylindrical-corner-junctions/B7.input.json"),
                580239.2966730265,
            ),
        ]);
    }

    #[test]
    fn native_polar_terminal_preserves_corner_material_and_selection() {
        check(&[(
            "E2",
            include_str!("../tests/fixtures/polar-terminal-junctions/E2.input.step"),
            include_str!("../tests/fixtures/polar-terminal-junctions/E2.input.json"),
            3479626.174979871,
        )]);
    }
}

#[cfg(test)]
mod chamfer_transition_orientation_tests {
    use super::*;
    #[test]
    fn native_unequal_convex_transitions_preserve_closed_material() {
        let step = include_str!("../tests/fixtures/chamfer-transition-orientation/A1.input.step");
        let intent = include_str!("../tests/fixtures/chamfer-transition-orientation/A1.input.json");
        for reverse in [false, true] {
            let directory = std::env::temp_dir().join(format!(
                "truck-chamfer-transition-{}-{reverse}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let prefix = directory.join("001");
            let prefix = prefix.to_str().unwrap();
            let mut task: Value = serde_json::from_str(intent).unwrap();
            if reverse {
                task["selection"].as_array_mut().unwrap().reverse();
                for edge in task["selection"].as_array_mut().unwrap() {
                    edge["points"].as_array_mut().unwrap().reverse();
                }
            }
            std::fs::write(format!("{prefix}.input.step"), step).unwrap();
            std::fs::write(format!("{prefix}.input.json"), task.to_string()).unwrap();
            let result = replay(prefix, &Cell::new("start")).unwrap();
            assert_eq!(result["status"], "operation-succeeded", "{result}");
            assert_eq!(result["selected_edges"], 17);
            assert_eq!(result["selection_scope"], "native-contours");
            for field in [
                "input_unchanged",
                "geometry_consistent",
                "mesh_closed",
                "step_prepared",
            ] {
                assert_eq!(result[field], true, "{field}: {result}");
            }
            let input = import(&format!("{prefix}.input.step")).unwrap();
            let selected =
                chamfer_distance_selection(&input, task["selection"].as_array().unwrap(), true)
                    .unwrap();
            let assignments: Vec<_> = selected.iter().map(|(edge, d)| (edge.id(), *d)).collect();
            let solid = try_chamfer_solid_edges_with_distances(&input, &assignments, &[], TOL)
                .unwrap()
                .solid;
            replay_common::assert_solid(&solid, 1.0929679122618834, &[0], TOL);
            replay_common::blend::assert_step(&solid, 1.0929679122618834, TOL);
            let output = import(&format!("{prefix}.truck.step")).unwrap();
            replay_common::assert_solid(&output, 1.0929679122618834, &[0], TOL);
            replay_common::blend::assert_step(&output, 1.0929679122618834, TOL);
            assert_eq!(
                std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                step
            );
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod open_chamfer_terminal_tests {
    use super::*;
    #[test]
    fn native_open_chamfers_continue_to_cylindrical_terminals() {
        for (name, step, intent, volume) in [
            (
                "equal",
                include_str!("../tests/fixtures/open-chamfer-terminals/equal.input.step"),
                include_str!("../tests/fixtures/open-chamfer-terminals/equal.input.json"),
                107.06244889555366,
            ),
            (
                "distances",
                include_str!("../tests/fixtures/open-chamfer-terminals/distances.input.step"),
                include_str!("../tests/fixtures/open-chamfer-terminals/distances.input.json"),
                107.08145863251472,
            ),
            (
                "angle",
                include_str!("../tests/fixtures/open-chamfer-terminals/angle.input.step"),
                include_str!("../tests/fixtures/open-chamfer-terminals/angle.input.json"),
                107.08417532726342,
            ),
        ] {
            for reverse in [false, true] {
                let directory = std::env::temp_dir().join(format!(
                    "truck-open-chamfer-terminal-{}-{name}-{reverse}",
                    std::process::id()
                ));
                std::fs::create_dir_all(&directory).unwrap();
                let prefix = directory.join("001");
                let prefix = prefix.to_str().unwrap();
                let task: Value = serde_json::from_str(intent).unwrap();
                std::fs::write(format!("{prefix}.input.step"), step).unwrap();
                std::fs::write(format!("{prefix}.input.json"), intent).unwrap();
                let result = replay(prefix, &Cell::new("start")).unwrap();
                assert_eq!(result["status"], "operation-succeeded", "{result}");
                assert_eq!(result["selected_edges"], 1);
                assert_eq!(result["selection_scope"], "native-contours");
                for field in [
                    "input_unchanged",
                    "geometry_consistent",
                    "mesh_closed",
                    "step_prepared",
                ] {
                    assert_eq!(result[field], true, "{field}: {result}");
                }
                let input = import(&format!("{prefix}.input.step")).unwrap();
                let before = serde_json::to_string(&input.compress()).unwrap();
                let selected =
                    chamfer_selection(&input, task["selection"].as_array().unwrap(), true).unwrap();
                assert_eq!(selected.len(), 1);
                let (edge, parameters) = &selected[0];
                let mut wire: Wire = vec![edge.clone()].into();
                if reverse {
                    wire.invert();
                }
                let solid = match parameters {
                    ChamferParameters::Distances(distances) => {
                        let mut distances = *distances;
                        let boundary = input
                            .face_iter()
                            .find_map(|f| f.edge_iter().find(|e| e.id() == edge.id()))
                            .unwrap();
                        if boundary.front() != wire[0].front() {
                            distances.swap(0, 1);
                        }
                        try_chamfer_solid_along_wire(&input, &wire, distances[0], distances[1], TOL)
                    }
                    ChamferParameters::Angle {
                        distance,
                        radians,
                        reference,
                    } => try_chamfer_solid_along_wire_angle(
                        &input,
                        &wire,
                        *reference,
                        *distance,
                        Rad(*radians),
                        TOL,
                    ),
                }
                .unwrap()
                .solid;
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                replay_common::assert_solid(&solid, volume, &[0], TOL);
                replay_common::blend::assert_step(&solid, volume, TOL);
                let output = import(&format!("{prefix}.truck.step")).unwrap();
                replay_common::assert_solid(&output, volume, &[0], TOL);
                replay_common::blend::assert_step(&output, volume, TOL);
                assert_eq!(
                    std::fs::read_to_string(format!("{prefix}.input.step")).unwrap(),
                    step
                );
                std::fs::remove_dir_all(directory).unwrap();
            }
        }
    }
}

#[cfg(test)]
mod spherical_corner_tests {
    use super::*;

    #[test]
    fn native_spherical_corners_preserve_selection_material_and_step() {
        let fixtures = [
            (
                "D5",
                include_str!("../tests/fixtures/spherical-corner-junctions/D5.input.step"),
                include_str!("../tests/fixtures/spherical-corner-junctions/D5.input.json"),
                3.4342246313954865,
            ),
            (
                "D9",
                include_str!("../tests/fixtures/spherical-corner-junctions/D9.input.step"),
                include_str!("../tests/fixtures/spherical-corner-junctions/D9.input.json"),
                10.320838527307057,
            ),
            (
                "E4",
                include_str!("../tests/fixtures/spherical-corner-junctions/E4.input.step"),
                include_str!("../tests/fixtures/spherical-corner-junctions/E4.input.json"),
                3.464310439158544,
            ),
        ];
        for (name, step, intent, expected) in fixtures {
            let directory = std::env::temp_dir().join(format!(
                "truck-spherical-corner-{}-{name}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let original = import(path.to_str().unwrap()).unwrap();
            let task: Value = serde_json::from_str(intent).unwrap();
            let selection = fillet_contour_selection(&original, &task).unwrap();
            assert_eq!(selection.len(), 3);
            let matrix = Matrix4::from_scale(0.01);
            let input = builder::transformed(&original, matrix);
            let before = serde_json::to_string(&input.compress()).unwrap();
            let mut selected: Vec<_> = selection
                .iter()
                .map(|(edge, r)| {
                    let curve = edge.oriented_curve();
                    let (a, b) = curve.range_tuple();
                    let id = replay_common::blend::edge_through(
                        &input.boundaries()[0],
                        matrix.transform_point(curve.subs((a + b) / 2.)),
                    )
                    .id();
                    (id, r * 0.01)
                })
                .collect();
            for _ in 0..2 {
                let result = try_fillet_solid_edges_with_radii(&input, &selected, 0.0003).unwrap();
                assert_eq!(result.generated_faces.len(), 4);
                assert!(result.solid.is_geometric_consistent());
                replay_common::assert_solid(&result.solid, expected, &[0], 0.0003);
                replay_common::blend::assert_step(&result.solid, expected, 0.0003);
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                selected.reverse();
            }
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod conical_corner_tests {
    use super::*;

    #[test]
    fn native_conical_corners_preserve_selection_material_and_step() {
        let fixtures = [
            (
                "C2",
                include_str!("../tests/fixtures/conical-corner-junctions/C2.input.step"),
                include_str!("../tests/fixtures/conical-corner-junctions/C2.input.json"),
                0.5102133441641101,
            ),
            (
                "C6",
                include_str!("../tests/fixtures/conical-corner-junctions/C6.input.step"),
                include_str!("../tests/fixtures/conical-corner-junctions/C6.input.json"),
                1.5599191504183765,
            ),
            (
                "C8",
                include_str!("../tests/fixtures/conical-corner-junctions/C8.input.step"),
                include_str!("../tests/fixtures/conical-corner-junctions/C8.input.json"),
                0.06486303410642758,
            ),
            (
                "D1",
                include_str!("../tests/fixtures/conical-corner-junctions/D1.input.step"),
                include_str!("../tests/fixtures/conical-corner-junctions/D1.input.json"),
                0.06687424247638343,
            ),
        ];
        for (name, step, intent, expected) in fixtures {
            let directory = std::env::temp_dir().join(format!(
                "truck-conical-corner-{}-{name}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let original = import(path.to_str().unwrap()).unwrap();
            let task: Value = serde_json::from_str(intent).unwrap();
            let selection = fillet_contour_selection(&original, &task).unwrap();
            assert_eq!(selection.len(), 3);
            let matrix = Matrix4::from_scale(0.01);
            let input = builder::transformed(&original, matrix);
            let before = serde_json::to_string(&input.compress()).unwrap();
            let mut selected: Vec<_> = selection
                .iter()
                .map(|(edge, r)| {
                    let curve = edge.oriented_curve();
                    let (a, b) = curve.range_tuple();
                    let id = replay_common::blend::edge_through(
                        &input.boundaries()[0],
                        matrix.transform_point(curve.subs((a + b) / 2.)),
                    )
                    .id();
                    (id, r * 0.01)
                })
                .collect();
            for _ in 0..2 {
                let result = try_fillet_solid_edges_with_radii(&input, &selected, 0.0003).unwrap();
                assert_eq!(result.generated_faces.len(), 4);
                assert!(result.solid.is_geometric_consistent());
                replay_common::assert_solid(&result.solid, expected, &[0], 0.0003);
                replay_common::blend::assert_step(&result.solid, expected, 0.0003);
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                selected.reverse();
            }
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod torus_corner_tests {
    use super::*;

    #[test]
    fn native_torus_corners_preserve_selection_material_and_step() {
        let fixtures = [
            (
                "E6",
                include_str!("../tests/fixtures/torus-corner-junctions/E6.input.step"),
                include_str!("../tests/fixtures/torus-corner-junctions/E6.input.json"),
                2.013894323167084,
            ),
            (
                "E8",
                include_str!("../tests/fixtures/torus-corner-junctions/E8.input.step"),
                include_str!("../tests/fixtures/torus-corner-junctions/E8.input.json"),
                2.0216724399060886,
            ),
            (
                "F3",
                include_str!("../tests/fixtures/torus-corner-junctions/F3.input.step"),
                include_str!("../tests/fixtures/torus-corner-junctions/F3.input.json"),
                1.5198480862125514,
            ),
        ];
        for (name, step, intent, expected) in fixtures {
            let directory = std::env::temp_dir()
                .join(format!("truck-torus-corner-{}-{name}", std::process::id()));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let original = import(path.to_str().unwrap()).unwrap();
            let task: Value = serde_json::from_str(intent).unwrap();
            let selection = fillet_contour_selection(&original, &task).unwrap();
            assert_eq!(selection.len(), 3);
            let matrix = Matrix4::from_scale(0.01);
            let input = builder::transformed(&original, matrix);
            let before = serde_json::to_string(&input.compress()).unwrap();
            let mut selected: Vec<_> = selection
                .iter()
                .map(|(edge, r)| {
                    let curve = edge.oriented_curve();
                    let (a, b) = curve.range_tuple();
                    let id = replay_common::blend::edge_through(
                        &input.boundaries()[0],
                        matrix.transform_point(curve.subs((a + b) / 2.)),
                    )
                    .id();
                    (id, r * 0.01)
                })
                .collect();
            for _ in 0..2 {
                let result = try_fillet_solid_edges_with_radii(&input, &selected, 0.0003).unwrap();
                assert_eq!(result.generated_faces.len(), 4);
                assert!(result.solid.is_geometric_consistent());
                replay_common::assert_solid(&result.solid, expected, &[0], 0.0003);
                replay_common::blend::assert_step(&result.solid, expected, 0.0003);
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                selected.reverse();
            }
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod mixed_curved_corner_tests {
    use super::*;
    #[test]
    fn native_mixed_curved_corners_preserve_contacts_selection_material_and_step() {
        let fixtures = [
            (
                "F1",
                include_str!("../tests/fixtures/mixed-curved-corner-junctions/F1.input.step"),
                include_str!("../tests/fixtures/mixed-curved-corner-junctions/F1.input.json"),
                [1.5395408738884995, 1.5383527170561335, 1.5354400063718039],
            ),
            (
                "H7",
                include_str!("../tests/fixtures/mixed-curved-corner-junctions/H7.input.step"),
                include_str!("../tests/fixtures/mixed-curved-corner-junctions/H7.input.json"),
                [13.155379367422732, 13.155192864203238, 13.15443141695207],
            ),
        ];
        for (name, step, intent, volumes) in fixtures {
            let directory = std::env::temp_dir().join(format!(
                "truck-mixed-curved-corner-{}-{name}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let original = import(path.to_str().unwrap()).unwrap();
            let task: Value = serde_json::from_str(intent).unwrap();
            let selection = fillet_contour_selection(&original, &task).unwrap();
            assert_eq!(selection.len(), 3);
            for moved in [false, true] {
                let factor: f64 = if moved { 2.5 } else { 1. };
                let placement = if moved {
                    Matrix4::from_translation(Vector3::new(7., -11., 13.))
                        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                        * Matrix4::from_scale(factor)
                } else {
                    Matrix4::identity()
                };
                let inverse = placement.invert().unwrap();
                let matrix = placement * Matrix4::from_scale(0.01);
                let input = builder::transformed(&original, matrix);
                let before = serde_json::to_string(&input.compress()).unwrap();
                let mut ids: Vec<_> = selection
                    .iter()
                    .map(|(edge, _)| {
                        let c = edge.oriented_curve();
                        let (a, b) = c.range_tuple();
                        replay_common::blend::edge_through(
                            &input.boundaries()[0],
                            matrix.transform_point(c.subs((a + b) / 2.)),
                        )
                        .id()
                    })
                    .collect();
                for (radius, expected) in [0.03, 0.06, 0.1].into_iter().zip(volumes) {
                    for _ in 0..2 {
                        let selected: Vec<_> =
                            ids.iter().map(|&id| (id, radius * factor)).collect();
                        let result =
                            try_fillet_solid_edges_with_radii(&input, &selected, 1e-5 * factor)
                                .unwrap();
                        let solid = &result.solid;
                        assert_eq!(result.generated_faces.len(), 4);
                        assert!(solid.is_geometric_consistent());
                        let wall = input
                            .face_iter()
                            .find_map(|f| {
                                if f.edge_iter().filter(|e| ids.contains(&e.id())).count() == 2 {
                                    if let Surface::Plane(p) = f.oriented_surface() {
                                        let n = p.normal().normalize();
                                        if inverse.transform_vector(n).normalize().z.abs() < 0.1 {
                                            return Some((n, n.dot(p.origin().to_vec())));
                                        }
                                    }
                                    None
                                } else {
                                    None
                                }
                            })
                            .unwrap();
                        let cap = input
                            .face_iter()
                            .find_map(|f| {
                                if f.edge_iter().filter(|e| ids.contains(&e.id())).count() == 2 {
                                    if let Surface::Plane(p) = f.oriented_surface() {
                                        let n = p.normal().normalize();
                                        if inverse.transform_vector(n).normalize().z.abs() > 0.9 {
                                            return Some((n, n.dot(p.origin().to_vec())));
                                        }
                                    }
                                    None
                                } else {
                                    None
                                }
                            })
                            .unwrap();
                        let original_supports: HashSet<_> = input
                            .face_iter()
                            .filter(|f| f.edge_iter().any(|e| ids.contains(&e.id())))
                            .map(|f| f.id())
                            .collect();
                        let mut tangent_faces: HashSet<_> =
                            result.generated_faces.iter().map(|f| f.id()).collect();
                        tangent_faces.extend(
                            result
                                .modified_faces
                                .iter()
                                .filter(|(id, _)| original_supports.contains(id))
                                .map(|(_, f)| f.id()),
                        );
                        let mut worst_radius = 0_f64;
                        let mut fits = 0;
                        for face in &result.generated_faces {
                            if let Surface::Fillet(fit) = face.surface() {
                                fits += 1;
                                let af = fit.entity();
                                let has_wall=[af.surface0(),af.surface1()].into_iter().any(|s|matches!(s.as_ref(),Surface::Plane(p) if fit.transform().transform_vector(p.normal()).normalize().dot(wall.0).abs()>0.999999));
                                for j in 0..=32 {
                                    let (a, b) = af.range_tuple().1;
                                    let v = a + (b - a) * j as f64 / 32.;
                                    let points = [0., 1.]
                                        .map(|u| fit.transform().transform_point(af.subs(u, v)));
                                    let center = if has_wall {
                                        let q = points
                                            .iter()
                                            .find(|p| {
                                                (wall.0.dot(p.to_vec()) - wall.1).abs() < 1e-7
                                            })
                                            .expect("wall contact");
                                        *q - wall.0 * radius * factor
                                    } else {
                                        let q = points
                                            .iter()
                                            .find(|p| (cap.0.dot(p.to_vec()) - cap.1).abs() < 1e-7)
                                            .expect("concave cap contact");
                                        *q + cap.0 * radius * factor
                                    };
                                    for i in 0..=16 {
                                        let p = fit
                                            .transform()
                                            .transform_point(af.subs(i as f64 / 16., v));
                                        worst_radius = worst_radius
                                            .max((p.distance(center) / factor - radius).abs());
                                    }
                                }
                            }
                        }
                        let mut seen = HashSet::new();
                        let mut worst_dot = 1_f64;
                        for face in &result.generated_faces {
                            for edge in face.edge_iter() {
                                if seen.contains(&edge.id()) {
                                    continue;
                                }
                                let other = solid
                                    .face_iter()
                                    .find(|f| {
                                        f.id() != face.id()
                                            && f.edge_iter().any(|e| e.id() == edge.id())
                                    })
                                    .unwrap();
                                if !tangent_faces.contains(&other.id()) {
                                    continue;
                                }
                                seen.insert(edge.id());
                                let c = edge.oriented_curve();
                                let (a, b) = c.range_tuple();
                                let surfaces = [face.oriented_surface(), other.oriented_surface()];
                                for i in 0..=16 {
                                    let p = c.subs(a + (b - a) * i as f64 / 16.);
                                    let normals = surfaces.each_ref().map(|s| {
                                        let (u, v) = s.search_parameter(p, None, 100).unwrap();
                                        s.normal(u, v).normalize()
                                    });
                                    worst_dot = worst_dot.min(normals[0].dot(normals[1]));
                                }
                            }
                        }
                        println!("quality fits {fits} radius_error {worst_radius} g1_edges {} minimum_dot {worst_dot}",seen.len());
                        assert_eq!(fits, 4);
                        assert_eq!(seen.len(), 10);
                        assert!(worst_radius < 1e-5);
                        assert!(worst_dot > 1. - 1e-7);

                        replay_common::assert_solid(
                            solid,
                            expected * factor.powi(3),
                            &[0],
                            0.0003 * factor,
                        );
                        replay_common::blend::assert_step(
                            solid,
                            expected * factor.powi(3),
                            0.0003 * factor,
                        );
                        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                        ids.reverse();
                    }
                }
            }
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod extrusion_corner_tests {
    use super::*;

    #[test]
    fn native_extrusion_corners_preserve_selection_material_and_step() {
        let fixtures = [(
            "F5",
            include_str!("../tests/fixtures/extrusion-corner-junctions/F5.input.step"),
            include_str!("../tests/fixtures/extrusion-corner-junctions/F5.input.json"),
            3.092505604759356,
        )];
        for (name, step, intent, expected) in fixtures {
            let directory = std::env::temp_dir().join(format!(
                "truck-extrusion-corner-{}-{name}",
                std::process::id()
            ));
            std::fs::create_dir_all(&directory).unwrap();
            let path = directory.join("input.step");
            std::fs::write(&path, step).unwrap();
            let original = import(path.to_str().unwrap()).unwrap();
            let task: Value = serde_json::from_str(intent).unwrap();
            let selection = fillet_contour_selection(&original, &task).unwrap();
            assert_eq!(selection.len(), 3);
            let matrix = Matrix4::from_scale(0.01);
            let input = builder::transformed(&original, matrix);
            let before = serde_json::to_string(&input.compress()).unwrap();
            let mut selected: Vec<_> = selection
                .iter()
                .map(|(edge, r)| {
                    let curve = edge.oriented_curve();
                    let (a, b) = curve.range_tuple();
                    let id = replay_common::blend::edge_through(
                        &input.boundaries()[0],
                        matrix.transform_point(curve.subs((a + b) / 2.)),
                    )
                    .id();
                    (id, r * 0.01)
                })
                .collect();
            for _ in 0..2 {
                let result = try_fillet_solid_edges_with_radii(&input, &selected, 1e-5).unwrap();
                assert_eq!(result.generated_faces.len(), 4);
                assert!(result.solid.is_geometric_consistent());
                replay_common::assert_solid(&result.solid, expected, &[0], 0.0003);
                replay_common::blend::assert_step(&result.solid, expected, 0.0003);
                assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
                selected.reverse();
            }
            std::fs::remove_dir_all(directory).unwrap();
        }
    }
}

#[cfg(test)]
mod replay_error_tests {
    use super::*;

    #[test]
    fn repaired_input_can_be_chamfered_across_the_previous_bevel() {
        let directory =
            std::env::temp_dir().join(format!("truck-replay-repair-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("004");
        let prefix = prefix.to_str().unwrap();
        let source = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../truck-stepio/tests/fixtures/import-repair/dist-angle-c1-004.step"
        );
        assert!(
            import(source).is_err(),
            "a strict output check must reject the loose edges"
        );
        std::fs::copy(source, format!("{prefix}.input.step")).unwrap();
        std::fs::write(
            format!("{prefix}.input.json"),
            include_str!("../tests/fixtures/dist-angle-c1-004.input.json"),
        )
        .unwrap();
        let report = replay(prefix, &Cell::new("start")).unwrap();
        std::fs::remove_dir_all(directory).unwrap();
        assert_eq!(report["input_unchanged"], true, "{report}");
        assert_eq!(report["selected_edges"], 1);
        assert_eq!(report["status"], "operation-succeeded", "{report}");
        for key in ["geometry_consistent", "mesh_closed", "step_prepared"] {
            assert_eq!(report[key], true, "{key}: {report}");
        }
        let repairs = report["input_repairs"].as_array().unwrap();
        for entity in ["VERTEX_POINT", "EDGE_CURVE", "FACE_SURFACE"] {
            let budget = if entity == "VERTEX_POINT" {
                INPUT_BUDGET.vertex
            } else {
                INPUT_BUDGET.edge
            };
            assert!(repairs.iter().any(|change| change["entity"] == entity));
            for change in repairs.iter().filter(|change| change["entity"] == entity) {
                assert!(change["id"].is_u64());
                assert!(change["displacement"].as_f64().unwrap() <= budget);
            }
        }
    }

    #[test]
    fn failed_multi_edge_replay_reports_first_and_fallback_errors() {
        let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!(
            "../target/replay-error-test-{}",
            std::process::id()
        ));
        std::fs::create_dir_all(&directory).unwrap();
        let prefix = directory.join("001");
        let prefix = prefix.to_str().unwrap();
        std::fs::write(
            format!("{prefix}.input.step"),
            include_str!("../tests/fixtures/fillet-contours/box.step"),
        )
        .unwrap();
        let input = import(&format!("{prefix}.input.step")).unwrap();
        let edges: Vec<_> = input.boundaries()[0][0].boundaries()[0]
            .iter()
            .take(2)
            .cloned()
            .collect();
        let selection: Vec<_> = edges
            .iter()
            .map(|edge| {
                let a = edge.front().point();
                let b = edge.back().point();
                json!({"radius":1000., "points":[[a.x,a.y,a.z],[b.x,b.y,b.z]]})
            })
            .collect();
        let task = json!({"operation":"fillet", "selection":selection});
        let report = replay_task(prefix, &Cell::new("start"), &task, 1, TOL, None).unwrap();
        assert_eq!(report["input_repairs"], json!([]));
        assert_eq!(report["status"], "operation-failed", "{report}");
        assert_eq!(report["input_unchanged"], true, "{report}");
        assert_eq!(
            report["attempt_errors"].as_array().map(Vec::len),
            Some(2),
            "{report}"
        );
        assert_eq!(report["attempt_errors"][0]["attempt"], "multi-edge");
        assert_eq!(report["attempt_errors"][1]["attempt"], "along-wire");
        assert_eq!(report["attempt_errors"][1]["code"], report["code"]);
        assert_eq!(report["attempt_errors"][1]["error"], report["error"]);
        std::fs::remove_dir_all(directory).unwrap();
    }
}

#[cfg(test)]
mod continued_chamfer_tests {
    use super::*;

    fn check(name: &str, volume: f64, probes: [(Point3, Vector3); 2]) {
        let dir = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/chamfer-sequence"
        );
        let input = import(&format!("{dir}/{name}.step")).unwrap();
        let task: Value =
            serde_json::from_str(&std::fs::read_to_string(format!("{dir}/{name}.json")).unwrap())
                .unwrap();
        let selection = task["selection"].as_array().unwrap();
        let chosen = chamfer_selection(&input, selection, true).unwrap();
        let [(edge, ChamferParameters::Distances(distances))] = chosen.as_slice() else {
            panic!("expected one edge")
        };
        let first = input
            .face_iter()
            .find_map(|face| face.edge_iter().find(|e| e.id() == edge.id()))
            .unwrap();
        let before = serde_json::to_string(&input.compress()).unwrap();
        for edge in [first.clone(), first.inverse()] {
            let mut d = *distances;
            if edge.front() != first.front() {
                d.swap(0, 1);
            }
            let wire: Wire = vec![edge].into();
            let result = if selection[0]["mode"] == "two-distances" {
                try_chamfer_solid_along_wire_chord(&input, &wire, d[0], d[1], TOL)
            } else {
                try_chamfer_solid_along_wire(&input, &wire, d[0], d[1], TOL)
            };
            let output = result.unwrap().solid;
            assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
            assert!(output.is_geometric_consistent());
            replay_common::assert_solid(&output, volume, &[0], 0.00002);
            // Points and outward normals on the native bevel near opposite ends.
            // Straddle the cut more tightly than the 0.001 replay distance.
            let mesh = output.triangulation(0.00002).to_polygon();
            for (point, normal) in probes {
                assert!(mesh.inside(point - normal * 0.0004));
                assert!(!mesh.inside(point + normal * 0.0004));
            }
            assert!(prepare_for_step(&output.compress(), CHAMFER_STEP_TOL).is_some());
        }
    }

    #[test]
    fn multi_span_rim_preserves_the_projected_setback_across_knots() {
        let prefix = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/adaptive-chamfer-contacts/003.input"
        );
        let input = import(&format!("{prefix}.step")).unwrap();
        let task: Value =
            serde_json::from_str(&std::fs::read_to_string(format!("{prefix}.json")).unwrap())
                .unwrap();
        let chosen =
            chamfer_selection(&input, task["selection"].as_array().unwrap(), true).unwrap();
        let [(edge, ChamferParameters::Distances([d0, d1]))] = chosen.as_slice() else {
            panic!("expected one edge")
        };
        assert_eq!((*d0, *d1), (0.01, 0.01));
        let wire: Wire = vec![edge.clone()].into();
        let before = serde_json::to_string(&input.compress()).unwrap();
        let result = try_chamfer_solid_along_wire(&input, &wire, *d0, *d1, TOL).unwrap();
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        let output = result.solid;
        replay_common::assert_topology(&output, &[0]);
        replay_common::assert_mesh_closed(&output, 0.00002);
        let [face] = result.generated_faces.as_slice() else {
            panic!("expected a single bevel")
        };
        let surface = face.oriented_surface();
        let mesh = output.triangulation(0.00002).to_polygon();
        // Project 0.01 tangent offsets onto the two original BREP supports at
        // 28%, 58% and 86% of the edge parameter range. These are the midpoints
        // of the resulting rulings, independent of the native fitted bevel.
        for p in [
            Point3::new(0.0112955281924, -0.0543966178533, 0.155256439051),
            Point3::new(0.0459086513171, -0.0450894014854, 0.155503367904),
            Point3::new(0.0730308245695, -0.0224880750686, 0.155270015363),
        ] {
            let (u, v) = surface.search_parameter(p, None, 100).unwrap();
            assert!(p.distance(surface.subs(u, v)) < 1e-6);
            assert!(mesh.inside(p - Vector3::unit_z() * 0.0001));
            assert!(!mesh.inside(p + Vector3::unit_z() * 0.0001));
        }
        // OCCT's STEP classifier places both interior probes outside at 88%.
        // Check the actual mesh on both sides of that same section.
        for (center, inside) in [
            (
                Point3::new(0.0748275572845, -0.0194365028273, 0.155195114371),
                Point3::new(0.0748844486835, -0.0194674531001, 0.155118920872),
            ),
            (
                Point3::new(0.0782950236073, -0.0213228930538, 0.15855120344),
                Point3::new(0.0783797061147, -0.0213689624168, 0.158524623622),
            ),
        ] {
            assert!(mesh.inside(inside));
            assert!(!mesh.inside(center + (center - inside)));
        }
        assert!(prepare_for_step(&output.compress(), CHAMFER_STEP_TOL).is_some());
    }

    #[test]
    fn inset_top_edge_meets_both_curved_terminals() {
        check(
            "equal_dist-002",
            0.0029485470528981847,
            [
                (
                    Point3::new(-0.099535509, -0.126617628, 0.132640580),
                    Vector3::new(-0.670613312, 0.196663435, 0.715263084),
                ),
                (
                    Point3::new(-0.035345539, -0.049040111, 0.156504938),
                    Vector3::new(-0.578018008, 0.385929694, 0.718994752),
                ),
            ],
        );
    }

    #[test]
    fn unequal_setbacks_on_a_previously_trimmed_rim() {
        check(
            "dist_dist-008",
            0.0029150276447921313,
            [
                (
                    Point3::new(0.161966870, -0.005999940, 0.035221978),
                    Vector3::new(-0.366180102, 0.557169982, -0.745301110),
                ),
                (
                    Point3::new(0.094631752, -0.005999965, 0.060415869),
                    Vector3::new(-0.210099316, 0.556484817, -0.803855040),
                ),
            ],
        );
    }
}
