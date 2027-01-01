//! Tilting faces about a neutral plane.

use super::{intersect::radial, LocalOpError};
use super::{locate_failure, Failure};
use rustc_hash::FxHashSet as HashSet;
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_geometry::prelude::*;
use truck_modeling::*;

/// Tilts `faces` of `solid` by `angle` about their traces on `neutral`, so that nothing on
/// that plane moves, and re-intersects them with their neighbours through
/// [`super::replace_surfaces`]. A positive angle tilts each face's outward normal `n` away from
/// `pull`: it becomes `n cos α − p sin α` with `p` the unit component of `pull` normal to `n`,
/// so a boss widens and a hole narrows along `pull`. A planar face becomes a rotated plane and
/// a cylindrical face whose axis is along `pull` becomes a cone. Selection propagates across
/// tangent joins to planar walls parallel to `pull` and cylinders whose axes are parallel to
/// both `pull` and the neutral-plane normal; it stops at non-tangent joins. Any other face, a face normal
/// to `pull`, or a neutral plane that is not normal to a cylinder's axis, is
/// [`LocalOpError::Unsupported`] naming the face, found before anything is built.
/// # Examples
/// ```
/// use truck_modeling::*;
/// use truck_shapeops::local::draft;
/// let cube: Solid = primitive::cuboid(BoundingBox::from_iter([Point3::origin(), Point3::new(1.0, 1.0, 1.0)]));
/// let sides: Vec<_> = cube
///     .face_iter()
///     .filter(|face| face.oriented_surface().normal(0.0, 0.0).z.abs() < 0.5)
///     .map(|face| face.id())
///     .collect();
/// let bottom = Plane::new(Point3::origin(), Point3::new(1.0, 0.0, 0.0), Point3::new(0.0, 1.0, 0.0));
/// let drafted = draft(&cube, &sides, &bottom, Vector3::unit_z(), Rad(0.1)).unwrap();
/// // the top got wider, the bottom stayed
/// assert!(drafted.vertex_iter().any(|v| v.point().z > 0.5 && v.point().x > 1.0));
/// assert!(drafted.vertex_iter().all(|v| v.point().z > 0.5 || (0.0..=1.0).contains(&v.point().x)));
/// ```
pub fn draft(
    solid: &Solid,
    faces: &[FaceID],
    neutral: &Plane,
    pull: Vector3,
    angle: Rad<f64>,
) -> Result<Solid, LocalOpError<Surface>> {
    draft_impl(solid, faces, neutral, pull, angle).map_err(|e| e.legacy)
}

/// Diagnostic variant of [`draft`], with input-relative locations and retained causes.
pub fn try_draft(
    solid: &Solid,
    faces: &[FaceID],
    neutral: &Plane,
    pull: Vector3,
    angle: Rad<f64>,
) -> Result<Solid, Diagnostic> {
    super::validate_solid(solid, "draft")?;
    if !angle.0.is_finite() || !pull.magnitude2().is_finite() || pull.so_small() {
        return Err(
            Diagnostic::new(Code::InvalidParameter, "draft", "validate_input")
                .parameter("angle/pull", format!("{angle:?}/{pull:?}")),
        );
    }
    draft_impl(solid, faces, neutral, pull, angle)
        .map_err(|e| locate_failure(solid.face_iter(), faces, "draft", e))
}

pub(super) fn draft_impl(
    solid: &Solid,
    faces: &[FaceID],
    neutral: &Plane,
    pull: Vector3,
    angle: Rad<f64>,
) -> Result<Solid, Failure> {
    let pull = pull.normalize();
    let (sin, cos) = angle.0.sin_cos();
    let incidence = super::replace::Incidence::new(solid);
    let mut selected: HashSet<_> = faces.iter().copied().collect();
    let mut targets = faces.to_vec();
    let compatible = |surface: &Surface| match surface.elementary() {
        Some((Elementary::Plane(plane), _)) => plane.normal().dot(pull).abs() < TOLERANCE,
        Some((Elementary::Cylinder { axis, .. }, _)) => {
            axis.cross(pull).so_small() && neutral.normal().cross(axis).so_small()
        }
        _ => false,
    };
    let mut cursor = 0;
    while cursor < targets.len() {
        let id = targets[cursor];
        cursor += 1;
        let &index = incidence
            .index
            .get(&id)
            .ok_or(LocalOpError::UnknownFace { face: id })?;
        let face = &incidence.faces[index];
        let surface = face.oriented_surface();
        for edge in face.edge_iter() {
            for &other in &incidence.faces_of_edge[&edge.id()] {
                let neighbor = &incidence.faces[other];
                if selected.contains(&neighbor.id()) {
                    continue;
                }
                let next = neighbor.oriented_surface();
                if !compatible(&next) {
                    continue;
                }
                let curve = edge.curve();
                let (a, b) = curve.range_tuple();
                let mut tangent = true;
                for t in [0.2, 0.5, 0.8] {
                    let p = curve
                        .try_subs(a + t * (b - a))
                        .ok_or_else(|| Failure::unsampled(id))?;
                    let normal = |s: &Surface| {
                        let (u, v) = s.search_parameter(p, None, 100)?;
                        Some(s.normal(u, v).normalize())
                    };
                    tangent = match (normal(&surface), normal(&next)) {
                        (Some(n), Some(m)) => n.dot(m) > 1. - 1e-8,
                        _ => false,
                    };
                    if !tangent {
                        break;
                    }
                }
                if tangent {
                    selected.insert(neighbor.id());
                    targets.push(neighbor.id());
                }
            }
        }
    }
    let mut replacements = Vec::with_capacity(targets.len());
    for id in targets {
        let face = solid
            .face_iter()
            .find(|face| face.id() == id)
            .ok_or(LocalOpError::UnknownFace { face: id })?;
        let unsupported = LocalOpError::Unsupported { face: id };
        let oriented = face.oriented_surface();
        let surface = match face.surface() {
            Surface::Plane(_) => {
                let n = oriented.normal(0.0, 0.0);
                let trace = n.cross(neutral.normal());
                let p = pull - n * pull.dot(n);
                if trace.so_small() || p.so_small() {
                    return Err(unsupported.into());
                }
                let tilted = n * cos - p.normalize() * sin;
                // a point of the trace: from the face's origin, within the face, to the neutral plane
                let origin = oriented.subs(0.0, 0.0);
                let towards = trace.cross(n).normalize();
                let step = (neutral.subs(0.0, 0.0) - origin).dot(neutral.normal())
                    / towards.dot(neutral.normal());
                let point = origin + towards * step;
                let trace = trace.normalize();
                Surface::Plane(Plane::new(
                    point,
                    point + trace,
                    point + tilted.cross(trace),
                ))
            }
            _ if matches!(
                oriented.elementary(),
                Some((Elementary::Cylinder { .. }, _))
            ) =>
            {
                let Some((
                    Elementary::Cylinder {
                        origin,
                        axis,
                        radius,
                    },
                    _,
                )) = oriented.elementary()
                else {
                    return Err(unsupported.into());
                };
                let along = axis * axis.dot(pull).signum();
                if along.cross(pull).so_small() && neutral.normal().cross(along).so_small() {
                    // the generator at the start of the face's arc, tilted so that the radius
                    // changes with the outward normal turned away from pull
                    let (Some((u0, _)), _) = oriented.try_range_tuple() else {
                        return Err(unsupported.into());
                    };
                    let start = oriented.subs(u0, 0.0);
                    let outward_radial = radial(start, origin, along).normalize();
                    let out = oriented.normal(u0, 0.0).dot(outward_radial).signum();
                    let neutral_height = (neutral.subs(0.0, 0.0) - origin).dot(along);
                    let on_axis = origin + along * neutral_height;
                    let on_neutral = on_axis + outward_radial * radius;
                    let direction = along * cos + outward_radial * (out * sin);
                    // the generator over the face's own height and a margin, kept on the
                    // side of the apex where the radius is positive
                    let mut heights = face.edge_iter().flat_map(|edge| {
                        let curve = edge.curve();
                        let (t0, t1) = curve.range_tuple();
                        (0..=8).map(move |i| {
                            let p = curve.try_subs(t0 + (t1 - t0) * i as f64 / 8.0)?;
                            Some((p - origin).dot(along))
                        })
                    });
                    let (lo, hi) = heights
                        .try_fold((f64::MAX, f64::MIN), |(lo, hi), z| {
                            z.map(|z| (lo.min(z), hi.max(z)))
                        })
                        .ok_or_else(|| Failure::unsampled(id))?;
                    let margin = (hi - lo).max(radius);
                    let radius_at = |z: f64| radius + (z - neutral_height) * out * sin / cos;
                    let mut span = (lo - margin, hi + margin);
                    for z in [&mut span.0, &mut span.1] {
                        if radius_at(*z) <= radius * 0.1 {
                            // the height where the radius is a tenth of the cylinder's
                            *z = neutral_height - 0.9 * radius * cos / (out * sin);
                        }
                    }
                    let at = |z: f64| on_neutral + direction * ((z - neutral_height) / cos);
                    let generator = Curve::Line(Line(at(span.0), at(span.1)));
                    RevolutedCurve::by_revolution(generator, on_axis, along).to_same_geometry()
                } else {
                    return Err(unsupported.into());
                }
            }
            _ => return Err(unsupported.into()),
        };
        replacements.push((id, surface));
    }
    super::replace::replace_surfaces_impl(solid, &replacements)
}
