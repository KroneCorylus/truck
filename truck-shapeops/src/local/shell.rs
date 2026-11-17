//! Hollowing a solid.

use super::{locate_failure, Failure};
use super::{replace::Incidence, LocalOpError};
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};
use truck_geometry::prelude::*;
use truck_modeling::*;

/// A hollowed solid and the source of each output face, independent of component order.
#[derive(Clone, Debug)]
pub struct ShellResult {
    /// The result, with each connected boundary in a separate shell.
    pub solid: Solid,
    /// `(output, source)` IDs for outer faces and opening rims.
    pub outer_faces: Vec<(FaceID, FaceID)>,
    /// `(output, source)` IDs for retained inner faces.
    pub inner_faces: Vec<(FaceID, FaceID)>,
}

/// Hollows `solid` to walls of `thickness`, with the faces in `removed` opened. Every kept face
/// is offset inward with [`Surface::offset`](truck_modeling::Surface::offset) and the offsets
/// are re-intersected with each other through [`super::replace_surfaces`], which gives the cavity; a
/// removed face leaves one separate rim per boundary around the cavity's mouth. With nothing
/// removed the cavity is a second, inner shell of the result. The input is not modified.
///
/// This operation takes positive thickness. Concave joins involving a plane are rebuilt by
/// intersecting their offsets. Spherical seams, toroidal isoparametric seams and tangent
/// equators between a sphere and an equal-radius coaxial cylinder retain exact contacts.
/// Other joins between curved faces still need a transition. The transverse replacement path
/// accepts planes, cylinders and cones meeting three at each vertex. Faces that
/// were not neighbours and come to interfere are not checked; a wall thinner than the solid's
/// features is the caller's to avoid.
/// Openings can separate the result into multiple closed boundaries. Use
/// [`try_shell_with_history`] for face correspondence instead of relying on face order.
/// # Failures
/// - [`LocalOpError::NotInward`] for a thickness that is not positive
/// - [`LocalOpError::Concave`] naming the faces of a concave edge
/// - [`LocalOpError::NoOffset`] naming a face whose surface cannot be offset that far
/// - those of [`super::replace_surfaces`]
/// # Examples
/// ```
/// use truck_modeling::*;
/// use truck_shapeops::local::shell;
/// let cube: Solid = primitive::cuboid(BoundingBox::from_iter([Point3::origin(), Point3::new(1.0, 1.0, 1.0)]));
/// let top = cube.face_iter().find(|f| f.surface().subs(0.0, 0.0).z > 0.5).unwrap().id();
/// let open_box = shell(&cube, &[top], 0.1).unwrap();
/// assert_eq!(open_box.boundaries().len(), 1);
/// assert_eq!(open_box.face_iter().count(), 11);
/// let closed_box = shell(&cube, &[], 0.1).unwrap();
/// assert_eq!(closed_box.boundaries().len(), 2);
/// ```
pub fn shell(
    solid: &Solid,
    removed: &[FaceID],
    thickness: f64,
) -> Result<Solid, LocalOpError<Surface>> {
    shell_direction(solid, removed, thickness, false)
        .map(|result| result.solid)
        .map_err(|e| e.legacy)
}

/// Diagnostic variant of [`shell()`], with input-relative locations and retained causes.
pub fn try_shell(solid: &Solid, removed: &[FaceID], thickness: f64) -> Result<Solid, Diagnostic> {
    try_shell_with_history(solid, removed, thickness, false).map(|result| result.solid)
}

/// Hollows outward: the input is the cavity and kept faces grow outward by `thickness`.
/// Openings remain on their original planes. Geometry and incidence limits are those of
/// [`try_shell`]; thickness is positive and the input is unchanged.
pub fn try_shell_outward(
    solid: &Solid,
    removed: &[FaceID],
    thickness: f64,
) -> Result<Solid, Diagnostic> {
    try_shell_with_history(solid, removed, thickness, true).map(|result| result.solid)
}

/// Hollows inward or outward as [`try_shell`] or [`try_shell_outward`], retaining source
/// face IDs for both walls and every opening rim. The input and its IDs are unchanged.
pub fn try_shell_with_history(
    solid: &Solid,
    removed: &[FaceID],
    thickness: f64,
    outward: bool,
) -> Result<ShellResult, Diagnostic> {
    let operation = if outward { "shell_outward" } else { "shell" };
    super::validate_solid(solid, operation)?;
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(
            Diagnostic::new(Code::InvalidParameter, operation, "validate_input")
                .parameter("thickness", thickness),
        );
    }
    shell_direction(solid, removed, thickness, outward)
        .map_err(|e| locate_failure(solid.face_iter(), removed, operation, e))
}

fn shell_direction(
    solid: &Solid,
    removed: &[FaceID],
    thickness: f64,
    outward: bool,
) -> Result<ShellResult, Failure> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(LocalOpError::NotInward.into());
    }
    let Incidence {
        faces,
        index,
        faces_of_edge,
        ..
    } = Incidence::new(solid);
    let mut opened = HashSet::default();
    for &id in removed {
        let &i = index
            .get(&id)
            .ok_or(LocalOpError::UnknownFace { face: id })?;
        opened.insert(i);
    }
    // Planar concave joins close by re-intersection; curved ones need an offset transition.
    for (i, face) in faces.iter().enumerate() {
        let surface = face.oriented_surface();
        for edge in face.edge_iter() {
            let &[a, b] = &faces_of_edge[&edge.id()][..] else {
                return Err(Failure::new(
                    LocalOpError::Unsupported { face: face.id() },
                    Code::UnsupportedTopology,
                    "validate_incidence",
                ));
            };
            let other = if a == i { b } else { a };
            let curve = edge.oriented_curve();
            let (t0, t1) = curve.range_tuple();
            let t = (t0 + t1) / 2.0;
            let (p, tangent) = (curve.subs(t), curve.der(t));
            let normal_of = |s: &Surface| {
                let (u, v) = s.search_nearest_parameter(p, None, 100)?;
                Some(s.normal(u, v))
            };
            let (Some(n), Some(m)) = (
                normal_of(&surface),
                normal_of(&faces[other].oriented_surface()),
            ) else {
                return Err(Failure::new(
                    LocalOpError::Unsupported { face: face.id() },
                    Code::ProjectionFailed,
                    "evaluate_normal",
                ));
            };
            let turn = n.cross(m).dot(tangent);
            let intersects_plane = matches!(surface, Surface::Plane(_))
                || matches!(faces[other].surface(), Surface::Plane(_));
            if turn < -TOLERANCE && !intersects_plane {
                return Err(LocalOpError::Concave {
                    face: face.id(),
                    neighbour: faces[other].id(),
                }
                .into());
            }
        }
    }

    // the cavity: every kept face offset inward, the openings left where they are
    let replacements = faces
        .iter()
        .enumerate()
        .map(|(i, face)| {
            let surface = match opened.contains(&i) {
                true => face.oriented_surface(),
                false => face
                    .oriented_surface()
                    .offset(if outward { thickness } else { -thickness })
                    .map_err(|e| {
                        Failure::new(
                            LocalOpError::NoOffset { face: face.id() },
                            Code::NoOffset,
                            "offset_surface",
                        )
                        .source(e)
                    })?,
            };
            Ok((face.id(), surface))
        })
        .collect::<Result<Vec<_>, Failure>>()?;
    let distance = if outward { thickness } else { -thickness };
    let contacts = shell_contacts(&faces, &faces_of_edge, &opened, distance);
    let cavity = super::replace::replace_surfaces_with_curves(solid, &replacements, &contacts)?;
    let cavity_faces: Vec<&Face> = cavity.face_iter().collect();
    for (source, offset) in faces.iter().zip(&cavity_faces) {
        if let Surface::Plane(plane) = offset.oriented_surface() {
            if !crate::fillet::planar::valid_boundaries(
                source,
                &offset.boundaries(),
                plane.normal().normalize(),
                TOLERANCE,
            ) {
                return Err(Failure::new(
                    LocalOpError::Unsupported { face: source.id() },
                    Code::OutsideNeighbour,
                    "validate_offset_boundaries",
                ));
            }
        }
    }

    let mut outer: Shell = Shell::new();
    let mut inner: Shell = Shell::new();
    let mut outer_faces = Vec::new();
    let mut inner_faces = Vec::new();
    for (i, source) in faces.iter().enumerate() {
        let (face, cavity_face) = if outward {
            (cavity_faces[i], source)
        } else {
            (source, cavity_faces[i])
        };
        match opened.contains(&i) {
            true => {
                // Each boundary leaves a separate rim around the opening, including its holes.
                for (index, (boundary, cavity_boundary)) in face
                    .boundaries()
                    .into_iter()
                    .zip(cavity_face.boundaries())
                    .enumerate()
                {
                    let loops = if index == 0 {
                        vec![boundary, cavity_boundary.inverse()]
                    } else {
                        vec![cavity_boundary.inverse(), boundary]
                    };
                    let rim = Face::try_new(loops, face.oriented_surface()).map_err(|e| {
                        Failure::new(
                            LocalOpError::Unsupported { face: face.id() },
                            Code::InvalidOutputTopology,
                            "validate_output",
                        )
                        .source(e)
                    })?;
                    outer_faces.push((rim.id(), source.id()));
                    outer.push(rim);
                }
            }
            false => {
                outer_faces.push((face.id(), source.id()));
                inner_faces.push((cavity_face.id(), source.id()));
                outer.push(face.clone());
                inner.push(cavity_face.inverse());
            }
        }
    }
    let shells = match opened.is_empty() {
        true => outer
            .connected_components()
            .into_iter()
            .chain(inner.connected_components())
            .collect(),
        false => {
            outer.append(&mut inner);
            outer.connected_components()
        }
    };
    let solid = Solid::try_new(shells).map_err(|e| {
        Failure::new(
            LocalOpError::Unsupported {
                face: faces[0].id(),
            },
            Code::InvalidOutputTopology,
            "validate_output",
        )
        .source(e)
    })?;
    Ok(ShellResult {
        solid,
        outer_faces,
        inner_faces,
    })
}

// Tangent analytic contacts survive a normal offset. Preserve their exact curve rather
// than asking the transverse intersection solver to recover a zero-angle intersection.
fn shell_contacts(
    faces: &[Face],
    across: &HashMap<EdgeID, Vec<usize>>,
    opened: &HashSet<usize>,
    distance: f64,
) -> HashMap<EdgeID, Curve> {
    let mut curves = HashMap::default();
    for (i, face) in faces.iter().enumerate() {
        if opened.contains(&i)
            || !matches!(
                face.surface().elementary(),
                Some((Elementary::Sphere { .. } | Elementary::Torus { .. }, _))
            )
        {
            continue;
        }
        for edge in face.edge_iter() {
            let [a, b] = across[&edge.id()][..] else {
                continue;
            };
            let j = if a == i { b } else { a };
            if opened.contains(&j) || curves.contains_key(&edge.id()) {
                continue;
            }
            let (Some((support, out)), Some((other, other_out))) = (
                face.oriented_surface().elementary(),
                faces[j].oriented_surface().elementary(),
            ) else {
                continue;
            };
            if out != other_out {
                continue;
            }
            let d = if out { distance } else { -distance };
            let curve = edge.curve();
            let mapped = match (support, other) {
                (
                    Elementary::Sphere { center, radius },
                    Elementary::Sphere {
                        center: p,
                        radius: r,
                    },
                ) if center.near(&p) && radius.near(&r) => Some(curve.transformed(
                    Matrix4::from_translation(center.to_vec())
                        * Matrix4::from_scale((radius + d) / radius)
                        * Matrix4::from_translation(-center.to_vec()),
                )),
                (
                    Elementary::Sphere { center, radius },
                    Elementary::Cylinder {
                        origin,
                        axis,
                        radius: r,
                    },
                ) if radius.near(&r)
                    && super::intersect::radial(center, origin, axis).so_small() =>
                {
                    let Curve::Conic(ref conic) = curve else {
                        continue;
                    };
                    let transform = conic.transform();
                    if !transform.w.to_point().near(&center)
                        || !transform.x.truncate().dot(axis).so_small()
                        || !transform.y.truncate().dot(axis).so_small()
                    {
                        continue;
                    }
                    Some(curve.transformed(
                        Matrix4::from_translation(center.to_vec())
                            * Matrix4::from_scale((radius + d) / radius)
                            * Matrix4::from_translation(-center.to_vec()),
                    ))
                }
                (Elementary::Torus { .. }, _) if same_curved_support(support, other) => {
                    curved_curve(support, d, &curve)
                }
                _ => None,
            };
            if let Some(curve) = mapped {
                curves.insert(edge.id(), curve);
            }
        }
    }
    curves
}

/// Thickens a connected open `shell` by positive `thickness` along its oriented normals.
/// Equivalent to [`try_thicken_between`] with distances `0` and `thickness`.
/// Faces must share one planar, cylindrical, conical, spherical or toroidal support and normal orientation.
/// Cone and torus boundaries must be isoparametric lines or round circles.
/// Rational cylinder patches recognized by [`Surface::elementary`] are supported exactly.
/// Side walls are exact extrusions or rational ruled surfaces along every free boundary.
/// Bent joins, general splines and non-rational boundary curves on curved supports are
/// unsupported. Offsets that collapse a radius are rejected. The input is unchanged.
/// # Examples
/// ```
/// use truck_modeling::*;
/// use truck_shapeops::local::thicken;
/// let v: Vec<Vertex> = [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (1.0, 2.0), (0.0, 2.0)]
///     .iter()
///     .map(|&(x, y)| builder::vertex(Point3::new(x, y, 0.0)))
///     .collect();
/// let wire: Wire = (0..6).map(|i| builder::line(&v[i], &v[(i + 1) % 6])).collect();
/// let plate: Shell = vec![builder::try_attach_plane(&[wire]).unwrap()].into();
/// let slab = thicken(&plate, 0.5).unwrap();
/// assert_eq!(slab.face_iter().count(), 8);
/// ```
pub fn thicken(shell: &Shell, thickness: f64) -> Result<Solid, LocalOpError<Surface>> {
    thicken_impl(shell, thickness).map_err(|e| e.legacy)
}

/// Diagnostic variant of [`thicken`], with input-relative locations and retained causes.
pub fn try_thicken(shell: &Shell, thickness: f64) -> Result<Solid, Diagnostic> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(
            Diagnostic::new(Code::InvalidParameter, "thicken", "validate_input")
                .parameter("thickness", thickness),
        );
    }
    try_thicken_between(shell, 0.0, thickness)
}

/// Makes a solid between signed normal distances `lower` and `upper` from an open shell.
/// Distances must be finite and `lower < upper`. Use `(-t, 0)` for the opposite side,
/// or `(-t / 2, t / 2)` for a total thickness `t` centered on the source.
/// Geometry limits are those of [`thicken`]. Fold rejection includes the source face
/// and the modeling `OffsetRadiusNotPositive` cause in the diagnostic.
pub fn try_thicken_between(shell: &Shell, lower: f64, upper: f64) -> Result<Solid, Diagnostic> {
    if !lower.is_finite() || !upper.is_finite() || lower >= upper {
        return Err(
            Diagnostic::new(Code::InvalidParameter, "thicken", "validate_input")
                .parameter("distances", format!("{lower}, {upper}")),
        );
    }
    if shell.is_empty() {
        return Err(Diagnostic::new(
            Code::EmptySelection,
            "thicken",
            "validate_input",
        ));
    }
    thicken_between_impl(shell, lower, upper)
        .map_err(|e| locate_failure(shell.face_iter(), &[], "thicken", e))
}

pub(super) fn thicken_impl(shell: &Shell, thickness: f64) -> Result<Solid, Failure> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(LocalOpError::NotInward.into());
    }
    thicken_between_impl(shell, 0.0, thickness)
}

fn normal_map(face: &Face, distance: f64) -> Result<Matrix4, Failure> {
    let surface = face.oriented_surface();
    let unsupported = || LocalOpError::Unsupported { face: face.id() };
    let Some((support, outward)) = surface.elementary() else {
        return Err(unsupported().into());
    };
    let d = if outward { distance } else { -distance };
    let radius_scale = |radius: f64| {
        if radius + d <= TOLERANCE {
            Err(Failure::new(
                LocalOpError::NoOffset { face: face.id() },
                Code::NoOffset,
                "offset_surface",
            )
            .source(errors::Error::OffsetRadiusNotPositive))
        } else {
            Ok((radius + d) / radius)
        }
    };
    Ok(match support {
        Elementary::Plane(plane) => Matrix4::from_translation(plane.normal() * d),
        Elementary::Sphere { center, radius } => {
            Matrix4::from_translation(center.to_vec())
                * Matrix4::from_scale(radius_scale(radius)?)
                * Matrix4::from_translation(-center.to_vec())
        }
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        } => {
            let k = radius_scale(radius)?;
            let linear = Matrix3::from_diagonal(Vector3::new(k, k, k))
                + Matrix3::from_cols(axis * axis.x, axis * axis.y, axis * axis.z) * (1.0 - k);
            let translation = origin.to_vec() - linear * origin.to_vec();
            Matrix4::from_cols(
                linear.x.extend(0.),
                linear.y.extend(0.),
                linear.z.extend(0.),
                translation.extend(1.),
            )
        }
        _ => return Err(unsupported().into()),
    })
}

fn curved_point(support: Elementary, distance: f64, point: Point3) -> Point3 {
    let radial = |origin: Point3, axis: Vector3| {
        let v = point - origin;
        v - axis * v.dot(axis)
    };
    let normal = match support {
        Elementary::Cone {
            apex,
            axis,
            half_angle,
        } => radial(apex, axis).normalize() * half_angle.0.cos() - axis * half_angle.0.sin(),
        Elementary::Torus {
            center,
            axis,
            major,
            minor,
        } => (point - (center + radial(center, axis).normalize() * major)) / minor,
        _ => unreachable!(),
    };
    point + normal * distance
}

// Only isoparametric lines and circles have an exact affine normal map on these supports.
fn curved_curve(support: Elementary, distance: f64, curve: &Curve) -> Option<Curve> {
    if let (Elementary::Cone { apex, axis, .. }, Curve::Line(Line(p, q))) = (support, curve) {
        let radial = |p: Point3| {
            let v = p - apex;
            v - axis * v.dot(axis)
        };
        let (a, b) = (radial(*p), radial(*q));
        if a.cross(b).so_small() && a.dot(b) > 0. {
            return Some(
                Line(
                    curved_point(support, distance, *p),
                    curved_point(support, distance, *q),
                )
                .into(),
            );
        }
        return None;
    }
    let Curve::Conic(conic) = curve else {
        return None;
    };
    let matrix = *conic.transform();
    let (x, y) = (matrix.x.truncate(), matrix.y.truncate());
    let radius = x.magnitude();
    if !radius.near(&y.magnitude()) || !(x.dot(y) / (radius * radius)).so_small() {
        return None;
    }
    let normal = x.cross(y).normalize();
    let center = matrix.w.to_point();
    let (scale, moved_center) = match support {
        Elementary::Cone {
            apex,
            axis,
            half_angle,
        } => {
            let v = center - apex;
            if !normal.cross(axis).so_small() || !(v - axis * v.dot(axis)).so_small() {
                return None;
            }
            (
                (radius + distance * half_angle.0.cos()) / radius,
                center - axis * (distance * half_angle.0.sin()),
            )
        }
        Elementary::Torus {
            center: origin,
            axis,
            major,
            minor,
        } => {
            let v = center - origin;
            let k = (minor + distance) / minor;
            if normal.cross(axis).so_small() && (v - axis * v.dot(axis)).so_small() {
                (
                    (major + (radius - major) * k) / radius,
                    origin + axis * (v.dot(axis) * k),
                )
            } else if normal.dot(axis).so_small()
                && v.dot(axis).so_small()
                && v.magnitude().near(&major)
                && v.dot(normal).so_small()
                && radius.near(&minor)
            {
                (k, center)
            } else {
                return None;
            }
        }
        _ => return None,
    };
    Some(curve.transformed(
        Matrix4::from_translation(moved_center.to_vec())
            * Matrix4::from_scale(scale)
            * Matrix4::from_translation(-center.to_vec()),
    ))
}

fn same_curved_support(a: Elementary, b: Elementary) -> bool {
    match (a, b) {
        (
            Elementary::Cone {
                apex: p,
                axis: a,
                half_angle: h,
            },
            Elementary::Cone {
                apex: q,
                axis: b,
                half_angle: k,
            },
        ) => p.near(&q) && a.near(&b) && h.0.near(&k.0),
        (
            Elementary::Torus {
                center: p,
                axis: a,
                major: r,
                minor: s,
            },
            Elementary::Torus {
                center: q,
                axis: b,
                major: t,
                minor: u,
            },
        ) => p.near(&q) && a.cross(b).so_small() && r.near(&t) && s.near(&u),
        _ => false,
    }
}

fn curved_offset_shell(shell: &Shell, distance: f64) -> Result<Shell, Failure> {
    let first = &shell[0];
    let (support, outward) = first.oriented_surface().elementary().unwrap();
    let d = if outward { distance } else { -distance };
    for face in shell {
        let surface = face.oriented_surface();
        if !surface
            .elementary()
            .is_some_and(|(s, o)| same_curved_support(support, s) && o == outward)
        {
            return Err(LocalOpError::Unsupported { face: face.id() }.into());
        }
        if let Elementary::Cone { apex, axis, .. } = support {
            if face
                .vertex_iter()
                .any(|v| super::intersect::radial(v.point(), apex, axis).magnitude() <= TOLERANCE)
            {
                return Err(Failure::new(
                    LocalOpError::NoOffset { face: face.id() },
                    Code::NoOffset,
                    "offset_surface",
                )
                .source(errors::Error::OffsetRadiusNotPositive));
            }
        }
        surface.offset(distance).map_err(|e| {
            Failure::new(
                LocalOpError::NoOffset { face: face.id() },
                Code::NoOffset,
                "offset_surface",
            )
            .source(e)
        })?;
    }
    shell
        .try_mapped(
            |p| Some(curved_point(support, d, *p)),
            |c| curved_curve(support, d, c),
            |s| {
                let (_, o) = s.elementary()?;
                s.offset(if o == outward { distance } else { -distance })
                    .ok()
            },
        )
        .ok_or_else(|| LocalOpError::Unsupported { face: first.id() }.into())
}

fn thicken_between_impl(shell: &Shell, lower: f64, upper: f64) -> Result<Solid, Failure> {
    let Some(first) = shell.iter().next() else {
        return Err(LocalOpError::NotInward.into());
    };
    if shell.shell_condition() != ShellCondition::Oriented
        || shell.connected_components().len() != 1
    {
        return Err(Failure::new(
            LocalOpError::Unsupported { face: first.id() },
            Code::InvalidInputTopology,
            "validate_input",
        ));
    }
    let curved = matches!(
        first.surface().elementary(),
        Some((Elementary::Cone { .. } | Elementary::Torus { .. }, _))
    );
    let mut planar_shift = Vector3::zero();
    let (bottom, top) = if curved {
        (
            curved_offset_shell(shell, lower)?,
            curved_offset_shell(shell, upper)?,
        )
    } else {
        let (low, high) = (normal_map(first, lower)?, normal_map(first, upper)?);
        for face in shell.iter().skip(1) {
            if !normal_map(face, lower)?.near(&low) || !normal_map(face, upper)?.near(&high) {
                return Err(LocalOpError::Unsupported { face: face.id() }.into());
            }
        }
        planar_shift = high.w.truncate() - low.w.truncate();
        (
            builder::transformed(shell, low),
            builder::transformed(shell, high),
        )
    };
    let unsupported = LocalOpError::Unsupported { face: first.id() };
    if matches!(
        first.surface().elementary(),
        Some((Elementary::Plane(_), _))
    ) {
        let shift = planar_shift;
        let solids: Vec<Result<Solid, truck_topology::errors::Error>> =
            builder::tsweep(&bottom, shift);
        return match <[_; 1]>::try_from(solids) {
            Ok([Ok(solid)]) => Ok(solid),
            Ok([Err(e)]) => {
                Err(
                    Failure::new(unsupported, Code::InvalidOutputTopology, "validate_output")
                        .source(e),
                )
            }
            _ => Err(unsupported.into()),
        };
    }
    let mut result: Shell = bottom.iter().map(Face::inverse).collect();
    let bottom_loops = bottom.extract_boundaries();
    let top_loops = top.extract_boundaries();
    for (a, b) in bottom_loops.iter().zip(&top_loops) {
        if a.iter().any(|edge| edge.curve().try_lift_up().is_none()) {
            return Err(unsupported.into());
        }
        let walls: Shell = builder::try_wire_homotopy(a, b).map_err(|e| {
            Failure::new(
                unsupported.clone(),
                Code::UnsupportedGeometry,
                "build_side_walls",
            )
            .source(e)
        })?;
        result.extend(walls);
    }
    result.extend(top);
    Solid::try_new(vec![result]).map_err(|e| {
        Failure::new(unsupported, Code::InvalidOutputTopology, "validate_output").source(e)
    })
}
