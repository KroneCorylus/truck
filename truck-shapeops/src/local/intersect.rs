//! The curves where two surfaces meet, on their own.

use super::boundary_samples;
use crate::transversal::intersection_curve::intersection_curves;
use std::f64::consts::PI;
use truck_geometry::prelude::*;
use truck_meshalgo::prelude::*;
use truck_modeling::{Curve, Elementary, Face, Surface};

/// A parameter rectangle `((u0, u1), (v0, v1))` of a surface.
pub type Domain = ((f64, f64), (f64, f64));

pub(crate) fn extend_conic(curve: &Curve, points: impl Iterator<Item = Point3>) -> Curve {
    let Curve::Conic(conic) = curve else {
        return curve.clone();
    };
    let Some(inverse) = conic.transform().invert() else {
        return curve.clone();
    };
    let (mut a, mut b) = conic.range_tuple();
    let mid = (a + b) / 2.;
    for point in points {
        let p = inverse.transform_point(point);
        let mut t = p.y.atan2(p.x);
        t -= 2. * PI * ((t - mid) / (2. * PI)).round();
        a = a.min(t);
        b = b.max(t);
    }
    let mut extended = Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), (a, b)),
        *conic.transform(),
    );
    if !conic.orientation() {
        extended.invert();
    }
    Curve::Conic(extended)
}

/// The parameter rectangle of `face` on its surface, each side enlarged by `margin` times the
/// rectangle's diagonal: planes use their trimmed loops, a bounded curved side uses its bound,
/// and a side left open
/// is the range of the projected loops. An angular side is never extended past a turn. `None`
/// when a boundary point cannot be found or projected.
pub fn parameter_domain(face: &Face, margin: f64) -> Option<Domain> {
    domain_on(&face.surface(), face, margin)
}

/// The parameter rectangle of `face` on `surface`, as [`parameter_domain`]. An angular side is
/// measured geometrically along the loops and unwrapped, since a revolved surface's own range
/// is a full turn whatever the face covers and the nearest-parameter search of a periodic
/// surface is not to be trusted with the turn; a side the surface bounds is that bound; only
/// what is left is found by projecting the loops.
pub(super) fn domain_on(surface: &Surface, face: &Face, margin: f64) -> Option<Domain> {
    let angular = angular(surface);
    // Plane's unit square describes its basis, not the extent of the trimmed face.
    let own = match surface {
        Surface::Plane(_) => (None, None),
        _ => surface.try_range_tuple(),
    };
    let around_axis = angular.is_some()
        && matches!(
            surface.elementary(),
            Some((Elementary::Cylinder { .. } | Elementary::Cone { .. }, _))
        );
    let samples = match own {
        (Some(_), Some(_)) if !around_axis => Vec::new(),
        _ => boundary_samples(face.edge_iter())?,
    };
    let mut range: [Option<(f64, f64)>; 2] = [None, None];
    for (side, own) in [own.0, own.1].into_iter().enumerate() {
        range[side] = match angular == Some(side) {
            true => angular_range(surface, &samples).or(own),
            false => own,
        };
    }
    if range.iter().any(Option::is_none) {
        let mut projected = [(f64::MAX, f64::MIN); 2];
        let mut hint = None;
        for &p in &samples {
            let (u, v) = surface.search_nearest_parameter(p, hint, 100)?;
            hint = Some((u, v));
            for (side, value) in [u, v].into_iter().enumerate() {
                projected[side] = (projected[side].0.min(value), projected[side].1.max(value));
            }
        }
        for side in 0..2 {
            range[side].get_or_insert(projected[side]);
        }
    }
    let [u, v] = range.map(Option::unwrap);
    let diagonal = f64::hypot(u.1 - u.0, v.1 - v.0);
    let enlarge = |side: usize, (a, b): (f64, f64)| {
        let mut extension = margin * diagonal;
        if angular == Some(side) {
            extension = extension.min(0.45 * (2.0 * PI - (b - a)).max(0.0));
        }
        (a - extension, b + extension)
    };
    Some((enlarge(0, u), enlarge(1, v)))
}

/// The range of the angle about the axis of `surface`, a cylinder or cone, covered by loops
/// through `samples`, measured from the surface's angular origin and unwrapped along the loops.
fn angular_range(surface: &Surface, samples: &[Point3]) -> Option<(f64, f64)> {
    let (origin, axis) = match surface.elementary()? {
        (Elementary::Cylinder { origin, axis, .. }, _) => (origin, axis),
        (Elementary::Cone { apex, axis, .. }, _) => (apex, axis),
        _ => return None,
    };
    let (u0, v0) = surface.try_range_tuple();
    let mid = |r: Option<(f64, f64)>| r.map_or(0.0, |(a, b)| (a + b) / 2.0);
    let (start, tangent) = match angular(surface)? {
        0 => (surface.subs(0.0, mid(v0)), surface.uder(0.0, mid(v0))),
        _ => (surface.subs(mid(u0), 0.0), surface.vder(mid(u0), 0.0)),
    };
    let x = radial(start, origin, axis).normalize();
    let y = axis.cross(x);
    let y = y * y.dot(tangent).signum();
    let mut range = (f64::MAX, f64::MIN);
    let mut last = 0.0;
    for &p in samples {
        let r = radial(p, origin, axis);
        if r.so_small() {
            continue;
        }
        let mut angle = f64::atan2(y.dot(r), x.dot(r));
        angle -= 2.0 * PI * ((angle - last) / (2.0 * PI)).round();
        last = angle;
        range = (range.0.min(angle), range.1.max(angle));
    }
    (range.0 <= range.1).then_some(range)
}

/// Which parameter of `surface` is an angle, if one is; it must not be extended past a turn.
fn angular(surface: &Surface) -> Option<usize> {
    match surface {
        Surface::Extruded(extruded) => {
            matches!(extruded.entity_curve(), Curve::Conic(_)).then_some(0)
        }
        Surface::RevolutedCurve(surface) => Some(usize::from(surface.orientation())),
        _ => None,
    }
}

/// The curves where `surface0` over `domain0` meets `surface1` over `domain1`. A plane against
/// a plane gives an exact `Line`, clipped to both rectangles. Plane/cylinder and plane/cone
/// sections use exact lines or rational conics, including oblique sections.
/// Anything else is tessellated at `tol` over its rectangle and the interference of the two
/// meshes is lifted onto both surfaces as `IntersectionCurve`s with a smooth leader. Empty when
/// the surfaces do not meet, or only touch; `None` when a curve cannot be lifted.
pub fn intersect_surfaces(
    surface0: &Surface,
    domain0: Domain,
    surface1: &Surface,
    domain1: Domain,
    tol: f64,
) -> Option<Vec<Curve>> {
    try_intersect_surfaces(surface0, domain0, surface1, domain1, tol).ok()
}

/// Surface intersections with calculation failures distinguished from an empty intersection.
pub fn try_intersect_surfaces(
    surface0: &Surface,
    domain0: Domain,
    surface1: &Surface,
    domain1: Domain,
    tol: f64,
) -> std::result::Result<Vec<Curve>, truck_base::diagnostics::Diagnostic> {
    use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic};
    validate_tolerance(tol, "intersect_surfaces")?;

    if let Some(curves) = exact(surface0, domain0, surface1, domain1) {
        return Ok(curves);
    }
    if let Some(curves) = exact(surface1, domain1, surface0, domain0) {
        return Ok(curves);
    }
    let polygon0 = StructuredMesh::from_surface(surface0, domain0, tol).destruct();
    let polygon1 = StructuredMesh::from_surface(surface1, domain1, tol).destruct();
    let curves = intersection_curves(
        surface0.clone(),
        &polygon0,
        surface1.clone(),
        &polygon1,
        tol,
    )
    .ok_or_else(|| {
        Diagnostic::new(
            Code::IntersectionFailed,
            "intersect_surfaces",
            "lift_intersection",
        )
    })?;
    curves
        .into_iter()
        .map(|(_, ic)| {
            let ic: IntersectionCurve<PolylineCurve<Point3>, Surface, Surface> = ic.into();
            let leader = crate::transversal::try_smooth_leader(&ic)
                .map_err(|e| e.operation("intersect_surfaces"))?;
            let (surface0, surface1, _) = ic.destruct();
            Ok(IntersectionCurve::new(surface0, surface1, leader).into())
        })
        .collect()
}

/// The exact intersection when `surface0` is a plane and `surface1` a plane, or a cylinder or
/// cone with its axis normal to it.
fn exact(
    surface0: &Surface,
    domain0: Domain,
    surface1: &Surface,
    domain1: Domain,
) -> Option<Vec<Curve>> {
    let Surface::Plane(plane) = surface0 else {
        return None;
    };
    let normal = plane.normal();
    let origin = plane.subs(0.0, 0.0);
    match surface1 {
        Surface::Plane(other) => {
            let direction = normal.cross(other.normal());
            if direction.so_small() {
                return Some(Vec::new());
            }
            // a point on both planes: from the origin of the first, along the in-plane direction
            // towards the second
            let towards = direction.cross(normal).normalize();
            let other_origin = other.subs(0.0, 0.0);
            let step = (other_origin - origin).dot(other.normal()) / towards.dot(other.normal());
            let point = origin + towards * step;
            let direction = direction.normalize();
            let range = |plane: &Plane, domain: Domain| {
                let (u, v) = plane.search_parameter(point, None, 1)?;
                let (du, dv) = plane.search_parameter(point + direction, None, 1)?;
                clip((u, v), (du - u, dv - v), domain)
            };
            let (Some((a0, b0)), Some((a1, b1))) = (range(plane, domain0), range(other, domain1))
            else {
                return Some(Vec::new());
            };
            let (a, b) = (a0.max(a1), b0.min(b1));
            Some(match a < b {
                true => vec![Curve::Line(Line(
                    point + direction * a,
                    point + direction * b,
                ))],
                false => Vec::new(),
            })
        }
        _ => {
            let (elementary, _) = surface1.elementary()?;
            let (axis, on_axis) = match &elementary {
                Elementary::Cylinder { origin, axis, .. } => (*axis, *origin),
                Elementary::Cone { apex, axis, .. } => (*axis, *apex),
                _ => return None,
            };
            let tangent_line = match &elementary {
                Elementary::Cylinder { radius, .. } if normal.dot(axis).abs() < TOLERANCE => {
                    let distance = normal.dot(on_axis - origin);
                    ((distance.abs() - radius).abs() < TOLERANCE)
                        .then_some((on_axis - distance * normal, axis))
                }
                Elementary::Cone { half_angle, .. }
                    if normal.dot(on_axis - origin).abs() < TOLERANCE
                        && (normal.dot(axis).abs() - half_angle.0.sin()).abs() < TOLERANCE =>
                {
                    let radial =
                        (normal - axis * normal.dot(axis)).normalize() * -normal.dot(axis).signum();
                    let direction = axis + half_angle.0.tan() * radial;
                    let sample = surface1.subs(
                        (domain1.0 .0 + domain1.0 .1) / 2.,
                        (domain1.1 .0 + domain1.1 .1) / 2.,
                    );
                    let height = (sample - on_axis).dot(axis);
                    Some((on_axis + height * direction, direction.normalize()))
                }
                _ => None,
            };
            if let Some((point, direction)) = tangent_line {
                let interval = |surface: &Surface, domain: Domain| {
                    let (u, v) = surface.search_nearest_parameter(point, None, 100)?;
                    let (du, dv) =
                        surface.search_nearest_parameter(point + direction, Some((u, v)), 100)?;
                    let mut start = [u, v];
                    let mut next = [du, dv];
                    if let Some(side) = angular(surface) {
                        let (a, b) = [domain.0, domain.1][side];
                        let turn = 2. * PI;
                        start[side] -= turn * ((start[side] - (a + b) / 2.) / turn).round();
                        next[side] -= turn * ((next[side] - start[side]) / turn).round();
                    }
                    clip(
                        (start[0], start[1]),
                        (next[0] - start[0], next[1] - start[1]),
                        domain,
                    )
                };
                let (a0, b0) = interval(surface0, domain0)?;
                let (a1, b1) = interval(surface1, domain1)?;
                let (a, b) = (a0.max(a1), b0.min(b1));
                return Some(if a < b {
                    vec![Curve::Line(Line(
                        point + a * direction,
                        point + b * direction,
                    ))]
                } else {
                    Vec::new()
                });
            }
            if !normal.cross(axis).so_small() {
                if let Elementary::Cylinder { radius, .. } = elementary {
                    let axial = normal.dot(axis);
                    if axial.abs() < TOLERANCE {
                        let distance = (origin - on_axis).dot(normal);
                        let square = radius * radius - distance * distance;
                        if square < 0. {
                            return Some(Vec::new());
                        }
                        let side = axis.cross(normal).normalize() * square.sqrt();
                        let mut curves = Vec::new();
                        for point in [
                            on_axis + normal * distance + side,
                            on_axis + normal * distance - side,
                        ] {
                            let (u, v) = surface0.search_nearest_parameter(point, None, 100)?;
                            let (du, dv) =
                                surface0.search_nearest_parameter(point + axis, None, 100)?;
                            if let Some((a, b)) = clip((u, v), (du - u, dv - v), domain0) {
                                curves.push(Curve::Line(Line(point + a * axis, point + b * axis)));
                            }
                        }
                        return Some(curves);
                    }
                    let angle = angular(surface1)?;
                    let (a, b) = [domain1.0, domain1.1][angle];
                    let other = match angle {
                        0 => domain1.1,
                        _ => domain1.0,
                    };
                    let mid = (other.0 + other.1) / 2.;
                    let (start, tangent) = if angle == 0 {
                        (surface1.subs(a, mid), surface1.uder(a, mid))
                    } else {
                        (surface1.subs(mid, a), surface1.vder(mid, a))
                    };
                    let x = radial(start, on_axis, axis).normalize();
                    let y = axis.cross(x);
                    let y = y * y.dot(tangent).signum();
                    let x = radius * (x - axis * normal.dot(x) / axial);
                    let y = radius * (y - axis * normal.dot(y) / axial);
                    let center = on_axis + axis * normal.dot(origin - on_axis) / axial;
                    let matrix = Matrix4::from_cols(
                        x.extend(0.),
                        y.extend(0.),
                        normal.extend(0.),
                        center.to_homogeneous(),
                    );
                    return Some(vec![Curve::Conic(Processor::with_transform(
                        TrimmedCurve::new(UnitCircle::<Point3>::new(), (0., b - a)),
                        matrix,
                    ))]);
                }
                if let Elementary::Cone {
                    apex,
                    axis,
                    half_angle,
                } = elementary
                {
                    return cone_plane(plane, domain0, apex, axis, half_angle.0.tan());
                }
                return None;
            }
            let height = origin.to_vec().dot(axis);
            let radius = match &elementary {
                Elementary::Cylinder { radius, .. } => *radius,
                Elementary::Cone { half_angle, .. } => {
                    (height - on_axis.to_vec().dot(axis)) * half_angle.0.tan()
                }
                _ => return None,
            };
            if radius <= TOLERANCE {
                return Some(Vec::new());
            }
            let center = on_axis + axis * (height - on_axis.to_vec().dot(axis));
            // the angle origin of the surface: its point at the start of its angular range,
            // projected to the circle
            let angle = angular(surface1)?;
            let (a0, a1) = [domain1.0, domain1.1][angle];
            // the other parameter at the middle of the surface's own range, a point of
            // positive radius on the surface's own nappe
            let own = surface1.try_range_tuple();
            let other = match angle {
                0 => own.1,
                _ => own.0,
            };
            let other = other.map_or(0.0, |(a, b)| (a + b) / 2.0);
            let at = |t: f64| match angle {
                0 => surface1.subs(t, other),
                _ => surface1.subs(other, t),
            };
            let start = at(a0);
            let x = radial(start, center, axis).normalize();
            let y = axis.cross(x);
            // A cone's canonical axis points into its nappe, which may oppose the
            // surface's increasing angular parameter (for example, a narrowing hole).
            let tangent = match angle {
                0 => surface1.uder(a0, other),
                _ => surface1.vder(other, a0),
            };
            let y = y * y.dot(tangent).signum();
            let matrix = Matrix4::from_cols(
                (x * radius).extend(0.0),
                (y * radius).extend(0.0),
                x.cross(y).extend(0.0),
                center.to_homogeneous(),
            );
            let circle = TrimmedCurve::new(UnitCircle::<Point3>::new(), (0.0, a1 - a0));
            Some(vec![Curve::Conic(Processor::with_transform(
                circle, matrix,
            ))])
        }
    }
}

fn cone_plane(
    plane: &Plane,
    domain: Domain,
    apex: Point3,
    axis: Vector3,
    tangent: f64,
) -> Option<Vec<Curve>> {
    let x = axis.cross(plane.normal()).normalize();
    let y = plane.normal().cross(x).normalize();
    let origin = plane.origin();
    let delta = origin - apex;
    let k = 1. + tangent * tangent;
    let a = 1. - k * axis.dot(y).powi(2);
    let d = delta.dot(x);
    let e = delta.dot(y) - k * delta.dot(axis) * y.dot(axis);
    let f = delta.magnitude2() - k * delta.dot(axis).powi(2) - d * d;
    let bounds = [domain.0 .0, domain.0 .1]
        .into_iter()
        .flat_map(|u| [domain.1 .0, domain.1 .1].map(|v| plane.subs(u, v)))
        .collect::<Vec<_>>();
    let quadratic = |at: &dyn Fn(f64) -> Vector4, derivative: Vector4, lo: f64, hi: f64| {
        Curve::NurbsCurve(NurbsCurve::new(BSplineCurve::new(
            KnotVec::bezier_knot(2),
            vec![at(lo), at(lo) + derivative * (hi - lo) / 2., at(hi)],
        )))
    };
    if a.abs() < 1e-10 {
        if e.abs() < TOLERANCE {
            return None;
        }
        let center = origin - x * d - y * f / (2. * e);
        let (lo, hi) = bounds
            .iter()
            .map(|p| (*p - center).dot(x))
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                (a.min(v), b.max(v))
            });
        let at = |t: f64| (center + x * t - y * t * t / (2. * e)).to_homogeneous();
        return Some(vec![quadratic(&at, (x - y * lo / e).extend(0.), lo, hi)]);
    }
    let center = origin - x * d - y * e / a;
    let q = f - e * e / a;
    if a > 0. {
        if q >= 0. {
            return Some(Vec::new());
        }
        let matrix = Matrix4::from_cols(
            (x * (-q).sqrt()).extend(0.),
            (y * (-q / a).sqrt()).extend(0.),
            plane.normal().extend(0.),
            center.to_homogeneous(),
        );
        return Some(vec![Curve::Conic(Processor::with_transform(
            TrimmedCurve::new(UnitCircle::<Point3>::new(), (0., 2. * PI)),
            matrix,
        ))]);
    }
    if q.abs() < TOLERANCE {
        return None;
    }
    let (along, across, r, s) = if q > 0. {
        (y, x, (q / -a).sqrt(), q.sqrt())
    } else {
        (x, y, (-q).sqrt(), (q / a).sqrt())
    };
    let reach = bounds
        .iter()
        .map(|p| (*p - center).dot(along).abs())
        .fold(r * 2., f64::max);
    let limit = ((reach - r) / (reach + r)).sqrt().min(1. - 1e-8);
    let mut curves = Vec::new();
    for sign in [-1., 1.] {
        let at = |t: f64| {
            (center.to_vec() * (1. - t * t)
                + along * (sign * r * (1. + t * t))
                + across * (2. * s * t))
                .extend(1. - t * t)
        };
        let derivative = (-center.to_vec() * (-2. * limit)
            + along * (-2. * limit * sign * r)
            + across * (2. * s))
            .extend(2. * limit);
        let curve = quadratic(&at, derivative, -limit, limit);
        if (curve.subs(0.5) - apex).dot(axis) > 0. {
            curves.push(curve);
        }
    }
    Some(curves)
}

pub(super) fn radial(p: Point3, origin: Point3, axis: Vector3) -> Vector3 {
    let r = p - origin;
    r - axis * r.dot(axis)
}

/// The parameter interval of the 2D line `start + t · direction` inside the rectangle.
fn clip(start: (f64, f64), direction: (f64, f64), domain: Domain) -> Option<(f64, f64)> {
    let (mut a, mut b) = (f64::NEG_INFINITY, f64::INFINITY);
    for (s, d, (lo, hi)) in [
        (start.0, direction.0, domain.0),
        (start.1, direction.1, domain.1),
    ] {
        if d.so_small() {
            if s < lo || s > hi {
                return None;
            }
            continue;
        }
        let (t0, t1) = ((lo - s) / d, (hi - s) / d);
        a = a.max(t0.min(t1));
        b = b.min(t0.max(t1));
    }
    (a < b).then_some((a, b))
}

/// The nearest point of `surface` to `p`, by the geometry of a plane, cylinder or cone.
pub(super) fn project(surface: &Surface, p: Point3) -> Option<Point3> {
    Some(match surface.elementary()?.0 {
        Elementary::Plane(plane) => {
            let (origin, normal) = (plane.subs(0.0, 0.0), plane.normal());
            p - normal * (p - origin).dot(normal)
        }
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        } => {
            let r = radial(p, origin, axis);
            p - r + r.normalize() * radius
        }
        Elementary::Cone {
            apex,
            axis,
            half_angle,
        } => {
            let r = radial(p, apex, axis).normalize();
            let generator = axis * half_angle.0.cos() + r * half_angle.0.sin();
            apex + generator * (p - apex).dot(generator)
        }
        _ => return None,
    })
}

#[cfg(test)]
mod section_tests {
    use super::*;

    #[test]
    fn oblique_cone_sections_satisfy_both_surfaces() {
        for transform in [
            Matrix4::identity(),
            Matrix4::from_translation(Vector3::new(7., -2., 4.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.8)),
        ] {
            for slope in [0.5, 1.0, 2.0] {
                let plane = Plane::new(
                    Point3::new(0., 0., 3.),
                    Point3::new(1., 0., 3.),
                    Point3::new(0., 1., 3. + slope),
                )
                .transformed(transform);
                let apex = transform.transform_point(Point3::origin());
                let axis = transform.transform_vector(Vector3::unit_z());
                let curves =
                    cone_plane(&plane, ((-10., 10.), (-10., 10.)), apex, axis, 1.).unwrap();
                assert!(!curves.is_empty());
                for curve in curves {
                    let (a, b) = curve.range_tuple();
                    for i in 0..=100 {
                        let point = curve.subs(a + (b - a) * i as f64 / 100.);
                        let delta = point - apex;
                        assert!((point - plane.origin()).dot(plane.normal()).abs() < 1e-8);
                        assert!(
                            (delta.magnitude2() - 2. * delta.dot(axis).powi(2)).abs() < 1e-7,
                            "{slope} {point:?}"
                        );
                    }
                }
            }
        }
    }
}
