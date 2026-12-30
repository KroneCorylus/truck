//! Isolate a crossing between an existing trim and a ruled chamfer.
use truck_base::cgmath64::control_point::ControlPoint;
use truck_modeling::*;

fn restrict<P: ControlPoint<f64> + Tolerance>(
    mut curve: BSplineCurve<P>,
    (lo, hi): (f64, f64),
) -> Option<BSplineCurve<P>> {
    let (a, b) = curve.range_tuple();
    let noise = 64. * f64::EPSILON * (1. + a.abs() + b.abs());
    if curve.degree() == 0
        || !curve.is_clamped()
        || !lo.is_finite()
        || !hi.is_finite()
        || lo < a - noise
        || hi > b + noise
        || lo.max(a) >= hi.min(b)
    {
        return None;
    }
    if lo > a {
        curve = curve.cut(lo);
    }
    if hi < b {
        curve.cut(hi);
    }
    // Interior jumps would invalidate the derivative bound.
    let degree = curve.degree();
    let knots = curve.knot_vec();
    (1..curve.control_points().len())
        .all(|i| knots[i] < knots[i + degree])
        .then_some(curve)
}

// A clamped spline derivative has one active coefficient per pair of controls.
// Ignore zero-span basis functions at the two clamped ends.
fn derivatives<P: ControlPoint<f64>>(curve: &BSplineCurve<P>) -> Vec<P::Diff> {
    let d = curve.derivation();
    d.control_points()[1..curve.control_points().len()].to_vec()
}

// An imported trim may run just beyond a clamped Bézier profile. Restrict
// the derivative by de Casteljau subdivision, including polynomial continuation.
fn profile_velocities(profile: &BSplineCurve<Point3>, lo: f64, hi: f64) -> Option<Vec<Vector3>> {
    let (a, b) = profile.range_tuple();
    if let Some(trim) = restrict(profile.clone(), (lo, hi)) {
        return Some(derivatives(&trim));
    }
    if !profile.is_clamped()
        || profile.degree() == 0
        || profile.control_points().len() != profile.degree() + 1
        || a >= b
        || !lo.is_finite()
        || !hi.is_finite()
        || lo >= b
        || hi <= a
        || hi < lo
    {
        return None;
    }
    let mut controls = derivatives(profile);
    let n = controls.len();
    let split = |controls: &mut [Vector3], t: f64| {
        for i in 1..n {
            for j in 0..n - i {
                controls[j] = controls[j] + (controls[j + 1] - controls[j]) * t;
            }
        }
    };
    split(&mut controls, (lo - a) / (b - a));
    controls.reverse();
    split(&mut controls, (b - hi) / (b - lo));
    Some(controls)
}

// The derivative of a trim on an extrusion is profile'(u) u' + axis v'.
// Products of the two derivative control hulls bound every such tangent.
fn velocities(curve: &Curve, range: (f64, f64)) -> Option<Vec<Vector3>> {
    match curve {
        Curve::BSplineCurve(c) => Some(derivatives(&restrict(c.clone(), range)?)),
        Curve::PCurve(pc) => {
            let Surface::Extruded(s) = &**pc.surface() else {
                return None;
            };
            let Curve::BSplineCurve(profile) = s.entity_curve() else {
                return None;
            };
            let uv = restrict(pc.curve().clone(), range)?;
            let bbox = uv.roughly_bounding_box();
            let du = profile_velocities(profile, bbox.min().x, bbox.max().x)?;
            let speed: BoundingBox<_> = derivatives(&uv).into_iter().collect();
            let mut hull = Vec::new();
            for x in [speed.min().x, speed.max().x] {
                for y in [speed.min().y, speed.max().y] {
                    hull.extend(du.iter().map(|v| *v * x + s.extruding_vector() * y));
                }
            }
            Some(hull)
        }
        _ => None,
    }
}

pub(super) fn crossing(curve: &Curve, blend: &Surface) -> Option<Option<Point3>> {
    if !matches!(curve, Curve::BSplineCurve(_) | Curve::PCurve(_)) {
        return super::consumed_chamfer_exit(curve, blend);
    }
    let Surface::BSplineSurface(s) = blend else {
        return None;
    };
    if s.udegree() != 3
        || s.vdegree() != 1
        || s.control_points().iter().any(|r| r.len() != 2)
        || s.range_tuple().1 != (0., 1.)
    {
        return None;
    }
    let rails = [s.row_curve(0), s.row_curve(1)];
    let (a, b) = curve.range_tuple();
    let (u0, u1) = s.range_tuple().0;
    let mut boxes = vec![(Vector3::new(a, u0, 0.), Vector3::new(b, u1, 1.), 0)];
    let mut root = None;
    let mut budget = 2048;
    while let Some((lo, hi, depth)) = boxes.pop() {
        if budget == 0 || depth > 33 {
            return None;
        }
        budget -= 1;
        let mid = (lo + hi) * 0.5;
        let r = (hi - lo) * 0.5;
        let f = curve.subs(mid.x) - s.subs(mid.y, mid.z);
        if !f.magnitude2().is_finite() {
            return None;
        }
        let jac = Matrix3::from_cols(
            curve.der(mid.x),
            -s.uder(mid.y, mid.z),
            -s.vder(mid.y, mid.z),
        );
        let ct = velocities(curve, (lo.x, hi.x))?;
        let [l, h] = rails
            .each_ref()
            .map(|rail| restrict(rail.clone(), (lo.y, hi.y)));
        let (l, h) = (l?, h?);
        let dv: Vec<_> = l
            .control_points()
            .iter()
            .zip(h.control_points())
            .map(|(a, b)| *a - *b)
            .collect();
        let mut du = Vec::new();
        for (a, b) in derivatives(&l).into_iter().zip(derivatives(&h)) {
            for v in [lo.z, hi.z] {
                du.push(-a * (1. - v) - b * v);
            }
        }
        let columns = [&ct, &du, &dv];
        // Enclose F on the box by the mean value theorem, first in world
        // coordinates and then in the local frame of the inverse Jacobian.
        let bound = |matrix: Matrix3, identity: Matrix3| -> Option<Vector3> {
            let mut radius = Vector3::zero();
            for j in 0..3 {
                let mut limit = Vector3::zero();
                for &d in columns[j] {
                    let err = matrix * d - identity[j];
                    for i in 0..3 {
                        if !err[i].is_finite() {
                            return None;
                        }
                        limit[i] = f64::max(limit[i], err[i].abs());
                    }
                }
                radius += limit * r[j];
            }
            Some(radius)
        };
        let reach = bound(Matrix3::identity(), Matrix3::zero())?;
        if (0..3).any(|i| f[i].abs() > reach[i] + TOLERANCE2) {
            continue;
        }
        if let Some(inv) = jac.invert() {
            let center = mid - inv * f;
            let mut width = bound(inv, Matrix3::identity())?;
            for i in 0..3 {
                width[i] += TOLERANCE2 * (1. + inv.row(i).magnitude());
            }
            if (0..3).any(|i| center[i] - width[i] > hi[i] || center[i] + width[i] < lo[i]) {
                continue;
            }
            // A strictly interior Newton enclosure gives one transverse root.
            if (0..3).all(|i| center[i] - width[i] > lo[i] && center[i] + width[i] < hi[i]) {
                let ((u, v), t) = algo::surface::search_intersection_parameter(
                    blend,
                    (center.y, center.z),
                    curve,
                    center.x,
                    100,
                )?;
                let at = Vector3::new(t, u, v);
                if (0..3).any(|i| !(lo[i]..=hi[i]).contains(&at[i])) || root.is_some() {
                    return None;
                }
                let point = curve.subs(t);
                if !point.near(&s.subs(u, v)) {
                    return None;
                }
                root = Some(point);
                continue;
            }
        }
        let j = depth % 3;
        let mut left = hi;
        let mut right = lo;
        left[j] = mid[j];
        right[j] = mid[j];
        boxes.push((lo, left, depth + 1));
        boxes.push((right, hi, depth + 1));
    }
    Some(root)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_derivatives_cover_a_trim_past_the_bezier_ends() {
        let profile = BSplineCurve::new(
            KnotVec::bezier_knot(3),
            vec![
                Point3::new(0., 0., 0.),
                Point3::new(1., 2., 0.),
                Point3::new(2., -3., 1.),
                Point3::new(3., 0., 1.),
            ],
        );
        let (lo, hi) = (-0.00001, 1.002);
        let controls = profile_velocities(&profile, lo, hi).unwrap();
        let derivative = BSplineCurve::new(KnotVec::bezier_knot(2), controls);
        for i in 0..=32 {
            let t = i as f64 / 32.;
            assert!(derivative
                .subs(1. - t)
                .near(&profile.der(lo + t * (hi - lo))));
        }
    }

    #[test]
    fn curved_terminal_requires_one_transverse_crossing() {
        let rail = BSplineCurve::new(
            KnotVec::bezier_knot(3),
            (0..4).map(|i| Point3::new(i as f64 / 3., 0., 0.)).collect(),
        );
        let blend = Surface::BSplineSurface(BSplineSurface::homotopy(
            rail.clone(),
            rail.transformed(Matrix4::from_translation(Vector3::unit_y())),
        ));
        let parabola = |z: [f64; 3]| {
            Curve::BSplineCurve(BSplineCurve::new(
                KnotVec::bezier_knot(2),
                (0..3)
                    .map(|i| Point3::new(i as f64 / 2., 0.4, z[i]))
                    .collect(),
            ))
        };
        let single = parabola([-0.2, -0.2, 0.8]);
        for curve in [single.clone(), single.inverse()] {
            let p = crossing(&curve, &blend).unwrap().unwrap();
            assert!(p.near(&Point3::new(0.2_f64.sqrt(), 0.4, 0.)));
        }
        assert_eq!(crossing(&parabola([0.26, -0.24, 0.26]), &blend), Some(None));
        assert!(crossing(&parabola([0.16, -0.34, 0.16]), &blend).is_none());
        assert!(crossing(&parabola([0.25, -0.25, 0.25]), &blend).is_none());
    }
}
