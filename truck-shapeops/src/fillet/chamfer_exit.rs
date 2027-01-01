//! Isolate a crossing between an existing trim and a ruled chamfer.
use truck_base::cgmath64::control_point::ControlPoint;
use truck_modeling::*;

fn restrict<P: ControlPoint<f64> + Tolerance>(
    mut curve: BSplineCurve<P>,
    (lo, hi): (f64, f64),
) -> Option<BSplineCurve<P>> {
    let (a, b) = curve.range_tuple();
    let noise = 64. * f64::EPSILON * (a.abs() + b.abs());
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

fn unit_range<P: ControlPoint<f64>>(curve: &BSplineCurve<P>) -> Option<BSplineCurve<P>> {
    let mut knots = curve.knot_vec().clone();
    knots.try_normalize().ok()?;
    BSplineCurve::try_new(knots, curve.control_points().clone()).ok()
}

/// Returns the only point where `curve` crosses `blend`, or `Some(None)` if they do not meet.
///
/// `None` rejects an unsupported shape, a tangency and more than one crossing.
pub(in crate::fillet) fn crossing(curve: &Curve, blend: &Surface) -> Option<Option<Point3>> {
    // Parameters run from 0 to 1, so the limits on them do not depend on the units of the knots.
    let curve = &match curve {
        Curve::BSplineCurve(c) => Curve::BSplineCurve(unit_range(c)?),
        Curve::PCurve(c) => Curve::PCurve(PCurve::new(unit_range(c.curve())?, c.surface().clone())),
        _ => return super::consumed_chamfer_exit(curve, blend),
    };
    let Surface::BSplineSurface(s) = blend else {
        return None;
    };
    if s.udegree() != 3
        || s.vdegree() != 1
        || s.control_points().iter().any(|r| r.len() != 2)
        || !s.is_clamped()
    {
        return None;
    }
    let rails = [unit_range(&s.row_curve(0))?, unit_range(&s.row_curve(1))?];
    let s = &BSplineSurface::homotopy(rails[0].clone(), rails[1].clone());
    // A trim on an unsupported surface may have no points, so this comes before any of them.
    velocities(curve, (0., 1.))?;
    // No enclosure around a crossing at an end of the curve stays inside the domain.
    let ends = [0., 1.].map(|t| {
        let point = curve.subs(t);
        let (u, v) = s.search_parameter(point, None, 100)?;
        let (u, v) = (u.clamp(0., 1.), v.clamp(0., 1.));
        let on_blend = s.subs(u, v).near(&point);
        on_blend.then_some(Vector3::new(t, u, v))
    });
    let mut boxes = vec![(Vector3::zero(), Vector3::from_value(1.), 0)];
    // The crossing and a box without any other one.
    let mut root: Option<(f64, [Vector3; 2])> = None;
    let mut budget = 2048;
    while let Some((lo, hi, depth)) = boxes.pop() {
        if budget == 0 || depth > 33 {
            return None;
        }
        budget -= 1;
        let part = [lo, hi];
        // The parts overlap, so a root on the cut between two of them is inside both.
        let margin = (hi - lo) / 16.;
        let lo = (lo - margin).map(|x| x.max(0.));
        let hi = (hi + margin).map(|x| x.min(1.));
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
        let bound = |matrix: Matrix3, identity: Matrix3| -> Option<Matrix3> {
            let mut limits = Matrix3::zero();
            for j in 0..3 {
                for &d in columns[j] {
                    let err = matrix * d - identity[j];
                    for i in 0..3 {
                        if !err[i].is_finite() {
                            return None;
                        }
                        limits[j][i] = f64::max(limits[j][i], err[i].abs());
                    }
                }
            }
            Some(limits)
        };
        // The end of the curve in this box, up to rounding.
        let end = ends
            .into_iter()
            .flatten()
            .find(|at| (0..3).all(|i| lo[i] - TOLERANCE2 <= at[i] && at[i] <= hi[i] + TOLERANCE2));
        let reach = bound(Matrix3::identity(), Matrix3::zero())? * r;
        if end.is_none() && (0..3).any(|i| f[i].abs() > reach[i] + TOLERANCE2) {
            continue;
        }
        if let Some(inv) = jac.invert() {
            let center = mid - inv * f;
            let limits = bound(inv, Matrix3::identity())?;
            let mut width = limits * r;
            for i in 0..3 {
                width[i] += TOLERANCE2 * (1. + inv.row(i).magnitude());
            }
            if end.is_none()
                && (0..3).any(|i| center[i] - width[i] > hi[i] || center[i] + width[i] < lo[i])
            {
                continue;
            }
            // A contracting enclosure holds one root at most. It is the end of the curve if the
            // distance between them is within the tolerance.
            if let Some(at) = end.filter(|_| (0..3).all(|i| width[i] < r[i])) {
                let offset = inv * (curve.subs(at.x) - s.subs(at.y, at.z));
                let gap = (Matrix3::identity() - limits).invert()? * offset.map(f64::abs);
                let speed = ct.iter().map(|d| d.magnitude()).fold(0., f64::max);
                if gap.x * speed <= TOLERANCE {
                    if root
                        .replace((at.x, [lo, hi]))
                        .is_some_and(|(t, _)| t != at.x)
                    {
                        return None;
                    }
                    continue;
                }
            }
            // A strictly interior Newton enclosure gives one transverse root.
            if (0..3).all(|i| center[i] - width[i] > lo[i] && center[i] + width[i] < hi[i]) {
                let ((u, v), t) = algo::surface::search_intersection_parameter(
                    s,
                    (center.y, center.z),
                    curve,
                    center.x,
                    100,
                )?;
                let at = Vector3::new(t, u, v);
                let inside =
                    |[lo, hi]: [Vector3; 2]| (0..3).all(|i| (lo[i]..=hi[i]).contains(&at[i]));
                if !inside([lo, hi]) || root.is_some_and(|(_, found)| !inside(found)) {
                    return None;
                }
                if !curve.subs(t).near(&s.subs(u, v)) {
                    return None;
                }
                root.get_or_insert((t, [lo, hi]));
                continue;
            }
        }
        let [lo, hi] = part;
        let j = depth % 3;
        let cut = (lo[j] + hi[j]) / 2.;
        let mut left = hi;
        let mut right = lo;
        left[j] = cut;
        right[j] = cut;
        boxes.push((lo, left, depth + 1));
        boxes.push((right, hi, depth + 1));
    }
    Some(root.map(|(t, _)| curve.subs(t)))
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
        // z = x - x² / 2, and z = x - x², which ends on the blend as well.
        for curve in [parabola([0., 0.5, 0.5]), parabola([0., 0.5, 0.5]).inverse()] {
            let p = crossing(&curve, &blend).unwrap().unwrap();
            assert!(p.near(&Point3::new(0., 0.4, 0.)));
        }
        assert!(crossing(&parabola([0., 0.5, 0.]), &blend).is_none());
        // A second crossing at 0.01, and a start that only touches the blend.
        assert!(crossing(&parabola([0., -0.005, 0.99]), &blend).is_none());
        assert!(crossing(&parabola([0., 0., 1.]), &blend).is_none());
    }

    #[test]
    fn a_crossing_on_the_cut_between_two_boxes_is_found() {
        // z = (x - root) * (x + 0.3) is too curved for the first box to isolate the root.
        for root in [0.5, 0.25, 0.75, 0.375, 0.4375, 0.453125, 0.3, 0.6] {
            let z = [
                -0.3 * root,
                0.5 * (0.3 - root) - 0.3 * root,
                1.3 * (1. - root),
            ];
            let points = (0..3).map(|i| Point3::new(i as f64 / 2., 0.5, z[i]));
            let curve = BSplineCurve::new(KnotVec::bezier_knot(2), points.collect());
            for curve in [curve.clone(), curve.inverse()] {
                let p = crossing(&curve.into(), &rectangle(1., (0., 1.)));
                assert!(
                    p.unwrap().unwrap().near(&Point3::new(root, 0.5, 0.)),
                    "{root}"
                );
            }
        }
    }

    fn knots(degree: usize, (a, b): (f64, f64)) -> KnotVec {
        let mut knots = KnotVec::bezier_knot(degree);
        knots.transform(b - a, a);
        knots
    }

    // The rectangle from x = 0 to `length` and y = 0 to 1 at z = 0.
    fn rectangle(length: f64, range: (f64, f64)) -> Surface {
        let row = |i: usize| {
            [0., 1.]
                .map(|y| Point3::new(length * i as f64 / 3., y, 0.))
                .to_vec()
        };
        Surface::BSplineSurface(BSplineSurface::new(
            (knots(3, range), KnotVec::bezier_knot(1)),
            (0..4).map(row).collect(),
        ))
    }

    fn extrusion(profile: Curve) -> Box<Surface> {
        Box::new(Surface::Extruded(ExtrudedCurve::by_extrusion(
            profile,
            Vector3::unit_z(),
        )))
    }

    #[test]
    fn the_units_of_the_knots_do_not_matter() {
        // A parabola over x from `start` to `start + size` with the controls `z`, a blend from
        // x = 0 to `length` at z = 0, and the x of the crossing.
        let inside = [-0.2, -0.2, 0.8];
        let end = [0., 0.5, 0.5];
        let x = 0.2_f64.sqrt();
        let cases = [
            (0., 1., inside, 1., Some(Some(x))),
            (0., 1., end, 1., Some(Some(0.))),
            (0.5, 0.25, end, 1., Some(Some(0.5))),
            // Ends above the blend, one of them within the tolerance.
            (0.5, 0.25, [5e-7, 0.5, 0.5], 1., Some(Some(0.5))),
            (0.5, 0.25, [5e-6, 0.5, 0.5], 1., Some(None)),
            (0., 1., [0.26, -0.24, 0.26], 1., Some(None)),
            // Second crossings at 0.01 and 0.0005.
            (0., 1., [0., -0.005, 0.99], 1., None),
            (0., 0.01, [0., -0.00025, 0.0095], 1000., None),
            // Crossings beside the end of the blend.
            (-0.0001, 1., end, 1000., Some(None)),
            (-0.0001 - x, 1., inside, 1000., Some(None)),
            (-0.00001 - x, 1., inside, 1., Some(None)),
        ];
        let ranges = [(0., 1.), (0., 1e-7), (5., 5.001), (-1e6, 1e6)];
        for (start, size, z, length, expected) in cases {
            for (i, j) in (0..16).map(|i| (ranges[i / 4], ranges[i % 4])) {
                let blend = rectangle(length, i);
                let at = |i: usize| start + size * i as f64 / 2.;
                let spline = BSplineCurve::new(
                    knots(2, j),
                    (0..3).map(|i| Point3::new(at(i), 0.4, z[i])).collect(),
                );
                // The same curve on an extrusion of the line from x = -1 to 2.
                let profile = [-1., 2.].map(|x| Point3::new(x, 0.4, 0.)).to_vec();
                let u = |x: f64| i.0 + (i.1 - i.0) * (x + 1.) / 3.;
                let trim = PCurve::new(
                    BSplineCurve::new(
                        knots(2, j),
                        (0..3).map(|i| Point2::new(u(at(i)), z[i])).collect(),
                    ),
                    extrusion(Curve::BSplineCurve(BSplineCurve::new(knots(1, i), profile))),
                );
                for curve in [Curve::BSplineCurve(spline), Curve::PCurve(trim)] {
                    for curve in [curve.clone(), curve.inverse()] {
                        let found = crossing(&curve, &blend);
                        let case = format!("{start} {size} {z:?} {i:?} {j:?}: {found:?}");
                        match (found, expected) {
                            (Some(Some(p)), Some(Some(x))) => {
                                assert!(p.near(&Point3::new(x, 0.4, 0.)), "{case}")
                            }
                            (found, expected) => {
                                assert_eq!(
                                    found.map(|p| p.is_some()),
                                    expected.map(|_| false),
                                    "{case}"
                                )
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_trim_on_an_unresolved_profile_is_refused() {
        let blend = rectangle(1., (0., 1.));
        // The line from x = 0 to 1 at y = 0.4, as the intersection of two planes. It has no point
        // where the leader stands still.
        let profile = |x: [f64; 4]| {
            let origin = Point3::new(0., 0.4, 0.);
            let (x_axis, y_axis) = (Vector3::unit_x(), Vector3::unit_y());
            Curve::IntersectionCurve(IntersectionCurve::new(
                Box::new(Plane::new(origin, origin + x_axis, origin + Vector3::unit_z()).into()),
                Box::new(Plane::new(origin, origin + x_axis, origin + y_axis).into()),
                Box::new(Curve::BSplineCurve(BSplineCurve::new(
                    KnotVec::from(vec![0., 0., 0.4, 0.6, 1., 1.]),
                    x.map(|x| Point3::new(x, 0.4, 0.)).to_vec(),
                ))),
            ))
        };
        let trim = |profile: Curve| {
            let controls = vec![Point2::new(0., -0.5), Point2::new(1., 0.5)];
            let controls = BSplineCurve::new(KnotVec::bezier_knot(1), controls);
            Curve::PCurve(PCurve::new(controls, extrusion(profile)))
        };
        for (x, gap) in [
            ([0., 0.5, 0.5, 1.], 0.5),
            ([0., 0., 0.6, 1.], 0.2),
            ([0., 0.4, 1., 1.], 0.8),
        ] {
            let curve = trim(profile(x));
            assert!(curve.try_subs(gap).is_none());
            assert!(crossing(&curve, &blend).is_none());
        }
        let line = vec![Point3::new(0., 0.4, 0.), Point3::new(1., 0.4, 0.)];
        let line = BSplineCurve::new(KnotVec::bezier_knot(1), line);
        let p = crossing(&trim(Curve::BSplineCurve(line)), &blend)
            .unwrap()
            .unwrap();
        assert!(p.near(&Point3::new(0.5, 0.4, 0.)));
    }
}
