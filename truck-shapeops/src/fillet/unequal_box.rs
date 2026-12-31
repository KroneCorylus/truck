use truck_modeling::*;

/// Two adjacent edges of an unsplit rectangular box. Local u/v/d point inward from the corner;
/// a is the radius along v and b along u. The retained section at depth d is
/// [a-sqrt(2ad-d²),U] × [b-sqrt(2bd-d²),V], clipping each inset to zero at d=r.
pub(in crate::fillet) fn build(
    shell: &Shell,
    selected: &[(EdgeID, f64)],
    tol: f64,
) -> Option<Shell> {
    if selected.len() != 2 || shell.len() != 6 || !shell.is_geometric_consistent() {
        return None;
    }
    let mut selected = selected.to_vec();
    selected.sort_by(|a, b| b.1.total_cmp(&a.1));
    let (a, b) = (selected[0].1, selected[1].1);
    let clearance = clearance(tol);
    if b <= clearance || a - b <= clearance {
        return None;
    }
    let edges: Vec<_> = selected
        .iter()
        .map(|(id, _)| shell.edge_iter().find(|e| e.id() == *id))
        .collect::<Option<_>>()?;
    let corner = [edges[0].front(), edges[0].back()]
        .into_iter()
        .find(|v| *v == edges[1].front() || *v == edges[1].back())?;
    let away = |e: &Edge| {
        if e.front() == corner {
            e.back().point() - corner.point()
        } else {
            e.front().point() - corner.point()
        }
    };
    let (dv, du) = (away(&edges[0]), away(&edges[1]));
    let (u_len, v_len) = (du.magnitude(), dv.magnitude());
    let (u, v) = (du / u_len, dv / v_len);
    if u.dot(v).abs() > TOLERANCE {
        return None;
    }
    let top = shell.iter().find(|f| {
        selected
            .iter()
            .all(|(id, _)| f.edge_iter().any(|e| e.id() == *id))
    })?;
    let (Elementary::Plane(plane), forward) = top.oriented_surface().elementary()? else {
        return None;
    };
    let d = plane.normal() * if forward { -1. } else { 1. };
    if d.dot(u).abs() > TOLERANCE || d.dot(v).abs() > TOLERANCE {
        return None;
    }
    let origin = corner.point();
    let local = |p: Point3| {
        let x = p - origin;
        Point3::new(x.dot(u), x.dot(v), x.dot(d))
    };
    let world = |p: Point3| origin + u * p.x + v * p.y + d * p.z;
    let w = shell
        .vertex_iter()
        .map(|p| local(p.point()).z)
        .fold(0_f64, f64::max);
    if a + clearance >= u_len || b + clearance >= v_len || a + clearance >= w {
        return None;
    }
    let lengths = [u_len, v_len, w];
    let mut masks = std::collections::HashSet::new();
    for vertex in shell.vertex_iter() {
        let p = local(vertex.point());
        let mut mask = 0;
        for k in 0..3 {
            if (p[k] - lengths[k]).abs() <= TOLERANCE {
                mask |= 1 << k;
            } else if p[k].abs() > TOLERANCE {
                return None;
            }
        }
        masks.insert(mask);
    }
    if masks.len() != 8 {
        return None;
    }
    let mut face_keys = Vec::new();
    for face in shell {
        let boundaries = face.boundaries();
        if boundaries.len() != 1 || boundaries[0].len() != 4 {
            return None;
        }
        let (Elementary::Plane(plane), forward) = face.oriented_surface().elementary()? else {
            return None;
        };
        let n = plane.normal() * if forward { 1. } else { -1. };
        let key = (0..6).find(|&key| {
            let k = key / 2;
            let axis = [u, v, d][k];
            let value = if key % 2 == 0 { 0. } else { lengths[k] };
            n.dot(axis) * if key % 2 == 0 { -1. } else { 1. } > 1. - TOLERANCE
                && face
                    .vertex_iter()
                    .all(|p| (local(p.point())[k] - value).abs() <= TOLERANCE)
        })?;
        if face_keys.contains(&key) {
            return None;
        }
        for edge in face.edge_iter() {
            let curve = edge.curve();
            // Only exact linear geometry, including degree-one imported splines.
            let straight = match curve {
                Curve::Line(_) => true,
                Curve::BSplineCurve(ref c) => c.degree() == 1 && c.control_points().len() == 2,
                Curve::NurbsCurve(ref c) => {
                    let points = c.control_points();
                    let (lo, hi) = c.range_tuple();
                    c.degree() == 1
                        && points.len() == 2
                        && c.is_clamped()
                        && c.knot_vec().iter().all(|t| t.is_finite())
                        && hi > lo
                        && (hi - lo).is_finite()
                        && (1. / (hi - lo)).is_finite()
                        && points.iter().all(|p| {
                            p.w != 0.
                                && (0..4).all(|i| p[i].is_finite())
                                && (0..3).all(|i| (p[i] / p.w).is_finite())
                        })
                        && points[0].w.signum() == points[1].w.signum()
                }
                _ => false,
            };
            if !straight {
                return None;
            }
            let p = local(edge.front().point());
            let q = local(edge.back().point());
            if (0..3).filter(|&k| (p[k] - q[k]).abs() > TOLERANCE).count() != 1 {
                return None;
            }
        }
        face_keys.push(key);
    }
    let seam = seam(a, b, origin, u, v, d, tol)?;
    let q = a - (2. * a * b - b * b).sqrt();
    let points = [
        Point3::new(0., 0., w),
        Point3::new(u_len, 0., w),
        Point3::new(u_len, v_len, w),
        Point3::new(0., v_len, w),
        Point3::new(0., 0., a),
        Point3::new(0., v_len, a),
        Point3::new(a, b, 0.),
        Point3::new(u_len, b, 0.),
        Point3::new(u_len, v_len, 0.),
        Point3::new(a, v_len, 0.),
        Point3::new(q, 0., b),
        Point3::new(u_len, 0., b),
    ];
    let vertices: Vec<_> = points.iter().map(|&p| Vertex::new(world(p))).collect();
    let arc = |i: usize, j: usize, center: Point3| {
        let middle = center
            + ((points[i] - center) + (points[j] - center)).normalize()
                * (points[i] - center).magnitude();
        builder::circle_arc(&vertices[i], &vertices[j], world(middle))
    };
    let a_arc = arc(9, 5, Point3::new(a, v_len, a));
    let b_arc = arc(7, 11, Point3::new(u_len, b, b));
    let mut sa: Surface = ExtrudedCurve::by_extrusion(a_arc.oriented_curve(), -v * v_len).into();
    let mut sb: Surface = ExtrudedCurve::by_extrusion(b_arc.oriented_curve(), -u * u_len).into();
    if sa.normal(0.5, 0.5).dot(-u - d) < 0. {
        sa.invert();
    }
    if sb.normal(0.5, 0.5).dot(-v - d) < 0. {
        sb.invert();
    }
    let mut cache = std::collections::HashMap::new();
    cache.insert((9, 5), a_arc);
    cache.insert((7, 11), b_arc);
    cache.insert((10, 4), arc(10, 4, Point3::new(a, 0., a)));
    cache.insert((6, 10), Edge::new(&vertices[6], &vertices[10], seam));
    let mut wire = |ids: &[usize]| {
        let mut edges = Vec::new();
        for i in 0..ids.len() {
            let (a, b) = (ids[i], ids[(i + 1) % ids.len()]);
            let edge = if let Some(e) = cache.get(&(a, b)) {
                e.clone()
            } else if let Some(e) = cache.get(&(b, a)) {
                e.inverse()
            } else {
                let e = builder::line(&vertices[a], &vertices[b]);
                cache.insert((a, b), e.clone());
                e
            };
            edges.push(edge);
        }
        Wire::from(edges)
    };
    let loops: [&[usize]; 6] = [
        &[0, 3, 5, 4],
        &[1, 11, 7, 8, 2],
        &[0, 4, 10, 11, 1],
        &[3, 2, 8, 9, 5],
        &[6, 9, 8, 7],
        &[0, 1, 2, 3],
    ];
    let mut result = Shell::new();
    for (face, key) in shell.iter().zip(face_keys) {
        let mut boundary = wire(loops[key]);
        let surface = face.oriented_surface();
        let p: Vec<_> = boundary.iter().map(|e| e.front().point()).collect();
        let normal = (p[1] - p[0]).cross(p[2] - p[1]);
        if normal.dot(surface.normal(0.5, 0.5)) < 0. {
            boundary.invert();
        }
        result.push(Face::try_new(vec![boundary], surface).ok()?);
    }
    for (ids, surface) in [(&[6, 10, 4, 5, 9][..], sa), (&[6, 7, 11, 10][..], sb)] {
        let boundary = wire(ids);
        // Oppose the already assembled support uses; this also handles either frame handedness.
        let first = boundary.iter().find_map(|e| {
            result
                .edge_iter()
                .find(|other| other.id() == e.id())
                .map(|other| (e.orientation(), other.orientation()))
        })?;
        let boundary = if first.0 == first.1 {
            boundary.inverse()
        } else {
            boundary
        };
        result.push(Face::try_new(vec![boundary], surface).ok()?);
    }
    Some(result)
}

fn clearance(tol: f64) -> f64 { (8. * tol).max(100. * TOLERANCE) }

/// Distance a crease may keep from its cylinders, half for its fit and half for roundoff.
fn accuracy(tol: f64) -> f64 { (tol * 1e-5).min(TOLERANCE * 0.01) }

fn distinct([a, b]: [f64; 2], tol: f64) -> bool {
    a.min(b) > clearance(tol) && (a - b).abs() > clearance(tol)
}

/// Distance of a round from its contact line at `depth` below the plane it is tangent to.
fn reach(radius: f64, depth: f64) -> f64 { (depth * (2. * radius - depth)).sqrt() }

/// Steps along a crease in the plane two rounds are tangent to. `steps[i]` runs along the other
/// round's axis, one unit away from the contact line of round `i` in the direction `outward[i]`.
/// Their length is one over the sine of the angle between the axes.
fn crease_steps(axes: [Vector3; 2], outward: [Vector3; 2]) -> [Vector3; 2] {
    [(1, 0), (0, 1)].map(|(other, i)| axes[other] / axes[other].dot(outward[i]))
}

/// Allowance for a crease measured from cylinders, whose distance to either axis depends on
/// how closely `steps` and `d` are dual to `outward` and `d`.
fn crease_error(
    radii: [f64; 2],
    start: Point3,
    outward: [Vector3; 2],
    steps: [Vector3; 2],
    d: Vector3,
) -> f64 {
    let size = radii[0].max(radii[1]) * steps[0].magnitude().max(steps[1].magnitude());
    frame_error([steps[0], steps[1], d], [outward[0], outward[1], d], size)
        + arithmetic_error(start, size)
}

/// Whether two rounds meeting at `corner` have a crease within the construction tolerance.
/// `edges` are unit vectors along the rounded edges. The crease ends at `depth` below their
/// plane.
pub(in crate::fillet) fn admits_crease(
    radii: [f64; 2],
    depth: f64,
    corner: Point3,
    edges: [Vector3; 2],
    tol: f64,
) -> bool {
    let d = edges[0].cross(edges[1]).normalize();
    let outward = edges.map(|edge| edge.cross(d));
    let steps = crease_steps(edges, outward);
    let error = crease_error(radii, corner, outward, steps, d);
    distinct(radii, tol)
        && error < accuracy(tol) * 0.5
        && spline_crease(radii, depth, corner, steps, d, tol).is_some()
}

/// The crease between cylinders tangent to one plane, from their common contact on that plane to
/// the wall where the shallower round ends. The walls may lean either way. The cylinders may
/// cross at any angle that [`admits_crease`] accepts, which excludes nearly parallel ones.
///
/// The cylinders touch at that contact, so near it their intersection cannot be sampled reliably.
/// The crease is therefore returned with any error below `TOLERANCE`, although a new corner is
/// only admitted with the finer [`accuracy`].
pub(in crate::fillet) fn crease(
    first: &Surface,
    second: &Surface,
    ends: [Point3; 2],
    tol: f64,
) -> Option<Curve> {
    let cylinder = |surface: &Surface| match surface.elementary()?.0 {
        Elementary::Cylinder {
            origin,
            axis,
            radius,
        } => Some((origin, axis.normalize(), radius)),
        _ => None,
    };
    let sides = [cylinder(first)?, cylinder(second)?];
    let radii = sides.map(|(_, _, radius)| radius);
    if sides[0].1.cross(sides[1].1).so_small() {
        return None;
    }
    let inward = |p: Point3| {
        sides.map(|(origin, axis, radius)| {
            let delta = origin - p;
            (delta - axis * delta.dot(axis)) / radius
        })
    };
    let [a, b] = inward(ends[0]);
    let reversed = !a.near(&b);
    let [start, end] = if reversed { [ends[1], ends[0]] } else { ends };
    let inward = inward(start);
    // Directions carry less roundoff than positions, which a skew frame would magnify.
    let axes = sides.map(|(_, axis, _)| axis);
    let d = axes[0].cross(axes[1]).normalize();
    let d = d * d.dot(inward[0]).signum();
    if !inward.iter().all(|n| n.near(&d)) {
        return None;
    }
    let depth = (end - start).dot(d);
    let outward = axes.map(|axis| {
        let across = axis.cross(d);
        across * (end - start).dot(across).signum()
    });
    let steps = crease_steps(axes, outward);
    let expected =
        start + steps[0] * reach(radii[0], depth) + steps[1] * reach(radii[1], depth) + d * depth;
    if !expected.near(&end) {
        return None;
    }
    // The crease follows circles about `start + d * radius`, off the axes by `radius * (d - n)`.
    let off = inward
        .iter()
        .zip(radii)
        .map(|(n, radius)| radius * (d - n).magnitude())
        .fold(0., f64::max);
    let error = crease_error(radii, start, outward, steps, d) + off;
    let mut curve = (error < TOLERANCE)
        .then(|| spline_crease(radii, depth, start, steps, d, tol))
        .flatten()?;
    if reversed {
        curve.invert();
    }
    Some(curve)
}

/// Position error from treating the measured frames `axes` and `dual` as dual to each other,
/// for a crease of this size. An orthonormal frame is its own dual.
/// For F=[u v d], ||F-Q||₂ <= ||FᵀF-I||₂ <= defect, where Q is
/// its orthogonal polar factor. Local positions have norm < 2*size; 8*size
/// also covers projection/reconstruction through the admitted frame.
/// For a skew frame F with dual G, a position is F times coordinates below 2*size, and
/// GᵀF-I bounds how far its coordinates along G are off.
fn frame_error(axes: [Vector3; 3], dual: [Vector3; 3], size: f64) -> f64 {
    let defect = (0..3)
        .map(|i| {
            (0..3)
                .map(|j| (dual[i].dot(axes[j]) - if i == j { 1. } else { 0. }).abs())
                .sum::<f64>()
        })
        .fold(0_f64, f64::max)
        + 64. * f64::EPSILON;
    if defect < 0.01 {
        8. * size * defect
    } else {
        f64::INFINITY
    }
}

/// Absolute forward-error allowance, using EPSILON (twice unit roundoff).
/// Local point/derivative/control arithmetic costs < 128 eps*size; world
/// conversion < 16 eps*(|o|₁+8 size). The cubic basis evaluator has three
/// recurrence levels (including `1-b`), then four products/additions.
/// On triple-knot spans its nonzero denominators are the span width;
/// basis absolute errors, including joins/endpoints, cost < 128 eps.
/// 1024 covers these errors, frame extraction arithmetic and bound rounding.
/// This is a conservative FP error model, not formal interval certification.
fn arithmetic_error(o: Point3, size: f64) -> f64 {
    1024. * f64::EPSILON * (o.x.abs() + o.y.abs() + o.z.abs() + 8. * size)
}

/// The box crease: `u`, `v` and `d` point inward from the corner `o`, `a` is the inset along
/// `u` and `b` along `v`.
fn seam(a: f64, b: f64, o: Point3, u: Vector3, v: Vector3, d: Vector3, tol: f64) -> Option<Curve> {
    if b > a {
        return None;
    }
    let error = frame_error([u, v, d], [u, v, d], a) + arithmetic_error(o, a);
    (error < accuracy(tol) * 0.5)
        .then(|| spline_crease([a, b], b, o + u * a + v * b, [-u, -v], d, tol))
        .flatten()
}

/// Fits `start + steps[0] reach(radii[0], s) + steps[1] reach(radii[1], s) + d s` for `s`
/// from zero to `depth`.
fn spline_crease(
    radii: [f64; 2],
    depth: f64,
    start: Point3,
    steps: [Vector3; 2],
    d: Vector3,
    tol: f64,
) -> Option<Curve> {
    let eps = accuracy(tol);
    // Keep products, square roots and reciprocals away from overflow/underflow.
    if !eps.is_finite()
        || eps <= 0.
        || depth <= 0.
        || !radii
            .iter()
            .all(|r| (1e-50..=1e50).contains(r) && depth < 2. * r)
        || !(0..3).all(|i| {
            [start[i], steps[0][i], steps[1][i], d[i]]
                .iter()
                .all(|x| x.is_finite())
        })
    {
        return None;
    }
    // s=depth*t² removes the square-root singularity. For g=t*sqrt(A-Bt²) with
    // A=2*r*depth and B=depth², |g''''|=15*A²*B²*t/(A-Bt²)^(7/2) grows with t.
    // Actual rounded knot widths are checked below; triple knots preserve each
    // piece's Hermite bound M*h⁴/384 without a continuity solve.
    let truncation = eps * 0.5;
    let bound: f64 = radii
        .iter()
        .zip(steps)
        .map(|(r, step)| {
            let rest = 2. * r - depth;
            60. * step.magnitude() * depth * (r / rest).powi(2) * (depth / rest).powf(1.5)
        })
        .sum();
    let count = (bound / (384. * truncation)).powf(0.25).ceil() + 1.;
    if !(1. ..=4096.).contains(&count) {
        return None;
    }
    let count = count as usize;
    let point = |t: f64| {
        let s = depth * t * t;
        start + steps[0] * reach(radii[0], s) + steps[1] * reach(radii[1], s) + d * s
    };
    let derivative = |t: f64| {
        let s = depth * t * t;
        let rate = |r: f64| 2. * (r - s) * (depth / (2. * r - s)).sqrt();
        steps[0] * rate(radii[0]) + steps[1] * rate(radii[1]) + d * (2. * depth * t)
    };
    let mut controls = vec![start];
    let mut knots = vec![0.; 4];
    for i in 0..count {
        let (t, s) = (i as f64 / count as f64, (i + 1) as f64 / count as f64);
        let h = s - t;
        if bound * h.powi(4) / 384. >= truncation {
            return None;
        }
        controls.extend([
            point(t) + derivative(t) * h / 3.,
            point(s) - derivative(s) * h / 3.,
            point(s),
        ]);
        knots.extend(std::iter::repeat_n(s, if i + 1 == count { 4 } else { 3 }));
    }
    Some(BSplineCurve::new(KnotVec::from(knots), controls).into())
}

#[cfg(test)]
mod numerical_tests {
    use super::*;
    #[test]
    fn oblique_creases_stay_within_the_fit_budget() {
        let place = |v: Vector3| {
            Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                .transform_vector(v)
        };
        let corner = Point3::new(12., -7., 30.);
        let d = place(Vector3::unit_z());
        let radii = [1., 0.5];
        for angle in [1_f64, 20., 60., 89., 91., 135., 179.] {
            let (y, x) = angle.to_radians().sin_cos();
            let edges = [Vector3::unit_x(), Vector3::new(x, y, 0.)].map(place);
            // Depth 0.6 passes the center of the smaller round, as below an overhanging wall.
            for depth in [0.2, 0.5, 0.6] {
                assert!(admits_crease(radii, depth, corner, edges, 0.001));
                let outward = edges.map(|edge| edge.cross(d));
                let steps = crease_steps(edges, outward);
                let curve = spline_crease(radii, depth, corner, steps, d, 0.001).unwrap();
                for i in 0..=4096 {
                    let p = curve.subs(i as f64 / 4096.);
                    for k in 0..2 {
                        let center = corner + d * radii[k];
                        let distance = (p - center).cross(edges[k]).magnitude();
                        assert!((distance - radii[k]).abs() < 1e-8, "{angle} {distance}");
                    }
                }
            }
        }
        // Almost parallel axes magnify the error of the measured frame without bound.
        let edges = [Vector3::unit_x(), Vector3::new(1., 1e-4, 0.).normalize()];
        assert!(!admits_crease(radii, 0.5, corner, edges, 0.001));
        let far = Point3::new(1e9, 0., 0.);
        let edges = [Vector3::unit_x(), Vector3::new(0.6, 0.8, 0.)];
        assert!(!admits_crease(radii, 0.5, far, edges, 0.001));
    }
    #[test]
    fn translated_seam_requires_roundoff_budget() {
        let c = seam(
            1.,
            0.5,
            Point3::new(1e9, 0., 0.),
            Vector3::unit_x(),
            Vector3::unit_y(),
            Vector3::unit_z(),
            0.001,
        );
        if let Some(c) = c {
            // 80-digit Decimal cylinder intersection at the exact binary64 t=25/53.
            let reference = 0.541_608_631_717_976_2_f64;
            let error = ((c.subs(25. / 53.).x - 1e9) - reference).abs();
            eprintln!("production spline knot error={error:e}; target=1e-8");
            assert!(error <= 1e-8);
        }
    }
    #[test]
    fn numerical_admission_controls() {
        let make = |x, v| {
            seam(
                1.,
                0.5,
                Point3::new(x, 0., 0.),
                Vector3::unit_x(),
                v,
                Vector3::unit_z(),
                0.001,
            )
        };
        // Same frame and radii: only the world arithmetic allowance changes.
        for x in [0., 10., 21_900.] {
            let c = make(x, Vector3::unit_y()).unwrap();
            for i in 0..=8192 {
                let t = i as f64 / 8192.;
                let depth = 0.5 * t * t;
                let expected = Point3::new(
                    1. - (depth * (2. - depth)).sqrt(),
                    0.5 - (depth * (1. - depth)).sqrt(),
                    depth,
                );
                assert!((c.subs(t) - Vector3::new(x, 0., 0.)).distance(expected) < 1e-8);
            }
            if let Curve::BSplineCurve(c) = c {
                for &t in c.knot_vec().iter() {
                    for t in [t, t.next_down().max(0.), t.next_up().min(1.)] {
                        let depth = 0.5 * t * t;
                        let expected = Point3::new(
                            1. - (depth * (2. - depth)).sqrt(),
                            0.5 - (depth * (1. - depth)).sqrt(),
                            depth,
                        );
                        assert!((c.subs(t) - Vector3::new(x, 0., 0.)).distance(expected) < 1e-8);
                    }
                }
            }
        }
        assert!(make(22_000., Vector3::unit_y()).is_none());
        assert!(make(1e9, Vector3::unit_y()).is_none());
        // Below the old 1e-6 orthogonality gate; only frame budget changes.
        assert!(make(0., Vector3::new(6e-10, 1., 0.).normalize()).is_some());
        assert!(make(0., Vector3::new(7e-10, 1., 0.).normalize()).is_none());
        assert!(make(0., Vector3::new(0., 1. + 4e-10, 0.)).is_none());
    }
}
