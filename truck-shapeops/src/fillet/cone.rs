//! Equal-radius chain from the inner rim across a radial end to the outer cone.
use super::cone_section as section;
use section::{Section, Trace, Trim};
use truck_modeling::*;

pub(super) fn build(shell: &Shell, ids: &[EdgeID], r: f64, tol: f64) -> Option<Shell> {
    if shell.len() != 5
        || ids.len() != 3
        || shell.iter().any(|f| f.absolute_boundaries().len() != 1)
    {
        return None;
    }
    let mut planes = Vec::new();
    let mut cones = Vec::new();
    for (index, face) in shell.iter().enumerate() {
        match face.oriented_surface().elementary()? {
            (Elementary::Plane(mut plane), forward) => {
                if !forward {
                    plane.invert();
                }
                let marked = face.edge_iter().filter(|e| ids.contains(&e.id())).count();
                planes.push((index, plane, marked));
            }
            (
                Elementary::Cone {
                    apex,
                    axis,
                    half_angle,
                },
                outer,
            ) => cones.push((index, apex, axis, half_angle.0.tan(), outer)),
            _ => return None,
        }
    }
    cones.sort_by_key(|c| c.4);
    let [(inner, apex, axis, n, false), (outer, tip, down, m, true)] = *cones.as_slice() else {
        return None;
    };
    let &(far_end, far_plane, _) = planes.iter().find(|p| p.2 == 0)?;
    let &(base, bottom, _) = planes.iter().find(|p| {
        p.2 == 2
            && shell[p.0]
                .edge_iter()
                .any(|e| ids.contains(&e.id()) && matches!(e.curve(), Curve::Conic(_)))
    })?;
    let &(start, near, _) = planes.iter().find(|p| p.0 != base && p.2 == 2)?;
    let z = -bottom.normal();
    let y = -near.normal();
    let origin = apex + z * (bottom.origin() - apex).dot(z);
    let a = (origin - apex).dot(z) * n;
    let b = (tip - origin).dot(z) * m;
    // Shared contacts must also satisfy the kernel's absolute edge tolerance.
    let eps = (tol * 1e-4).min(TOLERANCE * 0.05).min(r * 1e-7);
    if ![a, b, m, n].iter().all(|x| x.is_finite())
        || !(b > a && a > 0. && m > 0. && n > 0. && eps > 0.)
        || (axis - z).magnitude() > 1e-10
        || (down + z).magnitude() > 1e-10
        || (tip - origin).cross(z).magnitude() > eps
        || z.dot(y).abs() > 1e-10
        || (origin - near.origin()).dot(y).abs() > eps
        || (origin - far_plane.origin()).dot(far_plane.normal()).abs() > eps
    {
        return None;
    }
    let rim = shell[base]
        .edge_iter()
        .find(|e| ids.contains(&e.id()) && matches!(e.curve(), Curve::Conic(_)))?;
    let (u, v) = if shell[start].vertex_iter().any(|v| &v == rim.front()) {
        (rim.front(), rim.back())
    } else {
        (rim.back(), rim.front())
    };
    let x = (u.point() - origin).normalize();
    let other = (v.point() - origin).normalize();
    let far = Vector3::new(other.dot(x), other.dot(y), 0.);
    let theta = far.y.atan2(far.x);
    if x.dot(y).abs() > 1e-10
        || x.dot(z).abs() > 1e-10
        || other.dot(z).abs() > 1e-10
        || !(theta > 0. && theta < std::f64::consts::PI)
        || (far_plane.normal() - (y * far.x - x * far.y)).magnitude() > 1e-10
    {
        return None;
    }
    let input = Section {
        origin,
        axes: [x, y, z],
        a,
        b,
        n,
        m,
        r,
    };
    let sources = [base, start, far_end, inner, outer];
    let mirrored = x.cross(y).dot(z) < 0.;
    let supports = sources.map(|i| shell[i].oriented_surface());
    input.check_profile(shell, sources, ids, far, mirrored, eps)?;
    // The end blend stays at positive x, below y=2r. Keep it away from
    // the far end, and outside the rim blend throughout their common height.
    let h = input.height();
    let contact = r * (1. + n / n.hypot(1.));
    if h <= 2. * r
        || a + n * h - r * m.hypot(1.) <= 2. * r
        || input.scalars(contact)?.0[0] <= input.ring() + TOLERANCE
        || theta <= (2. * r).atan2(input.scalars(h)?.0[0])
    {
        return None;
    }
    let (candidate, ()) = section::construct(
        &input,
        &supports,
        far,
        |phi, kind| input.trim(phi, kind, eps),
        |end, top| Some((input.fit_canal(end, top, eps)?, ())),
        |_, range, f, front, back| input.fit_trace(range, f, front, back, eps),
    )?;
    if candidate
        .edge_iter()
        .any(|edge| edge.front().point().near(&edge.back().point()))
    {
        return None;
    }
    // Match the source slots used for face history before appending the rounds.
    let mut result = Shell::new();
    for i in 0..5 {
        let slot = sources.iter().position(|&j| j == i)?;
        result.push(candidate[[0, 7, 5, 6, 4][slot]].clone());
    }
    result.extend([1, 2, 3].map(|i| candidate[i].clone()));
    Some(result)
}

impl Section {
    fn check_profile(
        &self,
        shell: &Shell,
        faces: [usize; 5],
        ids: &[EdgeID],
        far: Vector3,
        mirrored: bool,
        eps: f64,
    ) -> Option<()> {
        let h = self.height();
        let ridge = self.a + self.n * h;
        let points = [Vector3::unit_x(), far].map(|d| {
            [d * self.a, d * self.b, d * ridge + Vector3::unit_z() * h]
                .map(|p| self.point(Point3::from_vec(p)))
        });
        let loops: [&[usize]; 5] = [
            &[0, 3, 4, 1],
            &[0, 1, 2],
            &[3, 5, 4],
            &[0, 2, 5, 3],
            &[1, 4, 5, 2],
        ];
        let label = |v: &Vertex| {
            points
                .iter()
                .flatten()
                .position(|p| p.distance(v.point()) <= eps)
        };
        for (index, expected) in faces.into_iter().zip(loops) {
            let mut wire = shell[index].boundaries().remove(0);
            if mirrored {
                wire.invert();
            }
            if wire.len() != expected.len() {
                return None;
            }
            let first = label(wire.front_vertex()?)?;
            let offset = expected.iter().position(|&i| i == first)?;
            for (j, edge) in wire.iter().enumerate() {
                let a = label(edge.front())?;
                let b = label(edge.back())?;
                if expected[(offset + j) % expected.len()] != a
                    || expected[(offset + j + 1) % expected.len()] != b
                    || ids.contains(&edge.id())
                        != matches!((a.min(b), a.max(b)), (0, 3) | (0, 1) | (1, 2))
                {
                    return None;
                }
                let curve = edge.oriented_curve();
                let (lo, hi) = curve.range_tuple();
                if !(lo.is_finite()
                    && hi.is_finite()
                    && lo < hi
                    && curve.subs(lo).distance(edge.front().point()) <= eps
                    && curve.subs(hi).distance(edge.back().point()) <= eps)
                {
                    return None;
                }
                if a % 3 == b % 3 {
                    let angle = far.y.atan2(far.x);
                    if !matches!(curve, Curve::Conic(_)) || (hi - lo - angle).abs() > 1e-10 {
                        return None;
                    }
                    let rho = [self.a, self.b, ridge][a % 3];
                    for fraction in [0.25, 0.5, 0.75] {
                        let phi = angle * if a < 3 { fraction } else { 1. - fraction };
                        let p = self.point(Point3::new(
                            rho * phi.cos(),
                            rho * phi.sin(),
                            if a % 3 == 2 { h } else { 0. },
                        ));
                        let error = curve.subs(lo + (hi - lo) * fraction).distance(p);
                        if !error.is_finite() || error > eps {
                            return None;
                        }
                    }
                } else if !matches!(curve, Curve::Line(_)) {
                    return None;
                }
            }
        }
        Some(())
    }

    // Each trim is a monotone crossing in centre height. Bracket the original
    // unsquared contact equation, then differentiate it for the spline tangent.
    fn trim(&self, phi: f64, kind: Trim, eps: f64) -> Option<(Point3, Vector3)> {
        let residual = |t| {
            let (p, _, _) = self.canal(t, phi)?;
            Some(match kind {
                Trim::Ci => self.a + self.n * p.z - p.x.hypot(p.y),
                Trim::Bc => p.z - self.r * (1. - phi.sin()),
                Trim::Dc => p.z,
            })
        };
        let (mut lo, mut hi) = match kind {
            Trim::Ci => (0., self.height()),
            _ => (-self.r, self.r),
        };
        if !(residual(lo)? <= 0. && residual(hi)? >= 0.) {
            return None;
        }
        for _ in 0..56 {
            let mid = lo + (hi - lo) / 2.;
            if mid == lo || mid == hi {
                break;
            }
            if residual(mid)? < 0. {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t = lo + (hi - lo) / 2.;
        if residual(t)?.abs() > eps {
            return None;
        }
        self.trim_at(t, phi, kind)
    }

    fn fit_trace(
        &self,
        range: (f64, f64),
        f: &Trace<'_>,
        front: &Vertex,
        back: &Vertex,
        eps: f64,
    ) -> Option<Edge> {
        let curve = refine(
            &[range.0, range.1],
            |ts| {
                let mut controls = section::trace_controls(self, ts, f)?;
                if controls[0].distance(front.point()) > eps
                    || controls.last()?.distance(back.point()) > eps
                {
                    return None;
                }
                controls[0] = front.point();
                *controls.last_mut()? = back.point();
                Some(BSplineCurve::new(section::knots(ts), controls))
            },
            |curve, t| {
                let (p, d) = f(t)?;
                Some(
                    curve.subs(t).distance(self.point(p)) <= eps
                        && (curve.der(t) - self.vector(d)).magnitude() <= d.magnitude() * 1e-6,
                )
            },
        )?;
        Edge::try_new(front, back, curve.into()).ok()
    }

    fn fit_canal(&self, end: f64, top: f64, eps: f64) -> Option<Surface> {
        // Keep both ends of the contact pcurve on interpolated sections.
        let s = (end / 2.).tan();
        refine(
            &[-self.r, self.r, top, self.height()],
            |ts| {
                Some(section::canal_patch(
                    ts,
                    s,
                    section::canal_controls(self, ts, s)?,
                ))
            },
            |surface, t| {
                for v in [0., s * 0.5, s] {
                    let (p, d, e) = self.canal(t, 2. * v.atan())?;
                    let normal = self.vector(d).cross(self.vector(e)).normalize();
                    if !(surface.subs(t, v).distance(self.point(p)) <= eps
                        && surface.normal(t, v).dot(normal) > 1. - 1e-12)
                    {
                        return Some(false);
                    }
                }
                Some(true)
            },
        )
    }
}

fn refine<T>(
    breaks: &[f64],
    fit: impl Fn(&[f64]) -> Option<T>,
    check: impl Fn(&T, f64) -> Option<bool>,
) -> Option<T> {
    if breaks.iter().any(|t| !t.is_finite()) || breaks.windows(2).any(|p| p[0] >= p[1]) {
        return None;
    }
    for power in 0..=9 {
        let n = 1 << power;
        let mut ts = Vec::new();
        for p in breaks.windows(2) {
            ts.extend((0..n).map(|i| p[0] + (p[1] - p[0]) * i as f64 / n as f64));
        }
        ts.push(*breaks.last()?);
        if ts.windows(2).any(|pair| pair[0] >= pair[1]) {
            return None;
        }
        let patch = fit(&ts)?;
        let mut valid = true;
        for span in ts.windows(2) {
            for k in [0.25, 0.5, 0.75] {
                if !check(&patch, span[0] + (span[1] - span[0]) * k)? {
                    valid = false;
                    break;
                }
            }
            if !valid {
                break;
            }
        }
        if valid {
            return Some(patch);
        }
    }
    None
}
