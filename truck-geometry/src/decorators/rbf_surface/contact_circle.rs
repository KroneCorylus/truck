use super::*;

/// trait for attach rolling fillet
pub(super) trait FilletableSurface:
    ParametricSurface3D + SearchParameter<D2, Point = Point3> {
}
impl<S: ParametricSurface3D + SearchParameter<D2, Point = Point3>> FilletableSurface for S {}

impl ContactCircle {
    /// center of the fillet circle
    #[inline]
    pub const fn center(self) -> Point3 { self.center }
    /// axis of the fillet circle
    #[inline]
    pub const fn axis(self) -> Vector3 { self.axis }
    /// angle of the fillet circle-arc
    #[inline]
    pub const fn angle(self) -> Rad<f64> { self.angle }
    /// parameter of the edge curve
    #[inline]
    pub const fn curve_parameter(self) -> f64 { self.t }
    /// contact point of the rolling ball and `surface0`.
    #[inline]
    pub const fn contact_point0(self) -> ContactPoint { self.contact_point0 }
    /// contact point of the fillet circle and `surface1`.
    #[inline]
    pub const fn contact_point1(self) -> ContactPoint { self.contact_point1 }

    pub(super) fn try_new(
        point_on_curve: (Point3, Vector3),
        t: f64,
        surface0: &impl FilletableSurface,
        surface1: &impl FilletableSurface,
        radius: f64,
        hints: [Option<(f64, f64)>; 2],
    ) -> Option<Self> {
        let (p, der) = point_on_curve;
        if !t.is_finite()
            || !radius.is_finite()
            || (0..3).any(|i| !p[i].is_finite() || !der[i].is_finite())
        {
            return None;
        }
        let (u0, v0) = surface0.search_parameter(p, hints[0], 100)?;
        let (u1, v1) = surface1.search_parameter(p, hints[1], 100)?;
        let (n0, n1) = (surface0.normal(u0, v0), surface1.normal(u1, v1));
        let sign = -f64::signum(n0.cross(n1).dot(der));
        Self::try_from_contacts(
            point_on_curve,
            t,
            surface0,
            surface1,
            sign * radius,
            [(u0, v0).into(), (u1, v1).into()],
        )
    }

    /// Solves a rolling-ball section from parameter guesses on its two supports.
    /// The center lies in the plane through `guide.0` with normal `guide.1`.
    /// `signed_radius` selects the normal side of both supports. Unlike edge-based
    /// initialization, the guide point need not lie on either support surface.
    pub fn try_from_contacts(
        guide: (Point3, Vector3),
        t: f64,
        surface0: &impl ParametricSurface3D,
        surface1: &impl ParametricSurface3D,
        signed_radius: f64,
        parameters: [Point2; 2],
    ) -> Option<Self> {
        let (p, der) = guide;
        if !t.is_finite()
            || !signed_radius.is_finite()
            || signed_radius == 0.0
            || (0..3).any(|i| !p[i].is_finite() || !der[i].is_finite())
            || parameters
                .iter()
                .any(|p| !p.x.is_finite() || !p.y.is_finite())
        {
            return None;
        }
        let (mut u0, mut v0) = parameters[0].into();
        let (mut u1, mut v1) = parameters[1].into();
        let (mut p0, mut p1) = (surface0.try_subs(u0, v0)?, surface1.try_subs(u1, v1)?);
        let mut center = None;
        for _ in 0..100 {
            let (n0, n1) = (surface0.normal(u0, v0), surface1.normal(u1, v1));
            let (c, q0, q1) = contact_points((p, der), (p0, n0), (p1, n1), signed_radius)?;
            if p0.near2(&q0) && p1.near2(&q1) {
                center = Some(c);
                break;
            }
            (p0, (u0, v0)) = next_point(surface0, (u0, v0), (p0, q0), signed_radius)?;
            (p1, (u1, v1)) = next_point(surface1, (u1, v1), (p1, q1), signed_radius)?;
        }
        let center = center?;
        let (vec0, vec1) = (p0 - center, p1 - center);
        let axis = vec0.cross(vec1).normalize();
        let angle = vec0.angle(vec1);
        if (0..3).any(|i| !axis[i].is_finite()) || !angle.0.is_finite() {
            return None;
        }
        Some(Self {
            center,
            axis,
            angle,
            t,
            contact_point0: (p0, (u0, v0).into()).into(),
            contact_point1: (p1, (u1, v1).into()).into(),
        })
    }
}

impl ParametricCurve for ContactCircle {
    type Point = Point3;
    type Vector = Vector3;
    fn der_n(&self, n: usize, t: f64) -> Self::Vector {
        let radius = self.contact_point0.point - self.center;
        let angle = Rad(PI / 2.0) * n as f64 + self.angle * t;
        let rot = Matrix3::from_axis_angle(self.axis, angle);
        let c = self.center.to_vec() * if n == 0 { 1.0 } else { 0.0 };
        c + rot * radius * self.angle.0.powi(n as i32)
    }
    fn subs(&self, t: f64) -> Self::Point { Point3::from_vec(self.der_n(0, t)) }
    fn der(&self, t: f64) -> Self::Vector { self.der_n(1, t) }
    fn der2(&self, t: f64) -> Self::Vector { self.der_n(2, t) }
    fn parameter_range(&self) -> ParameterRange {
        use std::ops::Bound;
        (Bound::Included(0.0), Bound::Included(1.0))
    }
}

impl ToSameGeometry<NurbsCurve<Vector4>> for ContactCircle {
    fn to_same_geometry(&self) -> NurbsCurve<Vector4> {
        let (sin2, cos2) = (self.angle / 2.0).sin_cos();
        let x_axis = self.contact_point0.point - self.center;
        let z_axis = self.axis;
        let y_axis = z_axis.cross(x_axis);
        let mat = Matrix4::from_cols(
            x_axis.extend(0.0),
            y_axis.extend(0.0),
            z_axis.extend(0.0),
            self.center.to_homogeneous(),
        );
        NurbsCurve::new(BSplineCurve::new_unchecked(
            KnotVec::bezier_knot(2),
            vec![
                mat * Vector4::new(1.0, 0.0, 0.0, 1.0),
                mat * Vector4::new(cos2, sin2, 0.0, cos2),
                mat * Vector4::new(self.angle.cos(), self.angle.sin(), 0.0, 1.0),
            ],
        ))
    }
}

/// contact point on planes and sphere with radius `radius`.
/// Returns `(center, contact_point0, contact_point1)`.
fn contact_points(
    // point and derivation
    point_on_curve: (Point3, Vector3),
    // origin and normal
    plane0: (Point3, Vector3),
    // origin and normal
    plane1: (Point3, Vector3),
    signed_radius: f64,
) -> Option<(Point3, Point3, Point3)> {
    let ((p, der), (p0, n0), (p1, n1)) = (point_on_curve, plane0, plane1);
    let mat = Matrix3::from_cols(der, n0, n1).transpose();
    let vec = Vector3::new(
        der.dot(p.to_vec()),
        n0.dot(p0.to_vec()) + signed_radius,
        n1.dot(p1.to_vec()) + signed_radius,
    );
    let center = Point3::from_vec(mat.invert()? * vec);
    let q0 = center - signed_radius * n0;
    let q1 = center - signed_radius * n1;
    [center, q0, q1]
        .iter()
        .all(|p| (0..3).all(|i| p[i].is_finite()))
        .then_some((center, q0, q1))
}

fn next_point(
    surface: &impl ParametricSurface3D,
    (u, v): (f64, f64),
    (p, q): (Point3, Point3),
    signed_radius: f64,
) -> Option<(Point3, (f64, f64))> {
    let ders = surface.ders(1, u, v);
    let (uder, vder) = (ders[1][0], ders[0][1]);
    let n = uder.cross(vder);
    let n_uder = signed_radius * surface.normal_uder(u, v);
    let n_vder = signed_radius * surface.normal_vder(u, v);
    let mat = Matrix3::from_cols(uder + n_uder, vder + n_vder, n);
    let vec = q - p;
    let del = mat.invert()? * vec;
    // A singular offset surface can yield an invalid step even when inversion succeeds.
    if !del.x.is_finite() || !del.y.is_finite() || !del.z.so_small() {
        return None;
    }
    let (u, v) = (u + del.x, v + del.y);
    if !u.is_finite() || !v.is_finite() {
        return None;
    }
    let point = surface.try_subs(u, v)?;
    (0..3)
        .all(|i| point[i].is_finite())
        .then_some((point, (u, v)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_continuation_preserves_valid_surface_extensions_at_a_seam() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let cylinder = NurbsSurface::new(BSplineSurface::new(
            (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
            vec![
                vec![Vector4::new(1., 0., 0., 1.), Vector4::new(1., 0., 1., 1.)],
                vec![Vector4::new(w, w, 0., w), Vector4::new(w, w, w, w)],
                vec![Vector4::new(0., 1., 0., 1.), Vector4::new(0., 1., 1., 1.)],
            ],
        ));
        let plane = Plane::new(
            Point3::origin(),
            Point3::new(0., 1., 0.),
            Point3::new(1., 0., 0.),
        );
        let solve = |y| {
            ContactCircle::try_from_contacts(
                (Point3::new(1., y, 0.), Vector3::unit_y()),
                0.,
                &plane,
                &cylinder,
                -0.2,
                [Point2::new(0., 0.8), Point2::new(0.1, 0.2)],
            )
        };
        let circle = solve(0.).expect("the contact is on the u=0 boundary");
        assert!(circle.center().distance(Point3::new(0.8, 0., 0.2)) < 1e-12);
        assert!(
            circle
                .contact_point0()
                .point
                .distance(Point3::new(0.8, 0., 0.))
                < 1e-12
        );
        assert!(
            circle
                .contact_point1()
                .point
                .distance(Point3::new(1., 0., 0.2))
                < 1e-12
        );
        let continued = solve(-0.2).expect("parameter bounds do not trim the support");
        let x = (0.8_f64.powi(2) - 0.2_f64.powi(2)).sqrt();
        assert!(continued.center().distance(Point3::new(x, -0.2, 0.2)) < 1e-12);
        assert!(
            continued
                .contact_point0()
                .point
                .distance(Point3::new(x, -0.2, 0.))
                < 1e-12
        );
        assert!(
            continued
                .contact_point1()
                .point
                .distance(Point3::new(x / 0.8, -0.25, 0.2))
                < 1e-12
        );
        assert!(
            solve(-1.).is_none(),
            "the guide misses the inward-offset cylinder"
        );
    }

    #[test]
    fn contact_circle_at_spherical_pole_uses_a_regular_contact_chart() {
        let radius = 3_f64;
        for round in [0.2_f64, -0.2] {
            let curve = Processor::with_transform(
                TrimmedCurve::new(UnitCircle::<Point3>::new(), (PI / 6., PI)),
                Matrix4::from_cols(
                    Vector4::new(0., 0., radius, 0.),
                    Vector4::new(-radius, 0., 0., 0.),
                    Vector4::new(0., -radius, 0., 0.),
                    Vector4::unit_w(),
                ),
            );
            let plane = Plane::new(
                Point3::origin(),
                Point3::new(1., 0., 0.),
                Point3::new(0., 0., 1.),
            );
            let sphere = Sphere::new(Point3::origin(), radius);
            let forward = RbfSurface::new(curve, plane, sphere, round);
            let reverse = curve.inverse();
            let pole = reverse.range_tuple().0;
            let backward = RbfSurface::new(reverse, sphere, plane, round);
            let rho = (radius * radius - 2. * radius * round).sqrt();
            let center = Point3::new(0., round, -rho);
            let contacts = [
                Point3::new(0., 0., -rho),
                Point3::from_vec(center.to_vec() * radius / (radius - round)),
            ];
            for (reversed, cc) in [
                (false, forward.contact_circle(PI)),
                (true, backward.contact_circle(pole)),
            ] {
                let cc =
                    cc.expect("the contacts leave the singular guide station on regular supports");
                assert!(cc.center().distance(center) < 1e-10);
                let mut actual = [cc.contact_point0().point, cc.contact_point1().point];
                if reversed {
                    actual.swap(0, 1);
                }
                for (actual, expected) in actual.into_iter().zip(contacts) {
                    assert!(actual.distance(expected) < 1e-10);
                }
                for i in 0..=16 {
                    assert!((cc.subs(i as f64 / 16.).distance(center) - round.abs()).abs() < 1e-10);
                }
            }
        }
    }

    #[test]
    fn singular_contact_planes_return_none() {
        let line = Line(Point3::origin(), Point3::new(1.0, 0.0, 0.0));
        let fillet = RbfSurface::new(line, Plane::xy(), Plane::xy(), 0.2);
        assert!(fillet.contact_circle(0.5).is_none());
    }

    #[test]
    fn invalid_contact_circles_return_none() {
        let line = Line(Point3::origin(), Point3::new(1.0, 0.0, 0.0));
        for radius in [0.0, f64::NAN, f64::INFINITY] {
            let fillet = RbfSurface::new(line, Plane::xy(), Plane::zx(), radius);
            assert!(fillet.contact_circle(0.5).is_none());
        }
    }
}
