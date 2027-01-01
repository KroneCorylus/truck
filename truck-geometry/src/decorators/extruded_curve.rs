use super::*;
use algo::surface::SspVector;

impl<C, V: Copy> ExtrudedCurve<C, V> {
    /// Creates a linear extruded curve by extrusion.
    #[inline(always)]
    pub const fn by_extrusion(curve: C, vector: V) -> Self { Self { curve, vector } }

    /// Returns the curve before extruded.
    #[inline(always)]
    pub const fn entity_curve(&self) -> &C { &self.curve }
    /// Into the curve before revoluted.
    #[inline(always)]
    pub fn into_entity_curve(self) -> C { self.curve }

    /// Returns the vector of extruded curve.
    #[inline(always)]
    pub const fn extruding_vector(&self) -> V { self.vector }
}

impl<C> ParametricSurface for ExtrudedCurve<C, C::Vector>
where
    C: ParametricCurve,
    C::Point: EuclideanSpace<Scalar = f64, Diff = C::Vector>,
    C::Vector: VectorSpace<Scalar = f64>,
{
    type Point = C::Point;
    type Vector = C::Vector;
    #[inline(always)]
    fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Self::Vector {
        match (m, n) {
            (0, 0) => self.subs(u, v).to_vec(),
            (0, 1) => self.vector,
            (_, 0) => self.curve.der_n(m, u),
            _ => C::Vector::zero(),
        }
    }
    #[inline(always)]
    fn subs(&self, u: f64, v: f64) -> C::Point { self.curve.subs(u) + self.vector * v }
    #[inline(always)]
    fn is_resolved(&self, u: f64, _: f64) -> bool { self.curve.is_resolved(u) }
    #[inline(always)]
    fn try_subs(&self, u: f64, v: f64) -> Option<C::Point> {
        Some(self.curve.try_subs(u)? + self.vector * v)
    }
    #[inline(always)]
    fn ders(&self, max_order: usize, u: f64, v: f64) -> SurfaceDers<C::Vector> {
        self.try_ders(max_order, u, v)
            .expect("unresolved curve sample")
    }
    fn try_ders(&self, max_order: usize, u: f64, v: f64) -> Option<SurfaceDers<C::Vector>> {
        let mut ders = SurfaceDers::new(max_order);
        ders[0][0] = self.try_subs(u, v)?.to_vec();
        for m in 1..=max_order {
            ders[0][m] = self.der_mn(0, m, u, v);
            ders[m][0] = self.der_mn(m, 0, u, v);
        }
        Some(ders)
    }
    #[inline(always)]
    fn uder(&self, u: f64, _: f64) -> C::Vector { self.curve.der(u) }
    #[inline(always)]
    fn vder(&self, _: f64, _: f64) -> C::Vector { self.vector }
    #[inline(always)]
    fn uuder(&self, u: f64, _: f64) -> C::Vector { self.curve.der2(u) }
    #[inline(always)]
    fn uvder(&self, _: f64, _: f64) -> C::Vector { C::Vector::zero() }
    #[inline(always)]
    fn vvder(&self, _: f64, _: f64) -> C::Vector { C::Vector::zero() }
    #[inline(always)]
    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        (
            self.curve.parameter_range(),
            (Bound::Included(0.0), Bound::Included(1.0)),
        )
    }
    #[inline(always)]
    fn u_period(&self) -> Option<f64> { self.curve.period() }
}

impl<C: ParametricCurve3D> ParametricSurface3D for ExtrudedCurve<C, Vector3> {
    #[inline(always)]
    fn normal(&self, u: f64, _: f64) -> C::Vector {
        self.curve.der(u).cross(self.vector).normalize()
    }
}

impl<C, V> BoundedSurface for ExtrudedCurve<C, V>
where
    C: BoundedCurve,
    Self: ParametricSurface,
{
}

impl<C: ParameterDivision1D, V> ParameterDivision2D for ExtrudedCurve<C, V> {
    #[inline(always)]
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved curve sample")
    }
    #[inline(always)]
    fn try_parameter_division(
        &self,
        (urange, vrange): ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let (udiv, _) = self.curve.try_parameter_division(urange, tol)?;
        Some((udiv, vec![vrange.0, vrange.1]))
    }
}

impl<P, C> ExtrudedCurve<C, P::Diff>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + Tolerance,
    P::Diff: SspVector<Point = P>,
    C: ParametricCurve<Point = P, Vector = P::Diff> + BoundedCurve,
{
    fn search_hint(&self, point: P, range: ((f64, f64), (f64, f64))) -> (f64, f64) {
        let mut hint = algo::surface::presearch_linear(
            self,
            point,
            range,
            PRESEARCH_DIVISION,
            algo::surface::LinearAxis::V,
        );
        let ((a, b), (c, d)) = range;
        if (hint.0 != a && hint.0 != b)
            || ![a, b, c, d].iter().all(|x| x.is_finite())
            || !(self.curve.try_subs(a).zip(self.curve.try_subs(b)))
                .is_some_and(|(front, back)| front.near2(&back))
        {
            return hint;
        }
        // Coincident endpoints can have different tangents. Compare one local
        // tangent projection on each branch before Newton chooses either sheet.
        let mut distance = self.subs(hint.0, hint.1).distance2(point);
        let vv = self.vector.magnitude2();
        for (u, next) in [
            (a, a + (b - a) / PRESEARCH_DIVISION as f64),
            (b, b - (b - a) / PRESEARCH_DIVISION as f64),
        ] {
            let tangent = self.curve.der(u);
            let uv = tangent.dot(self.vector);
            let det = tangent.magnitude2() * vv - uv * uv;
            if !det.is_finite() || det <= 0. {
                continue;
            }
            let delta = point - self.curve.subs(u);
            let du = (delta.dot(tangent) * vv - delta.dot(self.vector) * uv) / det;
            let u = (u + du).clamp(u.min(next), u.max(next));
            let Some(start) = self.curve.try_subs(u) else {
                continue;
            };
            let v = ((point - start).dot(self.vector) / vv).clamp(c.min(d), c.max(d));
            let candidate_distance = (start + self.vector * v).distance2(point);
            if candidate_distance < distance {
                distance = candidate_distance;
                hint = (u, v);
            }
        }
        hint
    }
}

impl<P, C> SearchParameter<D2> for ExtrudedCurve<C, P::Diff>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + Tolerance,
    P::Diff: SspVector<Point = P>,
    C: ParametricCurve<Point = P, Vector = P::Diff> + BoundedCurve,
{
    type Point = P;
    #[inline(always)]
    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: P,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let hint = match hint.into() {
            SPHint2D::Parameter(x, y) => (x, y),
            SPHint2D::Range(range0, range1) => self.search_hint(point, (range0, range1)),
            SPHint2D::None => self.search_hint(point, self.range_tuple()),
        };
        algo::surface::search_parameter(self, point, hint, trials)
    }
}

impl<C: ParametricCurve3D + BoundedCurve> SearchNearestParameter<D2> for ExtrudedCurve<C, Vector3> {
    type Point = Point3;
    #[inline(always)]
    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let hint = match hint.into() {
            SPHint2D::Parameter(x, y) => (x, y),
            SPHint2D::Range(range0, range1) => self.search_hint(point, (range0, range1)),
            SPHint2D::None => self.search_hint(point, self.range_tuple()),
        };
        algo::surface::search_nearest_parameter(self, point, hint, trials)
    }
}

impl<C: Invertible> Invertible for ExtrudedCurve<C, Vector3> {
    #[inline(always)]
    fn invert(&mut self) { self.curve.invert() }
    #[inline(always)]
    fn inverse(&self) -> Self {
        Self {
            curve: self.curve.inverse(),
            vector: self.vector,
        }
    }
}

impl<C: Transformed<Matrix4>> Transformed<Matrix4> for ExtrudedCurve<C, Vector3> {
    fn transform_by(&mut self, trans: Matrix4) {
        self.curve.transform_by(trans);
        self.vector = trans.transform_vector(self.vector);
    }
    fn transformed(&self, trans: Matrix4) -> Self {
        Self {
            curve: self.curve.transformed(trans),
            vector: trans.transform_vector(self.vector),
        }
    }
}

impl From<ExtrudedCurve<Line<Point3>, Vector3>> for Plane {
    fn from(
        ExtrudedCurve {
            curve: Line(o, p),
            vector,
        }: ExtrudedCurve<Line<Point3>, Vector3>,
    ) -> Self {
        Self::new(o, p, o + vector)
    }
}

impl ToSameGeometry<Plane> for ExtrudedCurve<Line<Point3>, Vector3> {
    fn to_same_geometry(&self) -> Plane { (*self).into() }
}

#[test]
fn extrude_line() {
    let p = Point3::new(1.0, 2.0, 3.0);
    let q = Point3::new(2.0, 3.0, 4.0);
    let v = Vector3::new(-1.0, 1.0, -4.0);
    let line = Line(p, q);
    let extruded = ExtrudedCurve::by_extrusion(line, v);
    let plane = Plane::new(p, q, p + v);
    assert_near!(extruded.subs(0.3, 0.6), plane.subs(0.3, 0.6));
}
