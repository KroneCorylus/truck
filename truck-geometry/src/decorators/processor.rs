use super::*;
use algo::surface::SsnpVector;

impl<E, T: One> Processor<E, T> {
    /// Creates new processor
    #[inline(always)]
    pub fn new(entity: E) -> Self {
        Self {
            entity,
            transform: T::one(),
            orientation: true,
            parameter_shift: 0.0,
        }
    }

    /// Creates new transformed processor
    #[inline(always)]
    pub const fn with_transform(entity: E, transform: T) -> Self {
        Self {
            entity,
            transform,
            orientation: true,
            parameter_shift: 0.0,
        }
    }

    /// Returns the reference of entity
    #[inline(always)]
    pub const fn entity(&self) -> &E { &self.entity }

    /// Returns the reference of transform
    #[inline(always)]
    pub const fn transform(&self) -> &T { &self.transform }

    /// Returns the orientation of surface
    #[inline(always)]
    pub const fn orientation(&self) -> bool { self.orientation }

    #[inline(always)]
    fn sign(&self) -> f64 {
        match self.orientation {
            true => 1.0,
            false => -1.0,
        }
    }

    /// apply the function to the entity geometry
    #[inline(always)]
    pub fn map<G, F: FnOnce(E) -> G>(self, f: F) -> Processor<G, T> {
        Processor {
            entity: f(self.entity),
            transform: self.transform,
            orientation: self.orientation,
            parameter_shift: self.parameter_shift,
        }
    }

    /// apply the function to the entity geometry
    #[inline(always)]
    pub fn map_ref<G, F: FnOnce(&E) -> G>(&self, f: F) -> Processor<G, T>
    where T: Copy {
        Processor {
            entity: f(&self.entity),
            transform: self.transform,
            orientation: self.orientation,
            parameter_shift: self.parameter_shift,
        }
    }

    /// apply the transform and inverse
    pub fn contract(self) -> E
    where E: Transformed<T> + Invertible {
        let mut res = self.entity;
        res.transform_by(self.transform);
        if !self.orientation {
            res.invert();
        }
        res
    }
}

impl<E: Clone, T: Clone> Invertible for Processor<E, T> {
    #[inline(always)]
    fn invert(&mut self) { self.orientation = !self.orientation; }
    #[inline(always)]
    fn inverse(&self) -> Self {
        Processor {
            entity: self.entity.clone(),
            transform: self.transform.clone(),
            orientation: !self.orientation,
            parameter_shift: self.parameter_shift,
        }
    }
}

impl<C: BoundedCurve, T> Processor<C, T> {
    #[inline(always)]
    fn get_curve_parameter(&self, t: f64) -> f64 {
        let (t0, t1) = self.entity.range_tuple();
        match self.orientation {
            true => t - self.parameter_shift,
            false => t0 + t1 + self.parameter_shift - t,
        }
    }
    fn curve_parameter(&self, t: f64) -> f64 {
        match self.orientation {
            true => t + self.parameter_shift,
            false => self.get_curve_parameter(t),
        }
    }

    fn curve_entity_hint(&self, hint: SPHint1D) -> SPHint1D {
        match hint {
            SPHint1D::Parameter(t) => SPHint1D::Parameter(self.get_curve_parameter(t)),
            SPHint1D::Range(a, b) => {
                let (a, b) = (self.get_curve_parameter(a), self.get_curve_parameter(b));
                SPHint1D::Range(a.min(b), a.max(b))
            }
            SPHint1D::None => SPHint1D::None,
        }
    }
}

impl<C, T> ParametricCurve for Processor<C, T>
where
    C: BoundedCurve,
    C::Point: EuclideanSpace<Diff = C::Vector>,
    C::Vector: VectorSpace<Scalar = f64>,
    T: Transform<C::Point> + Clone,
{
    type Point = C::Point;
    type Vector = C::Vector;
    #[inline(always)]
    fn der_n(&self, n: usize, t: f64) -> Self::Vector {
        if n == 0 {
            self.subs(t).to_vec()
        } else {
            let t = self.get_curve_parameter(t);
            let sign = if n.is_multiple_of(2) {
                1.0
            } else {
                self.sign()
            };
            self.transform.transform_vector(self.entity.der_n(n, t)) * sign
        }
    }
    #[inline(always)]
    fn subs(&self, t: f64) -> C::Point {
        let t = self.get_curve_parameter(t);
        self.transform.transform_point(self.entity.subs(t))
    }
    #[inline(always)]
    fn is_resolved(&self, t: f64) -> bool { self.entity.is_resolved(self.get_curve_parameter(t)) }
    #[inline(always)]
    fn try_subs(&self, t: f64) -> Option<C::Point> {
        let point = self.entity.try_subs(self.get_curve_parameter(t))?;
        Some(self.transform.transform_point(point))
    }
    #[inline(always)]
    fn der(&self, t: f64) -> Self::Vector {
        let t = self.get_curve_parameter(t);
        self.transform.transform_vector(self.entity.der(t)) * self.sign()
    }
    #[inline(always)]
    fn der2(&self, t: f64) -> Self::Vector {
        let t = self.get_curve_parameter(t);
        self.transform.transform_vector(self.entity.der2(t))
    }
    #[inline(always)]
    fn parameter_range(&self) -> ParameterRange {
        let shift = |bound: Bound<f64>| bound.map(|t| t + self.parameter_shift);
        let (a, b) = self.entity.parameter_range();
        (shift(a), shift(b))
    }
    #[inline(always)]
    fn period(&self) -> Option<f64> { self.entity.period() }
}

impl<C, T> BoundedCurve for Processor<C, T>
where
    C: BoundedCurve,
    C::Point: EuclideanSpace<Diff = C::Vector>,
    C::Vector: VectorSpace<Scalar = f64>,
    T: Transform<C::Point> + Clone,
{
}

impl<C, T> Cut for Processor<C, T>
where
    C: BoundedCurve + Cut,
    C::Point: EuclideanSpace<Diff = C::Vector>,
    C::Vector: VectorSpace<Scalar = f64>,
    T: Transform<C::Point> + Clone,
{
    fn cut(&mut self, t: f64) -> Self {
        let (start, _) = self.range_tuple();
        let entity_t = self.get_curve_parameter(t);
        let mut entity = self.entity.cut(entity_t);
        let mut parameter_shift = self.parameter_shift;
        if !self.orientation {
            std::mem::swap(&mut entity, &mut self.entity);
            self.parameter_shift = start - self.entity.range_tuple().0;
            parameter_shift = t - entity.range_tuple().0;
        }
        Self {
            entity,
            transform: self.transform.clone(),
            orientation: self.orientation,
            parameter_shift,
        }
    }
}

impl<S, T> ParametricSurface for Processor<S, T>
where
    S: ParametricSurface,
    S::Point: EuclideanSpace<Scalar = f64, Diff = S::Vector>,
    T: Transform<S::Point> + SquareMatrix<Scalar = f64> + Clone,
{
    type Point = S::Point;
    type Vector = S::Vector;
    fn ders(&self, max_order: usize, u: f64, v: f64) -> SurfaceDers<Self::Vector> {
        self.try_ders(max_order, u, v)
            .expect("unresolved surface sample")
    }
    fn try_ders(&self, max_order: usize, u: f64, v: f64) -> Option<SurfaceDers<Self::Vector>> {
        let mut result = SurfaceDers::new(max_order);
        result[0][0] = self.try_subs(u, v)?.to_vec();
        let (u, v) = if self.orientation { (u, v) } else { (v, u) };
        // Keep each derivative's original evaluation order: lower-order evaluators
        // can use different floating-point arithmetic from a higher-order batch.
        for order in 1..=max_order {
            let derivatives = self.entity.ders(order, u, v);
            for m in 0..=order {
                let n = order - m;
                let value = if self.orientation {
                    derivatives[m][n]
                } else {
                    derivatives[n][m]
                };
                result[m][n] = self.transform.transform_vector(value);
            }
        }
        Some(result)
    }
    #[inline(always)]
    fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Self::Vector {
        if (m, n) == (0, 0) {
            self.subs(u, v).to_vec()
        } else {
            match self.orientation {
                true => self
                    .transform
                    .transform_vector(self.entity.der_mn(m, n, u, v)),
                false => self
                    .transform
                    .transform_vector(self.entity.der_mn(n, m, v, u)),
            }
        }
    }
    #[inline(always)]
    fn subs(&self, u: f64, v: f64) -> Self::Point {
        match self.orientation {
            true => self.transform.transform_point(self.entity.subs(u, v)),
            false => self.transform.transform_point(self.entity.subs(v, u)),
        }
    }
    #[inline(always)]
    fn is_resolved(&self, u: f64, v: f64) -> bool {
        match self.orientation {
            true => self.entity.is_resolved(u, v),
            false => self.entity.is_resolved(v, u),
        }
    }
    #[inline(always)]
    fn try_subs(&self, u: f64, v: f64) -> Option<Self::Point> {
        let point = match self.orientation {
            true => self.entity.try_subs(u, v)?,
            false => self.entity.try_subs(v, u)?,
        };
        Some(self.transform.transform_point(point))
    }
    #[inline(always)]
    fn uder(&self, u: f64, v: f64) -> Self::Vector {
        match self.orientation {
            true => self.transform.transform_vector(self.entity.uder(u, v)),
            false => self.transform.transform_vector(self.entity.vder(v, u)),
        }
    }
    #[inline(always)]
    fn vder(&self, u: f64, v: f64) -> Self::Vector {
        match self.orientation {
            true => self.transform.transform_vector(self.entity.vder(u, v)),
            false => self.transform.transform_vector(self.entity.uder(v, u)),
        }
    }
    #[inline(always)]
    fn uuder(&self, u: f64, v: f64) -> Self::Vector {
        match self.orientation {
            true => self.transform.transform_vector(self.entity.uuder(u, v)),
            false => self.transform.transform_vector(self.entity.vvder(v, u)),
        }
    }
    #[inline(always)]
    fn uvder(&self, u: f64, v: f64) -> Self::Vector {
        match self.orientation {
            true => self.transform.transform_vector(self.entity.uvder(u, v)),
            false => self.transform.transform_vector(self.entity.uvder(v, u)),
        }
    }
    #[inline(always)]
    fn vvder(&self, u: f64, v: f64) -> Self::Vector {
        match self.orientation {
            true => self.transform.transform_vector(self.entity.vvder(u, v)),
            false => self.transform.transform_vector(self.entity.uuder(v, u)),
        }
    }
    #[inline(always)]
    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        let (urange, vrange) = self.entity.parameter_range();
        match self.orientation {
            true => (urange, vrange),
            false => (vrange, urange),
        }
    }
    #[inline(always)]
    fn u_period(&self) -> Option<f64> {
        match self.orientation {
            true => self.entity.u_period(),
            false => self.entity.v_period(),
        }
    }
    #[inline(always)]
    fn v_period(&self) -> Option<f64> {
        match self.orientation {
            true => self.entity.v_period(),
            false => self.entity.u_period(),
        }
    }
}

impl<S, T> ParametricSurface3D for Processor<S, T>
where
    S: ParametricSurface3D,
    T: Transform<Point3> + SquareMatrix<Scalar = f64> + Clone,
{
    #[inline(always)]
    fn normal(&self, u: f64, v: f64) -> Self::Vector {
        let transtrans = self.transform.transpose();
        let n = match self.orientation {
            true => self.entity.normal(u, v),
            false => -self.entity.normal(v, u),
        };
        let n = transtrans
            .inverse_transform_vector(n)
            .expect("invalid transform");
        (n / self.transform.determinant()).normalize()
    }
}

impl<S, T> BoundedSurface for Processor<S, T>
where
    S: BoundedSurface<Point = Point3, Vector = Vector3>,
    T: Transform<S::Point> + SquareMatrix<Scalar = f64> + Clone,
{
}

impl<E, T> Deref for Processor<E, T> {
    type Target = E;
    #[inline(always)]
    fn deref(&self) -> &E { &self.entity }
}

impl<E, T> DerefMut for Processor<E, T> {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut E { &mut self.entity }
}

impl<E, T> Transformed<T> for Processor<E, T>
where
    T: Mul<T, Output = T> + Copy,
    E: Clone,
{
    #[inline(always)]
    fn transform_by(&mut self, trans: T) { self.transform = trans * self.transform; }
    #[inline(always)]
    fn transformed(&self, trans: T) -> Self {
        Self {
            entity: self.entity.clone(),
            transform: trans * self.transform,
            orientation: self.orientation,
            parameter_shift: self.parameter_shift,
        }
    }
}

impl<E, T, C> IncludeCurve<C> for Processor<E, T>
where
    C: ParametricCurve + Transformed<T> + Clone,
    C::Point: EuclideanSpace,
    E: IncludeCurve<C>,
    T: Transform<C::Point>,
{
    fn include(&self, curve: &C) -> bool {
        let inv = self
            .transform
            .inverse_transform()
            .expect("irregular transform");
        let curve = curve.clone().transformed(inv);
        self.entity.include(&curve)
    }
}

impl<C> ParameterDivision1D for Processor<C, Matrix3>
where C: ParameterDivision1D<Point = Point2> + BoundedCurve<Point = Point2>
{
    type Point = Point2;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Self::Point>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved curve sample")
    }
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Self::Point>)> {
        let a = self.transform;
        let range = match self.orientation {
            true => (
                self.get_curve_parameter(range.0),
                self.get_curve_parameter(range.1),
            ),
            false => (
                self.get_curve_parameter(range.1),
                self.get_curve_parameter(range.0),
            ),
        };
        let n = linear_scale_bound::<2>(std::array::from_fn(|i| {
            std::array::from_fn(|j| a[i][j] / a[2][2])
        }));
        let (mut params, mut points) = self.entity.try_parameter_division(range, tol / n)?;
        points
            .iter_mut()
            .for_each(|pt| *pt = a.transform_point(*pt));
        params
            .iter_mut()
            .for_each(|t| *t = self.curve_parameter(*t));
        if !self.orientation {
            params.reverse();
            points.reverse();
        }
        Some((params, points))
    }
}

impl<C> ParameterDivision1D for Processor<C, Matrix4>
where C: ParameterDivision1D<Point = Point3> + BoundedCurve<Point = Point3>
{
    type Point = Point3;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Self::Point>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved curve sample")
    }
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Self::Point>)> {
        let a = self.transform;
        let range = match self.orientation {
            true => (
                self.get_curve_parameter(range.0),
                self.get_curve_parameter(range.1),
            ),
            false => (
                self.get_curve_parameter(range.1),
                self.get_curve_parameter(range.0),
            ),
        };
        let n = linear_scale_bound::<3>(std::array::from_fn(|i| {
            std::array::from_fn(|j| a[i][j] / a[3][3])
        }));
        let (mut params, mut points) = self.entity.try_parameter_division(range, tol / n)?;
        points
            .iter_mut()
            .for_each(|pt| *pt = a.transform_point(*pt));
        params
            .iter_mut()
            .for_each(|t| *t = self.curve_parameter(*t));
        if !self.orientation {
            params.reverse();
            points.reverse();
        }
        Some((params, points))
    }
}

fn linear_scale_bound<const N: usize>(columns: [[f64; N]; N]) -> f64 {
    // The maximum absolute row sum of AᵀA bounds its largest eigenvalue,
    // including shear and singular projections, and stays tight for similarities.
    let squared = (0..N)
        .map(|i| {
            (0..N)
                .map(|j| {
                    (0..N)
                        .map(|k| columns[i][k] * columns[j][k])
                        .sum::<f64>()
                        .abs()
                })
                .sum::<f64>()
        })
        .fold(0.0_f64, f64::max);
    if squared == 0. {
        1.
    } else {
        squared.sqrt()
    }
}

impl<S: ParameterDivision2D> ParameterDivision2D for Processor<S, Matrix3> {
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved surface sample")
    }
    fn try_parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let a = self.transform;
        let range = match self.orientation {
            true => range,
            false => (range.1, range.0),
        };
        let (_, k, _) = a
            .iwasawa_decomposition()
            .expect("transform matrix must be invertible!");
        let n = f64::abs(k[0][0])
            .max(f64::abs(k[1][1]))
            .max(f64::abs(k[2][2]));
        let (udiv, vdiv) = self.entity.try_parameter_division(range, tol / n)?;
        Some(match self.orientation {
            true => (udiv, vdiv),
            false => (vdiv, udiv),
        })
    }
}

impl<S: ParameterDivision2D> ParameterDivision2D for Processor<S, Matrix4> {
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved surface sample")
    }
    fn try_parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        let a = self.transform;
        let range = match self.orientation {
            true => range,
            false => (range.1, range.0),
        };
        let (_, k, _) = a
            .iwasawa_decomposition()
            .expect("transform matrix must be invertible!");
        let n = f64::abs(k[0][0])
            .max(f64::abs(k[1][1]))
            .max(f64::abs(k[2][2]))
            / f64::abs(k[3][3]);
        let (udiv, vdiv) = self.entity.try_parameter_division(range, tol / n)?;
        Some(match self.orientation {
            true => (udiv, vdiv),
            false => (vdiv, udiv),
        })
    }
}

impl<E, T> SearchParameter<D1> for Processor<E, T>
where
    E: SearchParameter<D1> + BoundedCurve,
    <E as SearchParameter<D1>>::Point: EuclideanSpace,
    T: Transform<<E as SearchParameter<D1>>::Point>,
{
    type Point = <E as SearchParameter<D1>>::Point;
    fn search_parameter<H: Into<SPHint1D>>(
        &self,
        point: <E as SearchParameter<D1>>::Point,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        let inv = self.transform.inverse_transform().unwrap();
        let hint = self.curve_entity_hint(hint.into());
        let t = self
            .entity
            .search_parameter(inv.transform_point(point), hint, trials)?;
        Some(self.curve_parameter(t))
    }
}

impl<E, T> SearchParameter<D2> for Processor<E, T>
where
    E: SearchParameter<D2>,
    E::Point: EuclideanSpace,
    T: Transform<E::Point>,
{
    type Point = E::Point;
    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: E::Point,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let inv = self.transform.inverse_transform().unwrap();
        let hint = self.entity_hint(hint.into());
        let (u, v) = self
            .entity
            .search_parameter(inv.transform_point(point), hint, trials)?;
        match self.orientation {
            true => Some((u, v)),
            false => Some((v, u)),
        }
    }
}

impl<E, T> Processor<E, T> {
    /// `hint` in the parameters of the entity, which are swapped when the orientation is
    /// inverted.
    fn entity_hint(&self, hint: SPHint2D) -> SPHint2D {
        match (self.orientation, hint) {
            (false, SPHint2D::Parameter(u, v)) => SPHint2D::Parameter(v, u),
            (false, SPHint2D::Range(urange, vrange)) => SPHint2D::Range(vrange, urange),
            (_, hint) => hint,
        }
    }
}

impl<P, E, T> SearchNearestParameter<D1> for Processor<E, T>
where
    E: BoundedCurve<Point = P> + SearchNearestParameter<D1, Point = P>,
    P: EuclideanSpace<Scalar = f64, Diff = E::Vector>,
    E::Vector: InnerSpace<Scalar = f64> + Tolerance,
    T: Transform<P> + Clone,
{
    type Point = P;
    fn search_nearest_parameter<H: Into<SPHint1D>>(
        &self,
        point: Self::Point,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        let inv = self.transform.inverse_transform().unwrap();
        let hint = self.curve_entity_hint(hint.into());
        let hint =
            self.entity
                .search_nearest_parameter(inv.transform_point(point), hint, trials)?;
        let hint = self.curve_parameter(hint);
        let (t0, t1) = self.range_tuple();
        algo::curve::search_nearest_parameter(self, point, hint, trials).map(|t| t.clamp(t0, t1))
    }
}

impl<P, E, T> SearchNearestParameter<D2> for Processor<E, T>
where
    E: ParametricSurface<Point = P> + SearchNearestParameter<D2, Point = P>,
    P: EuclideanSpace<Scalar = f64, Diff = E::Vector> + MetricSpace<Metric = f64> + Tolerance,
    E::Vector: SsnpVector<Point = P>,
    T: Transform<P> + SquareMatrix<Scalar = f64> + Clone,
{
    type Point = P;
    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Self::Point,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let inv = self.transform.inverse_transform().unwrap();
        let hint = self.entity_hint(hint.into());
        let hint =
            self.entity
                .search_nearest_parameter(inv.transform_point(point), hint, trials)?;
        let hint = match self.orientation {
            true => hint,
            false => (hint.1, hint.0),
        };
        algo::surface::search_nearest_parameter(self, point, hint, trials)
    }
}

impl<E, T, U> ToSameGeometry<U> for Processor<E, T>
where
    E: ToSameGeometry<U>,
    T: Copy,
    U: Transformed<T> + Invertible,
{
    fn to_same_geometry(&self) -> U {
        let Self {
            entity,
            transform,
            orientation,
            ..
        } = self;
        let mut u = entity.to_same_geometry();
        u.transform_by(*transform);
        if !orientation {
            u.invert();
        }
        u
    }
}
