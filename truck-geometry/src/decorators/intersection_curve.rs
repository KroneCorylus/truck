use super::*;
use truck_base::newton::{self, CalcOutput};

fn double_projection<S0, S1>(
    surface0: &S0,
    hint0: Option<(f64, f64)>,
    surface1: &S1,
    hint1: Option<(f64, f64)>,
    plane_point: Point3,
    plane_normal: Vector3,
    trials: usize,
) -> Option<(Point3, Point2, Point2)>
where
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let function = move |Vector4 { x, y, z, w }| {
        let ders = (surface0.try_ders(1, x, y)).zip(surface1.try_ders(1, z, w));
        let Some((ders0, ders1)) = ders else {
            return CalcOutput {
                value: Vector4::zero(),
                derivation: Matrix4::zero(),
            };
        };
        let (pt0, uder0, vder0) = (ders0[0][0], ders0[1][0], ders0[0][1]);
        let (pt1, uder1, vder1) = (ders1[0][0], ders1[1][0], ders1[0][1]);
        CalcOutput {
            value: (pt0 - pt1).extend(plane_normal.dot((pt0 + pt1) / 2.0 - plane_point.to_vec())),
            derivation: Matrix4::from_cols(
                uder0.extend(plane_normal.dot(uder0) / 2.0),
                vder0.extend(plane_normal.dot(vder0) / 2.0),
                (-uder1).extend(plane_normal.dot(uder1) / 2.0),
                (-vder1).extend(plane_normal.dot(vder1) / 2.0),
            ),
        }
    };
    let (x, y) = hint0.or_else(|| surface0.search_nearest_parameter(plane_point, hint0, trials))?;
    let (z, w) = hint1.or_else(|| surface1.search_nearest_parameter(plane_point, hint1, trials))?;
    let p0 = surface0.try_subs(x, y)?;
    let p1 = surface1.try_subs(z, w)?;
    if p0.near(&plane_point)
        && p1.near(&plane_point)
        && surface0
            .normal(x, y)
            .cross(surface1.normal(z, w))
            .so_small()
    {
        return Some((p0.midpoint(p1), Point2::new(x, y), Point2::new(z, w)));
    }
    let Vector4 { x, y, z, w } = newton::solve(function, Vector4 { x, y, z, w }, trials).ok()?;
    let point = surface0.subs(x, y).midpoint(surface1.subs(z, w));
    Some((point, Point2::new(x, y), Point2::new(z, w)))
}

impl<C, S0, S1> IntersectionCurve<C, S0, S1> {
    /// Constructor
    #[inline(always)]
    pub fn new(surface0: S0, surface1: S1, leader: C) -> Self {
        Self {
            surface0,
            surface1,
            leader,
            division: Default::default(),
            inverse_division: Default::default(),
            surface1_hint: None,
        }
    }
    /// Supplies the leader's parameters on the second surface to avoid rediscovering them.
    /// At each leader parameter, the hint must have finite UV coordinates and evaluate
    /// on the second surface to within a spatial distance strictly less than `1e-12`
    /// of the leader point. Otherwise, evaluation falls back to the ordinary nearest
    /// parameter search. An explicit second-surface hint in
    /// [`Self::search_triple_with_hints`] takes precedence and bypasses this check.
    ///
    /// This checks spatial agreement, not UV branch identity: periodic or noninjective
    /// supports may accept equivalent coordinates on a different branch from an
    /// unhinted search. The hint seeds the subsequent intersection solve; it does not
    /// add a final residual guarantee. Newton termination uses parameter-step convergence.
    /// Mutation clears the stored hint; inversion reverses its parameterization.
    pub fn with_surface1_parameter_hint(mut self, hint: BSplineCurve<Point2>) -> Self {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = Some(hint);
        self
    }
    /// This curve is a part of intersection of `self.surface0()` and `self.surface1()`.
    #[inline(always)]
    pub fn surface0(&self) -> &S0 { &self.surface0 }
    /// This curve is a part of intersection of `self.surface0()` and `self.surface1()`.
    #[inline(always)]
    pub fn surface1(&self) -> &S1 { &self.surface1 }
    /// Returns the polyline leading this curve.
    #[inline(always)]
    pub fn leader(&self) -> &C { &self.leader }
    /// This curve is a part of intersection of `self.surface0()` and `self.surface1()`.
    #[inline(always)]
    pub fn surface0_mut(&mut self) -> &mut S0 {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = None;
        &mut self.surface0
    }
    /// This curve is a part of intersection of `self.surface0()` and `self.surface1()`.
    #[inline(always)]
    pub fn surface1_mut(&mut self) -> &mut S1 {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = None;
        &mut self.surface1
    }
    /// Returns the curve leading this curve.
    #[inline(always)]
    pub fn leader_mut(&mut self) -> &mut C {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = None;
        &mut self.leader
    }
    /// destruct `self`.
    #[inline(always)]
    pub fn destruct(self) -> (S0, S1, C) { (self.surface0, self.surface1, self.leader) }
}

impl<C, S0, S1> IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    /// Search triple value of the point corresponding to the parameter `t`.
    /// - the coordinate on 3D space
    /// - the uv coordinate on `self.surface0()`
    /// - the uv coordinate on `self.surface1()`
    #[inline(always)]
    pub fn search_triple(&self, t: f64, trials: usize) -> Option<(Point3, Point2, Point2)> {
        self.search_triple_with_hints(t, None, None, trials)
    }
    /// Search triple value using optional surface-parameter hints.
    #[inline(always)]
    pub fn search_triple_with_hints(
        &self,
        t: f64,
        hint0: Option<(f64, f64)>,
        hint1: Option<(f64, f64)>,
        trials: usize,
    ) -> Option<(Point3, Point2, Point2)> {
        let point = self.leader.try_subs(t)?;
        let hint1 = hint1.or_else(|| {
            let uv = self.surface1_hint.as_ref()?.subs(t);
            (uv.x.is_finite()
                && uv.y.is_finite()
                && self.surface1.try_subs(uv.x, uv.y)?.distance2(point) < TOLERANCE2 * TOLERANCE2)
                .then_some((uv.x, uv.y))
        });
        double_projection(
            self.surface0(),
            hint0,
            self.surface1(),
            hint1,
            point,
            self.leader.der(t),
            trials,
        )
    }
    /// Search triple value of the point nearest to `point`.
    /// - the coordinate on 3D space
    /// - the uv coordinate on `self.surface0()`
    /// - the uv coordinate on `self.surface1()`
    pub fn search_nearest_point(
        &self,
        point: Point3,
        hint0: Option<(f64, f64)>,
        hint1: Option<(f64, f64)>,
        trials: usize,
    ) -> Option<(Point3, Point2, Point2)> {
        let (surface0, surface1) = (self.surface0(), self.surface1());
        let function = |Vector4 { x, y, z, w }| {
            let ders = (surface0.try_ders(2, x, y)).zip(surface1.try_ders(2, z, w));
            let Some((ders0, ders1)) = ders else {
                return CalcOutput {
                    value: Vector4::zero(),
                    derivation: Matrix4::zero(),
                };
            };
            let (pt0, uder0, vder0, uuder0, uvder0, vvder0) = (
                ders0[0][0],
                ders0[1][0],
                ders0[0][1],
                ders0[2][0],
                ders0[1][1],
                ders0[0][2],
            );
            let (pt1, uder1, vder1, uuder1, uvder1, vvder1) = (
                ders1[0][0],
                ders1[1][0],
                ders1[0][1],
                ders1[2][0],
                ders1[1][1],
                ders1[0][2],
            );
            let diff = (pt0 + pt1) / 2.0 - point.to_vec();
            let (n0, n1) = (uder0.cross(vder0), uder1.cross(vder1));
            let n = n0.cross(n1);
            let n_xder = (uuder0.cross(vder0) + uder0.cross(uvder0)).cross(n1);
            let n_yder = (uvder0.cross(vder0) + uder0.cross(vvder0)).cross(n1);
            let n_zder = n0.cross(uuder1.cross(vder1) + uder1.cross(uvder1));
            let n_wder = n0.cross(uvder1.cross(vder1) + uder1.cross(vvder1));
            CalcOutput {
                value: (pt0 - pt1).extend(n.dot(diff)),
                derivation: Matrix4::from_cols(
                    uder0.extend(n_xder.dot(diff) + n.dot(uder0) / 2.0),
                    vder0.extend(n_yder.dot(diff) + n.dot(vder0) / 2.0),
                    (-uder1).extend(n_zder.dot(diff) + n.dot(uder1) / 2.0),
                    (-vder1).extend(n_wder.dot(diff) + n.dot(vder1) / 2.0),
                ),
            }
        };
        let (x, y) = hint0.or_else(|| surface0.search_nearest_parameter(point, hint0, trials))?;
        let (z, w) = hint1.or_else(|| surface1.search_nearest_parameter(point, hint1, trials))?;
        let Vector4 { x, y, z, w } =
            newton::solve(function, Vector4 { x, y, z, w }, trials).ok()?;
        let point = surface0.subs(x, y).midpoint(surface1.subs(z, w));
        Some((point, Point2::new(x, y), Point2::new(z, w)))
    }
}

#[derive(Clone, Copy, Debug)]
struct DerRoutineImmutableArgs {
    s0ders: SurfaceDers<Vector3>,
    s0normal: Vector3,
    s1ders: SurfaceDers<Vector3>,
    s1normal: Vector3,
    leaders: CurveDers<Vector3>,
}

fn curve_der_n(
    sum0: Vector3,
    s0normal: Vector3,
    sum1: Vector3,
    s1normal: Vector3,
    leaders: &CurveDers<Vector3>,
    cders: &CurveDers<Vector3>,
    n: usize,
) -> Vector3 {
    let mat = Matrix3::from_cols(s0normal, s1normal, leaders[1]).transpose();
    let sub = leaders.element_wise_ders(cders, |x, y| x - y);
    let suml = leaders.der().combinatorial_der(&sub, Vector3::dot, n);
    let b = Vector3::new(s0normal.dot(sum0), s1normal.dot(sum1), suml);
    mat.invert().unwrap() * b
}

fn uv_der_n(
    uder: Vector3,
    vder: Vector3,
    sum: Vector3,
    normal: Vector3,
    cder_n: Vector3,
) -> Vector2 {
    let mat = Matrix3::from_cols(uder, vder, normal);
    let b = cder_n - sum;
    let uv_der_n = mat.invert().unwrap() * b;
    // The derivative and its rounding are unbounded where the curve turns away from its leader.
    let rounding = 1.0e-12 * cder_n.magnitude();
    debug_assert!(
        uv_der_n.z.abs() < 1.0e-4 + rounding,
        "{}",
        uv_der_n.z.abs()
    );
    Vector2::new(uv_der_n.x, uv_der_n.y)
}

fn der_routine(
    DerRoutineImmutableArgs {
        s0ders,
        s0normal,
        s1ders,
        s1normal,
        leaders,
    }: &DerRoutineImmutableArgs,
    uv0ders: &mut CurveDers<Vector2>,
    uv1ders: &mut CurveDers<Vector2>,
    cders: &mut CurveDers<Vector3>,
    n: usize,
) {
    let sum0 = s0ders.composite_der(uv0ders, n);
    let sum1 = s1ders.composite_der(uv1ders, n);
    cders[n] = curve_der_n(sum0, *s0normal, sum1, *s1normal, leaders, cders, n);
    let (uder0, vder0) = (s0ders[1][0], s0ders[0][1]);
    uv0ders[n] = uv_der_n(uder0, vder0, sum0, *s0normal, cders[n]);
    let (uder1, vder1) = (s1ders[1][0], s1ders[0][1]);
    uv1ders[n] = uv_der_n(uder1, vder1, sum1, *s1normal, cders[n]);
}

impl<C, S0, S1> ParametricCurve for IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, t: f64) -> Point3 { self.try_subs(t).expect("unresolved intersection") }
    fn is_resolved(&self, t: f64) -> bool { self.search_triple(t, 100).is_some() }
    fn try_subs(&self, t: f64) -> Option<Point3> { self.search_triple(t, 100).map(|x| x.0) }
    fn der(&self, t: f64) -> Vector3 {
        let IntersectionCurve {
            surface0,
            surface1,
            leader,
            ..
        } = self;
        let [l, l_der, l_der2] = leader.ders(2, t).to_array::<3>();
        let (c, uv0, uv1) = self.search_triple(t, 100).unwrap();
        let (n0, n1) = (surface0.normal(uv0.x, uv0.y), surface1.normal(uv1.x, uv1.y));
        let mut n = n0.cross(n1);
        if n.so_small() {
            n = l_der - n0 * n0.dot(l_der);
        }
        let k = (l_der.magnitude2() - (c - l).dot(l_der2)) / n.dot(l_der);
        n * k
    }
    #[inline(always)]
    fn der2(&self, t: f64) -> Vector3 { self.der_n(2, t) }
    #[inline(always)]
    fn der_n(&self, n: usize, t: f64) -> Vector3 {
        match n {
            0 => return self.subs(t).to_vec(),
            1 => return self.der(t),
            _ => {}
        }
        self.ders(n, t)[n]
    }
    fn ders(&self, n: usize, t: f64) -> CurveDers<Vector3> {
        self.try_ders(n, t).expect("unresolved intersection")
    }
    fn try_ders(&self, n: usize, t: f64) -> Option<CurveDers<Vector3>> {
        let (c, uv0, uv1) = self.search_triple(t, 100)?;
        if self
            .surface0
            .normal(uv0.x, uv0.y)
            .cross(self.surface1.normal(uv1.x, uv1.y))
            .so_small()
        {
            // At a singular endpoint the split branch's leader selects the tangent;
            // the transversal recurrence divides by the vanishing normal cross product.
            let mut derivatives = self.leader.ders(n, t);
            derivatives[0] = c.to_vec();
            if n > 0 {
                derivatives[1] = self.der(t);
            }
            return Some(derivatives);
        }
        let mut uv0ders = CurveDers::new(n);
        uv0ders[0] = uv0.to_vec();
        let mut uv1ders = CurveDers::new(n);
        uv1ders[0] = uv1.to_vec();
        let mut cders = CurveDers::new(n);
        cders[0] = c.to_vec();

        let IntersectionCurve {
            surface0,
            surface1,
            leader,
            ..
        } = self;
        let info = DerRoutineImmutableArgs {
            s0ders: surface0.ders(n, uv0.x, uv0.y),
            s0normal: surface0.normal(uv0.x, uv0.y),
            s1ders: surface1.ders(n, uv1.x, uv1.y),
            s1normal: surface1.normal(uv1.x, uv1.y),
            leaders: leader.ders(n + 1, t),
        };
        (1..=n).for_each(|i| der_routine(&info, &mut uv0ders, &mut uv1ders, &mut cders, i));
        Some(cders)
    }
    #[inline(always)]
    fn parameter_range(&self) -> ParameterRange { self.leader.parameter_range() }
}

impl<C, S0, S1> BoundedCurve for IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D + BoundedCurve,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
}

impl<C, S0, S1> ParameterDivision1D for IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    type Point = Point3;
    #[inline(always)]
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        self.try_parameter_division(range, tol)
            .expect("unresolved intersection")
    }
    #[inline(always)]
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Point3>)> {
        IntersectionCurve::try_parameter_division(self, range, tol)
    }
}

impl<C, S0, S1> IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    /// Returns no division if projection fails, without caching partial samples.
    pub fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Point3>)> {
        let key = [range.0.to_bits(), range.1.to_bits(), tol.to_bits()];
        let mut cached = self.division.lock().unwrap();
        if let Some(division) = &*cached {
            if division.key == key {
                return Some(division.samples.clone());
            }
        }
        let samples = algo::curve::try_parameter_division(self, range, tol)?;
        *cached = Some(Division {
            key,
            samples: samples.clone(),
        });
        Some(samples)
    }
}

impl<C, S0, S1> Cut for IntersectionCurve<C, S0, S1>
where
    C: Cut<Point = Point3, Vector = Vector3>,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    #[inline(always)]
    fn cut(&mut self, t: f64) -> Self {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = None;
        Self {
            surface0: self.surface0.clone(),
            surface1: self.surface1.clone(),
            leader: self.leader.cut(t),
            division: Default::default(),
            inverse_division: Default::default(),
            surface1_hint: None,
        }
    }
}

impl<C: Invertible, S0: Clone, S1: Clone> Invertible for IntersectionCurve<C, S0, S1> {
    fn invert(&mut self) {
        std::mem::swap(&mut self.division, &mut self.inverse_division);
        self.leader.invert();
        if let Some(hint) = &mut self.surface1_hint {
            hint.invert();
        }
    }
}

impl<C, S0, S1> SearchParameter<D1> for IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D + SearchNearestParameter<D1, Point = Point3>,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    type Point = Point3;
    fn search_parameter<H: Into<SPHint1D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        let t = self
            .leader()
            .search_nearest_parameter(point, hint, trials)?;
        let pt = self.try_subs(t)?;
        match pt.near(&point) {
            true => Some(t),
            false => None,
        }
    }
}

impl<C, S0, S1> SearchNearestParameter<D1> for IntersectionCurve<C, S0, S1>
where
    C: ParametricCurve3D + SearchNearestParameter<D1, Point = Point3>,
    S0: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    type Point = Point3;
    fn search_nearest_parameter<H: Into<SPHint1D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        let (near_point, _, _) = self.search_nearest_point(point, None, None, trials)?;
        self.leader()
            .search_nearest_parameter(near_point, hint, trials)
    }
}

impl<C, S0, S1> Transformed<Matrix4> for IntersectionCurve<C, S0, S1>
where
    C: Transformed<Matrix4>,
    S0: Transformed<Matrix4>,
    S1: Transformed<Matrix4>,
{
    fn transform_by(&mut self, trans: Matrix4) {
        self.division = Default::default();
        self.inverse_division = Default::default();
        self.surface1_hint = None;
        self.surface0.transform_by(trans);
        self.surface1.transform_by(trans);
        self.leader.transform_by(trans);
    }
}

impl<C: BoundedCurve> IntersectionCurve<C, Plane, Plane> {
    /// Optimizes intersection curve of [`Plane`] into [`Line`].
    #[inline]
    pub fn optimize(&self) -> Line<C::Point> {
        let (s, t) = self.leader.range_tuple();
        Line(self.leader.subs(s), self.leader.subs(t))
    }
}

#[cfg(test)]
mod double_projection_tests {
    use super::*;
    use proptest::{prelude::*, property_test};
    use std::f64::consts::PI;
    type PResult = std::result::Result<(), TestCaseError>;

    #[test]
    fn disjoint_surfaces_have_no_projected_point() {
        let p = Point3::origin();
        let q = p + Vector3::unit_z();
        let xy = |o| Plane::new(o, o + Vector3::unit_x(), o + Vector3::unit_y());
        let line = Line(p, p + Vector3::unit_x());
        let curve = IntersectionCurve::new(xy(p), xy(q), line);
        assert_eq!(curve.try_subs(0.5), None);
        assert!(curve.try_parameter_division((0., 1.), 0.001).is_none());
        assert_eq!(curve.search_parameter(line.subs(0.5), None, 10), None);

        fn assert_unresolved<C>(curve: &C)
        where C: ParametricCurve3D + ParameterDivision1D<Point = Point3> {
            assert_eq!(curve.try_subs(0.5), None);
            let division = ParameterDivision1D::try_parameter_division(curve, (0., 1.), 0.001);
            assert!(division.is_none());
        }
        assert_unresolved(&&curve);
        assert_unresolved(&Box::new(curve.clone()));
        assert_unresolved(&TrimmedCurve::new(curve.clone(), (0., 1.)));
        let scaled = Processor::with_transform(curve.clone(), Matrix4::from_scale(2.));
        assert_unresolved(&scaled);
        assert_unresolved(&scaled.inverse());

        let across = Line(line.subs(0.5), line.subs(0.5) + Vector3::unit_y());
        let search = algo::curve::search_intersection_parameter::<Point3, _, _>;
        assert_eq!(search(&line, &across, (0.4, 0.1), 10), Some((0.5, 0.)));
        let search = algo::curve::search_intersection_parameter::<Point3, _, _>;
        assert_eq!(search(&curve, &across, (0.4, 0.1), 10), None);
        let search = algo::curve::search_intersection_parameter::<Point3, _, _>;
        assert_eq!(search(&across, &curve, (0.1, 0.4), 10), None);
    }

    fn get_one_vector(u: [f64; 2]) -> Vector3 {
        let angle = 2.0 * PI * u[0];
        let w = f64::sqrt(1.0 - u[1] * u[1]);
        Vector3::new(w * f64::cos(angle), w * f64::sin(angle), u[1])
    }

    fn create_axis(n: Vector3) -> (Vector3, Vector3) {
        let idx = if n[0].abs() < n[1].abs() { 0 } else { 1 };
        let idx = if n[idx].abs() < n[2].abs() { idx } else { 2 };
        let mut e = Vector3::zero();
        e[idx] = 1.0;
        let x = n.cross(e).normalize();
        (x, n.cross(x))
    }

    fn exec_plane_case(c0: [f64; 3], n0: [f64; 2], c1: [f64; 3], n1: [f64; 2]) -> PResult {
        let c0 = Point3::from(c0);
        let n0 = get_one_vector(n0);
        let (x, y) = create_axis(n0);
        let plane0 = Plane::new(c0, c0 + x, c0 + y);
        let c1 = Point3::from(c1);
        let n1 = get_one_vector(n1);
        let (x, y) = create_axis(n1);
        let plane1 = Plane::new(c1, c1 + x, c1 + y);
        let n = n0.cross(n1).normalize();
        let mut o = None;
        for i in 0..10 {
            let t = i as f64;
            let p = Point3::origin() + t * n;
            let (q, p0, p1) = double_projection(&plane0, None, &plane1, None, p, n, 100)
                .unwrap_or_else(|| panic!("plane0: {plane0:?}\nplane1: {plane1:?}\n p: {p:?}"));
            prop_assert_near!(q, plane0.subs(p0.x, p0.y));
            prop_assert_near!(q, plane1.subs(p1.x, p1.y));
            if let Some(o) = o {
                prop_assert_near!(q.distance2(o), t * t);
            } else {
                o = Some(q);
            }
        }
        Ok(())
    }

    #[property_test]
    fn plane_case(
        #[strategy = prop::array::uniform3(-1f64..=1f64)] c0: [f64; 3],
        #[strategy = prop::array::uniform2(0f64..=1f64)] n0: [f64; 2],
        #[strategy = prop::array::uniform3(-1f64..=1f64)] c1: [f64; 3],
        #[strategy = prop::array::uniform2(0f64..=1f64)] n1: [f64; 2],
    ) {
        exec_plane_case(c0, n0, c1, n1)?;
    }

    fn exec_sphere_case(t: f64, r: f64) -> PResult {
        let sphere0 = Sphere::new(Point3::new(0.0, 0.0, 1.0), f64::sqrt(2.0));
        let sphere1 = Sphere::new(Point3::new(0.0, 0.0, -1.0), f64::sqrt(2.0));
        let p = Point3::new(r * f64::cos(t), r * f64::sin(t), 0.0);
        let n = Vector3::new(-f64::sin(t), f64::cos(t), 0.0);
        let (q, p0, p1) = double_projection(&sphere0, None, &sphere1, None, p, n, 100)
            .unwrap_or_else(|| panic!("p: {p:?}"));
        prop_assert_near!(q, sphere0.subs(p0.x, p0.y));
        prop_assert_near!(q, sphere1.subs(p1.x, p1.y));
        prop_assert_near!(q, Point3::new(f64::cos(t), f64::sin(t), 0.0));
        Ok(())
    }

    #[property_test]
    fn sphere_case(#[strategy = 0f64..=(2.0 * PI)] t: f64, #[strategy = 0.5f64..=1.5f64] r: f64) {
        exec_sphere_case(t, r)?;
    }
}

#[test]
fn intersection_branch_at_a_tangent_endpoint() {
    let saddle = BSplineSurface::new(
        (KnotVec::bezier_knot(1), KnotVec::bezier_knot(1)),
        vec![
            vec![Point3::new(-1.0, -1.0, 1.0), Point3::new(-1.0, 1.0, -1.0)],
            vec![Point3::new(1.0, -1.0, -1.0), Point3::new(1.0, 1.0, 1.0)],
        ],
    );
    let plane = Plane::new(
        Point3::origin(),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
    );
    let curve = IntersectionCurve::new(
        saddle,
        plane,
        Line(Point3::origin(), Point3::new(1.0, 0.0, 0.0)),
    );
    for curve in [curve.clone(), curve.inverse()] {
        for t in [0.0, 0.5, 1.0] {
            assert_near!(curve.subs(t), curve.leader().subs(t));
            assert_near!(curve.der(t), curve.leader().der(t));
            assert_near!(curve.der2(t), Vector3::zero());
        }
    }
}

/// One range/tolerance entry, shared by unchanged clones and detached before mutation.
#[derive(Debug)]
pub(super) struct Division {
    key: [u64; 3],
    samples: (Vec<f64>, Vec<Point3>),
}

impl<C: PartialEq, S0: PartialEq, S1: PartialEq> PartialEq for IntersectionCurve<C, S0, S1> {
    fn eq(&self, other: &Self) -> bool {
        self.leader == other.leader
            && self.surface0 == other.surface0
            && self.surface1 == other.surface1
    }
}

#[test]
fn reversed_divisions_are_shared_and_detached_on_mutation() {
    let curve = IntersectionCurve::new(
        Plane::xy(),
        Plane::yz(),
        Line(Point3::origin(), Point3::new(0., 2., 0.)),
    );
    let inverse = curve.inverse();
    let expected = inverse.parameter_division((0., 1.), 0.001);
    let mut again = curve.inverse();
    assert!(std::sync::Arc::ptr_eq(&inverse.division, &again.division));
    assert_eq!(again.parameter_division((0., 1.), 0.001), expected);
    again.leader_mut().0.y = 3.;
    assert!(!std::sync::Arc::ptr_eq(&inverse.division, &again.division));
    assert_eq!(
        curve.inverse().parameter_division((0., 1.), 0.001),
        expected
    );
    assert_ne!(again.parameter_division((0., 1.), 0.001), expected);
}

#[cfg(test)]
mod parameter_hint_tests {
    use super::*;
    #[derive(Clone)]
    struct CountedPlane(Plane, std::rc::Rc<std::cell::Cell<usize>>);
    impl ParametricSurface for CountedPlane {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, u: f64, v: f64) -> Point3 { self.0.subs(u, v) }
        fn uder(&self, u: f64, v: f64) -> Vector3 { self.0.uder(u, v) }
        fn vder(&self, u: f64, v: f64) -> Vector3 { self.0.vder(u, v) }
        fn uuder(&self, u: f64, v: f64) -> Vector3 { self.0.uuder(u, v) }
        fn uvder(&self, u: f64, v: f64) -> Vector3 { self.0.uvder(u, v) }
        fn vvder(&self, u: f64, v: f64) -> Vector3 { self.0.vvder(u, v) }
        fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Vector3 {
            self.0.der_mn(m, n, u, v)
        }
    }
    impl ParametricSurface3D for CountedPlane {}
    impl SearchNearestParameter<D2> for CountedPlane {
        type Point = Point3;
        fn search_nearest_parameter<H: Into<SPHint2D>>(
            &self,
            p: Point3,
            hint: H,
            trials: usize,
        ) -> Option<(f64, f64)> {
            self.1.set(self.1.get() + 1);
            self.0.search_nearest_parameter(p, hint, trials)
        }
    }
    #[test]
    fn periodic_parameter_hint_accepts_equivalent_uv_and_rejects_mismatch() {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let curve = IntersectionCurve::new(
            Plane::xy(),
            Sphere::new(Point3::origin(), 1.),
            UnitCircle::<Point3>::new(),
        );
        let hint = |latitude, shift| {
            BSplineCurve::new(
                KnotVec::bezier_knot(1),
                vec![
                    Point2::new(latitude, shift),
                    Point2::new(latitude, shift + 1.),
                ],
            )
        };
        let equivalent = curve
            .clone()
            .with_surface1_parameter_hint(hint(FRAC_PI_2, 2. * TAU));
        let bad = curve
            .clone()
            .with_surface1_parameter_hint(hint(0., 2. * TAU));
        for t in [0., 0.17, 0.6, 1.] {
            let expected = curve.search_triple(t, 100).unwrap();
            let (point, uv0, uv1) = equivalent.search_triple(t, 100).unwrap();
            for expected_point in [
                curve.leader().subs(t),
                expected.0,
                curve.surface0().subs(uv0.x, uv0.y),
                curve.surface1().subs(uv1.x, uv1.y),
            ] {
                assert!(point.distance(expected_point) < 1e-12);
            }
            assert_near!(uv1, Point2::new(FRAC_PI_2, t + 2. * TAU));
            assert!((uv1.y - expected.2.y).abs() > 6.);
            // The pole is spatially wrong and singular for Newton: it must fall back.
            assert_eq!(bad.search_triple(t, 100).unwrap(), expected);
        }
    }

    #[test]
    fn verified_parameter_hint_avoids_search_and_invalid_hint_falls_back() {
        let calls = std::rc::Rc::new(std::cell::Cell::new(0));
        let curve = IntersectionCurve::new(
            Plane::xy(),
            CountedPlane(Plane::yz(), calls.clone()),
            Line(Point3::origin(), Point3::new(0., 2., 0.)),
        );
        let hint = BSplineCurve::new(
            KnotVec::bezier_knot(1),
            vec![Point2::new(0., 0.), Point2::new(2., 0.)],
        );
        let hinted = curve.clone().with_surface1_parameter_hint(hint);
        for t in [0., 0.25, 0.7, 1.] {
            let expected = curve.search_triple(t, 100).unwrap();
            calls.set(0);
            assert_eq!(hinted.search_triple(t, 100).unwrap(), expected);
            assert_eq!(calls.get(), 0);
            assert_near!(hinted.inverse().subs(1. - t), expected.0);
        }
        let bad = hinted.with_surface1_parameter_hint(BSplineCurve::new(
            KnotVec::bezier_knot(1),
            vec![Point2::new(9., 3.); 2],
        ));
        calls.set(0);
        assert_near!(bad.subs(0.4), Point3::new(0., 0.8, 0.));
        assert_eq!(calls.get(), 1);
    }
}
