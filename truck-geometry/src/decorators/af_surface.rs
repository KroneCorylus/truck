use super::{rbf_surface::*, *};

/// Bounds one adaptive fit. Finely detailed contacts need thousands of sections, but the section
/// frames differentiate the contacts: once samples are closer than rounding resolves, refinement
/// only enlarges the error.
const MAX_FITTED_SECTIONS: usize = 4096;

impl<S0, S1> ApproxFilletSurface<S0, S1> {
    /// Returns the first surface.
    pub const fn surface0(&self) -> &S0 { &self.surface0 }
    /// Returns the second surface.
    pub const fn surface1(&self) -> &S1 { &self.surface1 }
    /// Returns the knot vector for the parameter `v`.
    pub const fn vknot_vec(&self) -> &KnotVec { &self.knot_vec }
    /// Returns the tangent-vector control arrays and the section-weight control array.
    pub fn section_coefficients(&self) -> (&[Vector2], &[Vector2], &[f64]) {
        (&self.tangent_vecs0, &self.tangent_vecs1, &self.weights)
    }
    /// Normalizes the longitudinal parameter to `[0, 1]`, preserving the geometry.
    ///
    /// Returns `None` without mutation for non-finite, unordered or zero-range knots.
    /// Positive ranges below the modeling tolerance are allowed: knots are dimensionless.
    pub fn try_vknot_normalize(&mut self) -> Option<&mut Self> {
        let knots = self.knot_vec.as_slice();
        let (a, b) = (*knots.first()?, *knots.last()?);
        let span = b - a;
        if !span.is_finite()
            || span <= 0.0
            || knots.iter().any(|knot| !knot.is_finite())
            || knots.windows(2).any(|pair| pair[0] > pair[1])
        {
            return None;
        }
        self.search_grid = Default::default();
        self.knot_vec = knots.iter().map(|knot| (knot - a) / span).collect();
        Some(self)
    }
    /// Returns side curve on the first surface.
    pub fn side_pcurve0(&self) -> PCurve<BSplineCurve<Point2>, S0>
    where S0: Clone {
        let bsp = BSplineCurve::new(self.knot_vec.clone(), self.side_control_points0.clone());
        PCurve::new(bsp, self.surface0.clone())
    }
    /// Returns side curve on the second surface.
    pub fn side_pcurve1(&self) -> PCurve<BSplineCurve<Point2>, S1>
    where S1: Clone {
        let bsp = BSplineCurve::new(self.knot_vec.clone(), self.side_control_points1.clone());
        PCurve::new(bsp, self.surface1.clone())
    }
    /// Returns fillet curve
    pub fn fillet_bezier(&self, v: f64) -> NurbsCurve<Vector4>
    where
        S0: ParametricSurface3D,
        S1: ParametricSurface3D, {
        NurbsCurve::new(BSplineCurve::new(
            KnotVec::bezier_knot(3),
            self.section_control_points(v)
                .expect("unresolved contact")
                .to_vec(),
        ))
    }
    /// Returns `None` if a contact surface has no point at `v`.
    fn section_control_points(&self, v: f64) -> Option<[Vector4; 4]>
    where
        S0: ParametricSurface3D,
        S1: ParametricSurface3D, {
        let Self {
            knot_vec,
            surface0,
            surface1,
            side_control_points0,
            side_control_points1,
            tangent_vecs0,
            tangent_vecs1,
            weights,
            ..
        } = self;
        let degree = self.vdegree();
        let basis = knot_vec.bspline_basis_functions(degree, 0, v);
        let dbasis = knot_vec.bspline_basis_functions(degree, 1, v);
        let weight: f64 = basis
            .as_slice()
            .iter()
            .zip(&weights[basis.base()..])
            .map(|(&b, &w)| b * w)
            .sum();
        let striple0 = (surface0, side_control_points0, tangent_vecs0);
        let striple1 = (surface1, side_control_points1, tangent_vecs1);
        let (pt0, pt1) = u_control_points(&basis, &dbasis, striple0, weight)?;
        let (pt3, pt2) = u_control_points(&basis, &dbasis, striple1, weight)?;
        Some([pt0, pt1, pt2, pt3])
    }
    fn vdegree(&self) -> usize { self.knot_vec.len() - self.weights.len() - 1 }
}

fn pmul<P: EuclideanSpace>((b, p): (&P::Scalar, &P)) -> P::Diff { p.to_vec() * *b }
fn tmul<S: Copy, T: Copy + Mul<S>>((b, v): (&S, &T)) -> <T as Mul<S>>::Output { *v * *b }

type SurfaceTriple<'a, S> = (S, &'a Vec<Point2>, &'a Vec<Vector2>);
fn u_control_points<S: ParametricSurface3D>(
    basis: &BasisWindow,
    dbasis: &BasisWindow,
    (surface, side_control_points, tangent_vecs): SurfaceTriple<'_, S>,
    weight: f64,
) -> Option<(Vector4, Vector4)> {
    let uv: Vector2 = basis
        .as_slice()
        .iter()
        .zip(&side_control_points[basis.base()..])
        .map(pmul)
        .sum();
    let sders = surface.try_ders(1, uv.x, uv.y)?;
    let (p, uder, vder) = (sders[0][0], sders[1][0], sders[0][1]);
    let duv: Vector2 = dbasis
        .as_slice()
        .iter()
        .zip(&side_control_points[dbasis.base()..])
        .map(pmul)
        .sum();
    let cder = (uder * duv.x + vder * duv.y).normalize();
    let axis = cder.cross(uder.cross(vder).normalize());
    let tuv: Vector2 = basis
        .as_slice()
        .iter()
        .zip(&tangent_vecs[basis.base()..])
        .map(tmul)
        .sum();
    let wq = weight * p + (axis * tuv.x + cder * tuv.y) / 3.0;
    Some((p.extend(1.0), wq.extend(weight)))
}

const fn bezier_3rd_basis(n: usize, u: f64) -> [f64; 4] {
    let _1subu = 1.0 - u;
    match n {
        0 => [
            _1subu * _1subu * _1subu,
            3.0 * _1subu * _1subu * u,
            3.0 * _1subu * u * u,
            u * u * u,
        ],
        1 => [
            -3.0 * _1subu * _1subu,
            3.0 * _1subu * (1.0 - 3.0 * u),
            3.0 * u * (2.0 - 3.0 * u),
            3.0 * u * u,
        ],
        2 => [
            6.0 * _1subu,
            -6.0 * (2.0 - 3.0 * u),
            6.0 * (1.0 - 3.0 * u),
            6.0 * u,
        ],
        3 => [-6.0, 18.0, -18.0, 6.0],
        _ => [0.0; 4],
    }
}

// Differentiate the rational cubic's endpoint and tangent controls along v.
fn first_section_ders(
    surface: &impl ParametricSurface3D,
    uv: [Vector2; 3],
    b: [Vector2; 2],
    w: [f64; 2],
) -> [[Vector4; 2]; 2] {
    let s = surface.ders(2, uv[0].x, uv[0].y);
    let p = s[0][0];
    let dp = s[1][0] * uv[1].x + s[0][1] * uv[1].y;
    let ddp = s[2][0] * uv[1].x.powi(2)
        + s[1][1] * (2. * uv[1].x * uv[1].y)
        + s[0][2] * uv[1].y.powi(2)
        + s[1][0] * uv[2].x
        + s[0][1] * uv[2].y;
    let normalize = |x: Vector3, dx: Vector3| {
        let length = x.magnitude();
        let unit = x / length;
        (unit, (dx - unit * unit.dot(dx)) / length)
    };
    let (t, dt) = normalize(dp, ddp);
    let dn = (s[2][0] * uv[1].x + s[1][1] * uv[1].y).cross(s[0][1])
        + s[1][0].cross(s[1][1] * uv[1].x + s[0][2] * uv[1].y);
    let (n, dn) = normalize(s[1][0].cross(s[0][1]), dn);
    let axis = t.cross(n);
    let daxis = dt.cross(n) + t.cross(dn);
    let q = w[0] * p + (axis * b[0].x + t * b[0].y) / 3.;
    let dq =
        w[1] * p + w[0] * dp + (daxis * b[0].x + axis * b[1].x + dt * b[0].y + t * b[1].y) / 3.;
    [
        [p.extend(1.), dp.extend(0.)],
        [q.extend(w[0]), dq.extend(w[1])],
    ]
}

mod subders {
    use super::*;
    fn composite_ders(
        surface: &SurfaceDers<Vector3>,
        uv: &CurveDers<Vector2>,
        offset: (usize, usize),
    ) -> CurveDers<Vector3> {
        let order = (surface.max_order() - offset.0 - offset.1).min(uv.max_order());
        if order > 3 {
            return match offset {
                (1, 0) => surface.uder().composite_ders(uv),
                (0, 1) => surface.vder().composite_ders(uv),
                _ => surface.composite_ders(uv),
            };
        }
        fn term<const N: usize>(
            surface: &SurfaceDers<Vector3>,
            uv: &CurveDers<Vector2>,
            offset: (usize, usize),
            indices: [usize; N],
        ) -> Vector3 {
            (0..1 << N).fold(Vector3::zero(), |sum, mut bits| {
                let (v, coefficient) = indices.iter().fold((0, 1.), |(v, coefficient), &i| {
                    let axis = bits % 2;
                    bits /= 2;
                    (v + axis, coefficient * uv[i][axis])
                });
                sum + surface[offset.0 + N - v][offset.1 + v] * coefficient
            })
        }
        let mut result = CurveDers::new(order);
        result[0] = surface[offset.0][offset.1];
        // Preserve the general composition evaluator's term and accumulation order.
        for i in 1..=order {
            let mut value = Vector3::zero() + term(surface, uv, offset, [i]);
            if i == 2 {
                value += term(surface, uv, offset, [1, 1]);
            } else if i == 3 {
                value += term(surface, uv, offset, [2, 1]) * 3.;
                value += term(surface, uv, offset, [1, 1, 1]);
            }
            result[i] = value;
        }
        result
    }
    #[test]
    fn composition_preserves_general_evaluator_bits() {
        for seed in 0..32 {
            for order in 1..=6 {
                let mut surface = SurfaceDers::new(order);
                let mut uv = CurveDers::new(order);
                let value = |i: usize| {
                    ((seed * 37 + i * 19 + 1) as f64).sin() * 10_f64.powi((seed % 9) as i32 - 4)
                };
                for i in 0..=order {
                    uv[i] = Vector2::new(value(i), value(i + 11));
                    for j in 0..=order - i {
                        surface[i][j] = Vector3::new(
                            value(i * 7 + j),
                            value(i + j * 3 + 9),
                            value(i * 5 + j + 13),
                        );
                    }
                }
                for offset in [(0, 0), (1, 0), (0, 1)] {
                    let expected = match offset {
                        (1, 0) => surface.uder().composite_ders(&uv),
                        (0, 1) => surface.vder().composite_ders(&uv),
                        _ => surface.composite_ders(&uv),
                    };
                    let actual = composite_ders(&surface, &uv, offset);
                    assert_eq!(actual.max_order(), expected.max_order());
                    for i in 0..=actual.max_order() {
                        for axis in 0..3 {
                            assert_eq!(
                                actual[i][axis].to_bits(),
                                expected[i][axis].to_bits(),
                                "seed={seed}, order={order}, offset={offset:?}, i={i}, axis={axis}"
                            );
                        }
                    }
                }
            }
        }
    }
    #[inline(always)]
    fn v_axis_ders(p_ders: &CurveDers<Vector3>) -> CurveDers<Vector3> {
        let p_derders = p_ders.der();
        let homog_ders = p_derders.element_wise_ders(&p_derders.abs_ders(), Vector3::extend);
        homog_ders.rat_ders()
    }
    #[inline(always)]
    fn n_ders(s_ders: &SurfaceDers<Vector3>, uv_ders: &CurveDers<Vector2>) -> CurveDers<Vector3> {
        let uders = composite_ders(s_ders, uv_ders, (1, 0));
        let vders = composite_ders(s_ders, uv_ders, (0, 1));
        let lnders = uders.combinatorial_ders(&vders, Vector3::cross);
        let homog = lnders.element_wise_ders(&lnders.abs_ders(), Vector3::extend);
        homog.rat_ders()
    }
    #[inline(always)]
    fn wq_ders(
        w_ders: &CurveDers<f64>,
        p_ders: &CurveDers<Vector3>,
        b_ders: &CurveDers<Vector2>,
        n_ders: &CurveDers<Vector3>,
    ) -> CurveDers<Vector3> {
        use std::ops::Add;
        let v_axis_ders = v_axis_ders(p_ders);
        let u_axis_ders = v_axis_ders.combinatorial_ders(n_ders, Vector3::cross);
        let wp_ders = w_ders.combinatorial_ders(p_ders, |w, p| w * p);
        let aders = b_ders.combinatorial_ders(&u_axis_ders, |v, p| v[0] * p) / 3.0;
        let bders = b_ders.combinatorial_ders(&v_axis_ders, |v, p| v[1] * p) / 3.0;
        wp_ders
            .element_wise_ders(&aders, Add::add)
            .element_wise_ders(&bders, Add::add)
    }
    #[inline(always)]
    fn lift_p_ders(p_ders: &CurveDers<Vector3>) -> CurveDers<Vector4> {
        let mut w_ders = CurveDers::<f64>::new(p_ders.max_order());
        w_ders[0] = 1.0;
        p_ders.element_wise_ders(&w_ders, Vector3::extend)
    }
    #[inline(always)]
    pub fn control_points_ders(
        s_ders: &SurfaceDers<Vector3>,
        uv_ders: &CurveDers<Vector2>,
        b_ders: &CurveDers<Vector2>,
        w_ders: &CurveDers<f64>,
    ) -> (CurveDers<Vector4>, CurveDers<Vector4>) {
        let p_ders = composite_ders(s_ders, uv_ders, (0, 0));
        let lift_p_ders = lift_p_ders(&p_ders);
        let wq_ders = wq_ders(w_ders, &p_ders, b_ders, &n_ders(s_ders, uv_ders));
        let lift_q_ders = wq_ders.element_wise_ders(w_ders, |x, y| x.extend(y));
        (lift_p_ders, lift_q_ders)
    }
}

impl<S0, S1> ParametricSurface for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
    type Point = Point3;
    type Vector = Vector3;
    fn ders(&self, max_order: usize, u: f64, v: f64) -> SurfaceDers<Vector3> {
        if max_order == 1 {
            return self.first_ders(u, v);
        }
        let degree = self.vdegree();
        let [mut uv0_ders, mut uv1_ders, mut b0_ders, mut b1_ders] =
            [CurveDers::<Vector2>::new(max_order + 1); 4];
        let mut w_ders = CurveDers::<f64>::new(max_order + 1);
        (0..=max_order + 1).for_each(|order| {
            let basis = self.knot_vec.bspline_basis_functions(degree, order, v);
            let start = basis.base();
            let basis = basis.as_slice();
            uv0_ders[order] = basis
                .iter()
                .zip(&self.side_control_points0[start..])
                .map(pmul)
                .sum();
            uv1_ders[order] = basis
                .iter()
                .zip(&self.side_control_points1[start..])
                .map(pmul)
                .sum();
            b0_ders[order] = basis
                .iter()
                .zip(&self.tangent_vecs0[start..])
                .map(tmul)
                .sum();
            b1_ders[order] = basis
                .iter()
                .zip(&self.tangent_vecs1[start..])
                .map(tmul)
                .sum();
            w_ders[order] = basis.iter().zip(&self.weights[start..]).map(tmul).sum();
        });
        let Vector2 { x: u0, y: v0 } = uv0_ders[0];
        let s0_ders = self.surface0.ders(max_order + 1, u0, v0);
        let Vector2 { x: u1, y: v1 } = uv1_ders[0];
        let s1_ders = self.surface1.ders(max_order + 1, u1, v1);

        let (lift_p0_ders, lift_q0_ders) =
            subders::control_points_ders(&s0_ders, &uv0_ders, &b0_ders, &w_ders);
        let (lift_p1_ders, lift_q1_ders) =
            subders::control_points_ders(&s1_ders, &uv1_ders, &b1_ders, &w_ders);

        let mut homog_ders = SurfaceDers::<Vector4>::new(max_order);
        homog_ders.slice_iter_mut().enumerate().for_each(|(m, o)| {
            o.iter_mut().enumerate().for_each(|(n, o)| {
                let basis = bezier_3rd_basis(m, u);
                *o = lift_p0_ders[n] * basis[0]
                    + lift_q0_ders[n] * basis[1]
                    + lift_q1_ders[n] * basis[2]
                    + lift_p1_ders[n] * basis[3];
            });
        });
        homog_ders.rat_ders()
    }
    fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Self::Vector {
        self.ders(m + n, u, v)[m][n]
    }
    fn subs(&self, u: f64, v: f64) -> Point3 { self.try_subs(u, v).expect("unresolved contact") }
    fn try_subs(&self, u: f64, v: f64) -> Option<Point3> {
        let [pt0, pt1, pt2, pt3] = self.section_control_points(v)?;
        let b = bezier_3rd_basis(0, u);
        let point = b[0] * pt0 + b[1] * pt1 + b[2] * pt2 + b[3] * pt3;
        Some(Point3::from_homogeneous(point))
    }
    fn is_resolved(&self, _: f64, v: f64) -> bool {
        let basis = (self.knot_vec).bspline_basis_functions(self.vdegree(), 0, v);
        let contact = |points: &[Point2]| -> (f64, f64) {
            let poles = basis.as_slice().iter().zip(&points[basis.base()..]);
            poles.map(pmul).sum::<Vector2>().into()
        };
        let (u0, v0) = contact(&self.side_control_points0);
        let (u1, v1) = contact(&self.side_control_points1);
        self.surface0.is_resolved(u0, v0) && self.surface1.is_resolved(u1, v1)
    }
    fn uder(&self, u: f64, v: f64) -> Self::Vector { self.der_mn(1, 0, u, v) }
    fn vder(&self, u: f64, v: f64) -> Self::Vector { self.der_mn(0, 1, u, v) }
    fn uuder(&self, u: f64, v: f64) -> Self::Vector { self.der_mn(2, 0, u, v) }
    fn uvder(&self, u: f64, v: f64) -> Self::Vector { self.der_mn(1, 1, u, v) }
    fn vvder(&self, u: f64, v: f64) -> Self::Vector { self.der_mn(0, 2, u, v) }
    fn parameter_range(&self) -> (ParameterRange, ParameterRange) {
        use std::ops::Bound::*;
        let (a, b) = (self.knot_vec[0], *self.knot_vec.last().unwrap());
        ((Included(0.0), Included(1.0)), (Included(a), Included(b)))
    }
}

impl<S0, S1> BoundedSurface for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
}

impl<S0, S1> ParametricSurface3D for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
    fn normal(&self, u: f64, v: f64) -> Vector3 {
        let ders = self.ders(1, u, v);
        ders[1][0].cross(ders[0][1]).normalize()
    }
}

impl<S0, S1> ParameterDivision2D for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        algo::surface::parameter_division(self, range, tol)
    }
    fn try_parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        algo::surface::try_parameter_division(self, range, tol)
    }
}

impl<S0: ParametricSurface3D, S1: ParametricSurface3D> ApproxFilletSurface<S0, S1> {
    fn first_ders(&self, u: f64, v: f64) -> SurfaceDers<Vector3> {
        let basis = std::array::from_fn::<_, 3, _>(|order| {
            self.knot_vec
                .bspline_basis_functions(self.vdegree(), order, v)
        });
        let weight = std::array::from_fn::<_, 2, _>(|order| {
            let b = &basis[order];
            b.as_slice()
                .iter()
                .zip(&self.weights[b.base()..])
                .map(tmul)
                .sum::<f64>()
        });
        let section = |points: &[Point2], tangents: &[Vector2]| {
            let uv = std::array::from_fn::<_, 3, _>(|order| {
                let b = &basis[order];
                b.as_slice()
                    .iter()
                    .zip(&points[b.base()..])
                    .map(pmul)
                    .sum::<Vector2>()
            });
            let tangent = std::array::from_fn::<_, 2, _>(|order| {
                let b = &basis[order];
                b.as_slice()
                    .iter()
                    .zip(&tangents[b.base()..])
                    .map(tmul)
                    .sum::<Vector2>()
            });
            (uv, tangent)
        };
        let (uv0, b0) = section(&self.side_control_points0, &self.tangent_vecs0);
        let (uv1, b1) = section(&self.side_control_points1, &self.tangent_vecs1);
        let [p0, q0] = first_section_ders(&self.surface0, uv0, b0, weight);
        let [p1, q1] = first_section_ders(&self.surface1, uv1, b1, weight);
        let controls = [p0, q0, q1, p1];
        let b = bezier_3rd_basis(0, u);
        let db = bezier_3rd_basis(1, u);
        let h: Vector4 = (0..4).map(|i| controls[i][0] * b[i]).sum();
        let hu: Vector4 = (0..4).map(|i| controls[i][0] * db[i]).sum();
        let hv: Vector4 = (0..4).map(|i| controls[i][1] * b[i]).sum();
        let p = h.truncate() / h.w;
        let mut result = SurfaceDers::new(1);
        result[0][0] = p;
        result[1][0] = (hu.truncate() - p * hu.w) / h.w;
        result[0][1] = (hv.truncate() - p * hv.w) / h.w;
        result
    }

    fn presearch(&self, point: Point3, range: ((f64, f64), (f64, f64))) -> (f64, f64) {
        let temporary;
        let grid = if range == self.range_tuple() {
            self.search_grid
                .get_or_init(|| self.make_search_grid(range))
        } else {
            temporary = self.make_search_grid(range);
            &temporary
        };
        let mut result = (range.0 .0, range.1 .0);
        let mut distance = f64::INFINITY;
        for &(u, v, candidate) in grid {
            let d = candidate.distance2(point);
            if d < distance {
                distance = d;
                result = (u, v);
            }
        }
        result
    }

    fn make_search_grid(
        &self,
        ((u0, u1), (v0, v1)): ((f64, f64), (f64, f64)),
    ) -> Vec<(f64, f64, Point3)> {
        // All u samples at a given v share the same rational Bezier cross-section.
        let sections: Vec<_> = (0..=PRESEARCH_DIVISION)
            .map(|j| {
                let q = j as f64 / PRESEARCH_DIVISION as f64;
                v0 * (1.0 - q) + v1 * q
            })
            .filter_map(|v| Some((v, self.section_control_points(v)?)))
            .collect();
        let mut result = Vec::with_capacity((PRESEARCH_DIVISION + 1).pow(2));
        for i in 0..=PRESEARCH_DIVISION {
            let p = i as f64 / PRESEARCH_DIVISION as f64;
            let u = u0 * (1.0 - p) + u1 * p;
            let b = bezier_3rd_basis(0, u);
            for &(v, [p0, p1, p2, p3]) in &sections {
                let candidate =
                    Point3::from_homogeneous(b[0] * p0 + b[1] * p1 + b[2] * p2 + b[3] * p3);
                result.push((u, v, candidate));
            }
        }
        result
    }
}

impl<S0, S1> SearchParameter<D2> for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
    type Point = Point3;
    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let hint = match hint.into() {
            SPHint2D::Parameter(x, y) => (x, y),
            SPHint2D::Range(range0, range1) => self.presearch(point, (range0, range1)),
            SPHint2D::None => self.presearch(point, self.range_tuple()),
        };
        algo::surface::search_parameter(self, point, hint, trials)
    }
}

impl<S0, S1> SearchNearestParameter<D2> for ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D,
    S1: ParametricSurface3D,
{
    type Point = Point3;
    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let hint = match hint.into() {
            SPHint2D::Parameter(x, y) => (x, y),
            SPHint2D::Range(range0, range1) => self.presearch(point, (range0, range1)),
            SPHint2D::None => self.presearch(point, self.range_tuple()),
        };
        algo::surface::search_nearest_parameter(self, point, hint, trials)
    }
}

impl<S0, S1> From<ApproxFilletSurface<S0, S1>> for ApproxFilletSurface<Box<S0>, Box<S1>> {
    fn from(
        ApproxFilletSurface {
            search_grid,
            knot_vec,
            surface0,
            side_control_points0,
            tangent_vecs0,
            surface1,
            side_control_points1,
            tangent_vecs1,
            weights,
        }: ApproxFilletSurface<S0, S1>,
    ) -> Self {
        Self {
            search_grid,
            knot_vec,
            surface0: Box::new(surface0),
            side_control_points0,
            tangent_vecs0,
            surface1: Box::new(surface1),
            side_control_points1,
            tangent_vecs1,
            weights,
        }
    }
}

impl<S0, S1> ApproxFilletSurface<S0, S1>
where
    S0: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
    S1: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
{
    /// approx fillet by `ApproxFilletSurface`.
    /// Returns `None` if a contact-circle solve or tangent frame fails, including at
    /// adaptively inserted samples. Collapsed contact curves require a different patch topology.
    pub fn approx_rolling_ball_fillet<C, R>(
        fillet_surface: &RbfSurface<C, S0, S1, R>,
        edge_parameter_range: (f64, f64),
        tol: f64,
    ) -> Option<Self>
    where
        C: ParametricCurve3D,
        R: ScalarFunctionD1,
    {
        Self::approx_contact_circles(
            fillet_surface.surface0(),
            fillet_surface.surface1(),
            edge_parameter_range,
            tol,
            |v| fillet_surface.contact_circle(v),
        )
    }

    /// Fits rolling-ball sections on fixed supports, including sections initialized
    /// by continuing contacts from an adjacent support patch. Failed or collapsed
    /// sections return `None`; the same adaptive fitting tolerance applies. So do a tolerance
    /// the sections cannot resolve and a parameter range too narrow to subdivide.
    pub fn approx_contact_circles(
        surface0: &S0,
        surface1: &S1,
        edge_parameter_range: (f64, f64),
        tol: f64,
        mut solve: impl FnMut(f64) -> Option<ContactCircle>,
    ) -> Option<Self> {
        let (v0, v1) = edge_parameter_range;
        if !v0.is_finite() || !v1.is_finite() || v0 >= v1 || !tol.is_finite() || tol <= 0.0 {
            return None;
        }
        let mut contact_circle = |v| {
            let cc = solve(v)?;
            (regular_contact(surface0, cc.contact_point0(), cc.center())
                && regular_contact(surface1, cc.contact_point1(), cc.center()))
            .then_some(cc)
        };
        let periodic = [
            surface0.u_period(),
            surface0.v_period(),
            surface1.u_period(),
            surface1.v_period(),
        ]
        .iter()
        .any(Option::is_some);
        // Quarter stations disambiguate a complete turn before fitting periodic contacts.
        let divisions = if periodic { 4 } else { 2 };
        let mut ccs = (0..=divisions)
            .map(|i| {
                let v = if i == divisions {
                    v1
                } else {
                    v0 + (v1 - v0) * i as f64 / divisions as f64
                };
                Some((v, contact_circle(v)?))
            })
            .collect::<Option<Vec<_>>>()?;

        for _i in 0..16 {
            // The section frame differentiates the contact curve once. Quartic
            // interpolation therefore keeps the fillet C2 at its internal knots.
            let degree = 4.min(ccs.len() - 1);
            let mut vec = Vec::with_capacity(ccs.len() + degree + 1);
            vec.extend(std::iter::repeat_n(v0, degree + 1));
            vec.extend(ccs[1..ccs.len() - 1].windows(degree).map(|samples| {
                let base = samples[0].0;
                base + samples
                    .iter()
                    .map(|sample| (sample.0 - base) / degree as f64)
                    .sum::<f64>()
            }));
            vec.extend(std::iter::repeat_n(v1, degree + 1));
            let knot_vec = KnotVec::try_from(vec).ok()?;

            let make_uv0 = move |&(v, cc): &(f64, ContactCircle)| (v, cc.contact_point0().uv);
            let uv0s = continuous_parameters(surface0, ccs.iter().map(make_uv0));
            let parameter_curve0 = BSplineCurve::try_interpole(knot_vec.clone(), uv0s).ok()?;
            let pcurve0 = PCurve::new(&parameter_curve0, surface0);

            let make_uv1 = move |&(v, cc): &(f64, ContactCircle)| (v, cc.contact_point1().uv);
            let uv1s = continuous_parameters(surface1, ccs.iter().map(make_uv1));
            let parameter_curve1 = BSplineCurve::try_interpole(knot_vec.clone(), uv1s).ok()?;
            let pcurve1 = PCurve::new(&parameter_curve1, surface1);

            let mut raw_tangent_vecs0 = Vec::new();
            let mut raw_tangent_vecs1 = Vec::new();
            let mut raw_weights = Vec::new();
            for &(v, cc) in &ccs {
                let mut nurbs: NurbsCurve<Vector4> = cc.to_same_geometry();
                nurbs.elevate_degree();
                raw_weights.push((v, Point1::new(nurbs.control_point(1).w)));

                let der0 = nurbs.der(0.0);
                let cder0 = pcurve0.der(v).normalize();
                let uv0 = cc.contact_point0().uv;
                let n0 = surface0.normal(uv0.x, uv0.y);
                let handle0 = cder0.cross(n0);
                let mat0 = Matrix3::from_cols(handle0, cder0, n0);
                let vec0 = mat0.invert()? * der0;
                if (0..3).any(|i| !vec0[i].is_finite()) {
                    return None;
                }
                raw_tangent_vecs0.push((v, vec0.truncate()));

                let der1 = -nurbs.der(1.0);
                let cder1 = pcurve1.der(v).normalize();
                let uv1 = cc.contact_point1().uv;
                let n1 = surface1.normal(uv1.x, uv1.y);
                let handle1 = cder1.cross(n1);
                let mat1 = Matrix3::from_cols(handle1, cder1, n1);
                let vec1 = mat1.invert()? * der1;
                if (0..3).any(|i| !vec1[i].is_finite()) {
                    return None;
                }
                raw_tangent_vecs1.push((v, vec1.truncate()));
            }

            let tangent_curve0 =
                BSplineCurve::try_interpole(knot_vec.clone(), raw_tangent_vecs0).ok()?;
            let tangent_curve1 =
                BSplineCurve::try_interpole(knot_vec.clone(), raw_tangent_vecs1).ok()?;
            let weights_curve = BSplineCurve::try_interpole(knot_vec.clone(), raw_weights).ok()?;
            let weights_points = weights_curve.destruct().1;
            let weights = weights_points.into_iter().map(|x| x.x).collect();

            let approx = ApproxFilletSurface {
                search_grid: Default::default(),
                knot_vec,
                surface0,
                side_control_points0: parameter_curve0.destruct().1,
                tangent_vecs0: tangent_curve0.destruct().1,
                surface1,
                side_control_points1: parameter_curve1.destruct().1,
                tangent_vecs1: tangent_curve1.destruct().1,
                weights,
            };
            let mut added_ccs = Vec::new();
            for pair in ccs.windows(2) {
                let v = (pair[0].0 + pair[1].0) / 2.0;
                let cc = contact_circle(v)?;
                let within_tolerance = |t: f64| approx.subs(t, v).distance2(cc.subs(t)) < tol * tol;
                if ![0.0, 0.5, 1.0].into_iter().all(within_tolerance) {
                    added_ccs.push((v, cc));
                }
            }
            if added_ccs.is_empty() {
                return Some(Self {
                    search_grid: approx.search_grid,
                    knot_vec: approx.knot_vec,
                    surface0: S0::clone(approx.surface0),
                    side_control_points0: approx.side_control_points0,
                    tangent_vecs0: approx.tangent_vecs0,
                    surface1: S1::clone(approx.surface1),
                    side_control_points1: approx.side_control_points1,
                    tangent_vecs1: approx.tangent_vecs1,
                    weights: approx.weights,
                });
            }
            if ccs.len() + added_ccs.len() > MAX_FITTED_SECTIONS {
                return None;
            }
            ccs.extend(added_ccs);
            ccs.sort_by(|(x, _), (y, _)| x.partial_cmp(y).unwrap());
        }

        None
    }
}

fn continuous_parameters(
    surface: &impl ParametricSurface,
    samples: impl IntoIterator<Item = (f64, Point2)>,
) -> Vec<(f64, Point2)> {
    let periods = [surface.u_period(), surface.v_period()];
    let mut previous: Option<Point2> = None;
    samples
        .into_iter()
        .map(|(t, mut point)| {
            if let Some(reference) = previous {
                for (i, period) in periods.into_iter().enumerate() {
                    if let Some(period) = period.filter(|p| p.is_finite() && *p > 0.) {
                        point[i] += ((reference[i] - point[i]) / period).round() * period;
                    }
                }
            }
            previous = Some(point);
            (t, point)
        })
        .collect()
}

fn regular_contact(
    surface: &impl ParametricSurface3D,
    contact: ContactPoint,
    center: Point3,
) -> bool {
    let (u, v) = contact.uv.into();
    let radius = (center - contact.point).dot(surface.normal(u, v));
    let (du, dv) = (surface.uder(u, v), surface.vder(u, v));
    let offset_du = du + radius * surface.normal_uder(u, v);
    let offset_dv = dv + radius * surface.normal_vder(u, v);
    // Check the converged contact, not intermediate Newton iterates, which may cross a fold.
    let orientation = offset_du.cross(offset_dv).dot(du.cross(dv));
    orientation.is_finite() && orientation > 0.0
}

impl<S0: PartialEq, S1: PartialEq> PartialEq for ApproxFilletSurface<S0, S1> {
    fn eq(&self, other: &Self) -> bool {
        self.knot_vec == other.knot_vec
            && self.surface0 == other.surface0
            && self.surface1 == other.surface1
            && self.side_control_points0 == other.side_control_points0
            && self.side_control_points1 == other.side_control_points1
            && self.tangent_vecs0 == other.tangent_vecs0
            && self.tangent_vecs1 == other.tangent_vecs1
            && self.weights == other.weights
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::{prelude::*, property_test};

    #[test]
    fn approximation_crosses_periodic_support_seams() {
        use std::f64::consts::TAU;
        for (start, end) in [(5.8, 6.9), (-0.4, 0.6), (0., TAU)] {
            for transform in [
                Matrix4::identity(),
                Matrix4::from_translation(Vector3::new(13., -7., 23.))
                    * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73)),
            ] {
                let plane = Plane::new(
                    Point3::new(0., 0., 8.),
                    Point3::new(1., 0., 8.),
                    Point3::new(0., 1., 8.),
                )
                .transformed(transform);
                let mut cone = Processor::new(RevolutedCurve::by_revolution(
                    Line(Point3::new(5., 0., 0.), Point3::new(3., 0., 8.)),
                    Point3::origin(),
                    Vector3::unit_z(),
                ))
                .transformed(transform);
                cone.invert();
                let curve = Processor::with_transform(
                    TrimmedCurve::new(UnitCircle::<Point3>::new(), (start, end)),
                    transform
                        * Matrix4::from_translation(Vector3::new(0., 0., 8.))
                        * Matrix4::from_nonuniform_scale(3., 3., 1.),
                );
                let fillet = RbfSurface::new(curve, plane, cone, 0.5);
                let approx =
                    ApproxFilletSurface::approx_rolling_ball_fillet(&fillet, (start, end), 0.0001)
                        .unwrap_or_else(|| panic!("support seam in {start}..{end}"));
                for i in 0..=64 {
                    let v = start + (end - start) * i as f64 / 64.;
                    let exact = fillet.contact_circle(v).unwrap();
                    let exact_curve: NurbsCurve<Vector4> = exact.to_same_geometry();
                    for j in 0..=8 {
                        let u = j as f64 / 8.;
                        let point = approx.subs(u, v);
                        let parameter = exact_curve
                            .search_nearest_parameter(point, None, 100)
                            .unwrap()
                            .clamp(0., 1.);
                        assert!(point.distance(exact_curve.subs(parameter)) < 0.0001);
                    }
                }
            }
        }
    }

    #[test]
    fn normalize_longitudinal_parameters_preserves_geometry() {
        let original = ApproxFilletSurface {
            search_grid: Default::default(),
            knot_vec: KnotVec::bezier_knot(2),
            surface0: Plane::xy(),
            side_control_points0: vec![(-1., 0.).into(), (-2., 0.25).into(), (-1., 1.).into()],
            tangent_vecs0: vec![(f64::sqrt(2.0), 0.).into(); 3],
            surface1: Plane::yz(),
            side_control_points1: vec![(0., -1.).into(), (0.25, -2.).into(), (1., -1.).into()],
            tangent_vecs1: vec![(-f64::sqrt(2.0), 0.).into(); 3],
            weights: vec![(1. + f64::sqrt(2.0)) / 3.; 3],
        };
        for (scale, offset) in [(1e-9, -3e-9), (1e9, -3e9), (0.125, 8.)] {
            let mut surface = original.clone();
            surface.knot_vec.transform(scale, offset);
            surface.try_vknot_normalize().unwrap();
            assert_eq!(surface.range_tuple(), ((0., 1.), (0., 1.)));
            for u in [0., 0.3, 0.7, 1.] {
                for v in [0., 0.3, 0.7, 1.] {
                    assert_near!(surface.subs(u, v), original.subs(u, v));
                    assert_near!(surface.ders(2, u, v), original.ders(2, u, v));
                }
            }
        }
        let mut nan = KnotVec::bezier_knot(2);
        nan.translate(f64::NAN);
        for knots in [
            KnotVec::new(),
            vec![1.; 6].into(),
            vec![-f64::MAX, f64::MAX].into(),
            nan,
        ] {
            let mut surface = original.clone();
            surface.knot_vec = knots;
            let before: Vec<_> = surface.vknot_vec().iter().map(|x| x.to_bits()).collect();
            assert!(surface.try_vknot_normalize().is_none());
            assert_eq!(
                surface
                    .vknot_vec()
                    .iter()
                    .map(|x| x.to_bits())
                    .collect::<Vec<_>>(),
                before
            );
        }
    }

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
            self.1.set(self.1.get() + 1);
            self.0.der_mn(m, n, u, v)
        }
    }
    impl ParametricSurface3D for CountedPlane {}

    #[test]
    fn a_contact_without_a_point_leaves_no_point_on_the_blend() {
        let at = |x: f64| Point3::new(x, 0., 0.);
        let level = Plane::xy();
        for stop in [false, true] {
            // The corner from x = 0 to 1, where the edge of the wall misses its points from 0.4 to 0.7.
            let (start, end) = if stop { (0.5, 0.5) } else { (0.4, 0.7) };
            let knots = KnotVec::from(vec![0., 0., 0.4, 0.7, 1., 1.]);
            let leader = BSplineCurve::new(knots, vec![at(0.), at(start), at(end), at(1.)]);
            let edge = IntersectionCurve::new(level, Plane::zx(), leader);
            let wall = ExtrudedCurve::by_extrusion(edge, Vector3::unit_z());
            let surface = ApproxFilletSurface {
                search_grid: Default::default(),
                knot_vec: KnotVec::bezier_knot(1),
                surface0: wall,
                side_control_points0: vec![(0., 1.).into(), (1., 1.).into()],
                tangent_vecs0: vec![(f64::sqrt(2.), 0.).into(); 2],
                surface1: level,
                side_control_points1: vec![(0., 1.).into(), (1., 1.).into()],
                tangent_vecs1: vec![(-f64::sqrt(2.), 0.).into(); 2],
                weights: vec![(1. + f64::sqrt(2.)) / 3.; 2],
            };
            for i in 0..20 {
                let v = (i as f64 + 0.5) / 20.;
                let resolved = !(stop && 0.4 < v && v < 0.7);
                assert_eq!(surface.is_resolved(0.3, v), resolved);
                assert_eq!(surface.try_subs(0.3, v).is_some(), resolved);
                if resolved {
                    let point = surface.subs(0.3, v);
                    assert!(surface.normal(0.3, v).magnitude().near(&1.));
                    let (u, w) = surface.search_parameter(point, None, 100).unwrap();
                    assert_near!(surface.subs(u, w), point);
                }
            }
            let inside = ((0., 1.), (0.45, 0.65));
            let corner = surface.subs(0., 0.);
            let found = surface.search_nearest_parameter(corner, inside, 100);
            assert_eq!(found.is_none(), stop);
            let division = surface.try_parameter_division(((0., 1.), (0., 1.)), 0.01);
            assert_eq!(division.is_none(), stop);
        }
    }

    #[test]
    fn search_reuses_grid_across_clones() {
        let calls = std::rc::Rc::new(std::cell::Cell::new(0));
        let surface = ApproxFilletSurface {
            search_grid: Default::default(),
            knot_vec: KnotVec::bezier_knot(1),
            surface0: CountedPlane(Plane::xy(), calls.clone()),
            side_control_points0: vec![(-1.0, 0.0).into(), (-1.0, 1.0).into()],
            tangent_vecs0: vec![(f64::sqrt(2.0), 0.0).into(); 2],
            surface1: CountedPlane(Plane::yz(), calls.clone()),
            side_control_points1: vec![(0.0, -1.0).into(), (1.0, -1.0).into()],
            tangent_vecs1: vec![(-f64::sqrt(2.0), 0.0).into(); 2],
            weights: vec![(1.0 + f64::sqrt(2.0)) / 3.0; 2],
        };
        let point = surface.subs(0.4, 0.6);
        let expected = surface.presearch(point, surface.range_tuple());
        calls.set(0);
        assert_eq!(
            surface.clone().presearch(point, surface.range_tuple()),
            expected
        );
        assert_eq!(
            calls.get(),
            0,
            "unchanged clones must reuse the search grid"
        );
        let mut normalized = surface.clone();
        normalized.knot_vec = KnotVec::from(vec![2., 2., 4., 4.]);
        normalized.search_grid = Default::default();
        normalized.presearch(point, normalized.range_tuple());
        normalized.try_vknot_normalize().unwrap();
        calls.set(0);
        assert_eq!(
            normalized.presearch(point, normalized.range_tuple()),
            expected
        );
        assert!(
            calls.get() > 0,
            "normalization must invalidate the parameter grid"
        );
        calls.set(0);
        assert_eq!(surface.presearch(point, surface.range_tuple()), expected);
        assert_eq!(
            calls.get(),
            0,
            "normalization must not invalidate other clones"
        );
    }

    #[test]
    fn search_reuses_cross_sections() {
        let calls = std::rc::Rc::new(std::cell::Cell::new(0));
        let surface = ApproxFilletSurface {
            search_grid: Default::default(),
            knot_vec: KnotVec::bezier_knot(1),
            surface0: CountedPlane(Plane::xy(), calls.clone()),
            side_control_points0: vec![(-1.0, 0.0).into(), (-1.0, 1.0).into()],
            tangent_vecs0: vec![(f64::sqrt(2.0), 0.0).into(); 2],
            surface1: CountedPlane(Plane::yz(), calls.clone()),
            side_control_points1: vec![(0.0, -1.0).into(), (1.0, -1.0).into()],
            tangent_vecs1: vec![(-f64::sqrt(2.0), 0.0).into(); 2],
            weights: vec![(1.0 + f64::sqrt(2.0)) / 3.0; 2],
        };
        let point = surface.subs(0.4, 0.6);
        for nearest in [false, true] {
            calls.set(0);
            let (u, v) = if nearest {
                surface.search_nearest_parameter(point, None, 100)
            } else {
                surface.search_parameter(point, None, 100)
            }
            .unwrap();
            let count = calls.get();
            assert_near!(surface.subs(u, v), point);
            assert!(count < 1000, "repeated support evaluations: {count}");
        }
    }

    #[test]
    fn first_derivatives_match_general_evaluator() {
        let fillet = RbfSurface::new(
            Processor::with_transform(
                UnitCircle::<Point3>::new(),
                Matrix4::from_scale(300_f64.sqrt()),
            ),
            Sphere::new(Point3::new(0., 0., 10.), 20.),
            Sphere::new(Point3::new(0., 0., -10.), 20.),
            10.,
        );
        let surface =
            ApproxFilletSurface::approx_rolling_ball_fillet(&fillet, (0.3, 5.7), 0.001).unwrap();
        for u in [0., 0.13, 0.5, 0.87, 1.] {
            for v in (0..=32).map(|i| 0.3 + 5.4 * i as f64 / 32.) {
                let fast = surface.ders(1, u, v);
                let general = surface.ders(2, u, v);
                for (m, n) in [(0, 0), (1, 0), (0, 1)] {
                    assert!(
                        (fast[m][n] - general[m][n]).magnitude()
                            < 1e-10 * general[m][n].magnitude().max(1.)
                    );
                }
            }
        }
    }

    #[test]
    fn first_derivatives_match_curved_supports_and_rescaled_domains() {
        let mut asymmetric = curved_support_fixture();
        asymmetric.surface1.transform_by(
            Matrix4::from_translation(Vector3::new(0.3, -0.2, 0.4))
                * Matrix4::from_nonuniform_scale(1.3, 0.8, 1.7),
        );
        asymmetric.weights = vec![0.6, 2.3, 1.2];
        let mut transformed = asymmetric.clone();
        let transform = Matrix4::from_translation(Vector3::new(13., -7., 23.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
        transformed.surface0.transform_by(transform);
        transformed.surface1.transform_by(transform);
        let mut reversed = transformed.clone();
        reversed.surface0.invert();
        reversed.surface1.invert();
        for original in [curved_support_fixture(), asymmetric, transformed, reversed] {
            for (scale, offset) in [(1., 0.), (1e-9, -3e-9), (1e9, -3e9)] {
                let mut surface = original.clone();
                surface.knot_vec.transform(scale, offset);
                for u in [0., 0.13, 0.5, 0.87, 1.] {
                    for v in [0., 0.17, 0.5, 0.79, 1.] {
                        let parameter = offset + scale * v;
                        let fast = surface.ders(1, u, parameter);
                        let general = surface.ders(2, u, parameter);
                        let reference = original.ders(2, u, v);
                        for (m, n) in [(0, 0), (1, 0), (0, 1)] {
                            // Compare derivatives in the original domain's units, including
                            // tiny derivatives on large domains (no absolute-tolerance escape).
                            let factor = if n == 1 { scale } else { 1. };
                            let actual = fast[m][n] * factor;
                            for expected in [general[m][n] * factor, reference[m][n]] {
                                assert!(
                                    (actual - expected).magnitude()
                                        < 1e-10 * expected.magnitude().max(1.),
                                    "u={u}, v={v}, scale={scale}, derivative=({m},{n})"
                                );
                            }
                        }
                        if u > 0. && u < 1. && v > 0. && v < 1. {
                            let h = 1e-5;
                            let du = (surface.subs(u + h, parameter)
                                - surface.subs(u - h, parameter))
                                / (2. * h);
                            let dv = (surface.subs(u, parameter + scale * h)
                                - surface.subs(u, parameter - scale * h))
                                / (2. * h);
                            for (actual, expected) in [(fast[1][0], du), (fast[0][1] * scale, dv)] {
                                assert!(
                                    (actual - expected).magnitude()
                                        < 1e-7 * expected.magnitude().max(1.)
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn section_evaluation_matches_general_evaluator() {
        let fillet = RbfSurface::new(
            Processor::with_transform(
                UnitCircle::<Point3>::new(),
                Matrix4::from_scale(300_f64.sqrt()),
            ),
            Sphere::new(Point3::new(0., 0., 10.), 20.),
            Sphere::new(Point3::new(0., 0., -10.), 20.),
            10.,
        );
        let surface =
            ApproxFilletSurface::approx_rolling_ball_fillet(&fillet, (0.3, 5.7), 0.001).unwrap();
        for u in [0., 0.13, 0.5, 0.87, 1.] {
            for v in (0..=32).map(|i| 0.3 + 5.4 * i as f64 / 32.) {
                let fast = surface.ders(2, u, v);
                let general = surface.ders(3, u, v);
                let first = surface.ders(1, u, v);
                for (m, n) in [(0, 0), (1, 0), (0, 1)] {
                    assert!(
                        (first[m][n] - general[m][n]).magnitude()
                            < 1e-10 * general[m][n].magnitude().max(1.)
                    );
                }
                assert!((surface.subs(u, v).to_vec() - general[0][0]).magnitude() < 1e-10);
                for (m, n) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
                    assert!(
                        (fast[m][n] - general[m][n]).magnitude()
                            < 1e-10 * general[m][n].magnitude().max(1.)
                    );
                }
            }
        }
    }

    #[test]
    fn first_and_second_derivatives_match_curved_supports_and_rescaled_domains() {
        let mut asymmetric = curved_support_fixture();
        asymmetric.surface1.transform_by(
            Matrix4::from_translation(Vector3::new(0.3, -0.2, 0.4))
                * Matrix4::from_nonuniform_scale(1.3, 0.8, 1.7),
        );
        asymmetric.weights = vec![0.6, 2.3, 1.2];
        let mut transformed = asymmetric.clone();
        let transform = Matrix4::from_translation(Vector3::new(13., -7., 23.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
        transformed.surface0.transform_by(transform);
        transformed.surface1.transform_by(transform);
        let mut reversed = transformed.clone();
        reversed.surface0.invert();
        reversed.surface1.invert();
        for original in [curved_support_fixture(), asymmetric, transformed, reversed] {
            for (scale, offset) in [(1., 0.), (1e-9, -3e-9), (1e9, -3e9)] {
                let mut surface = original.clone();
                surface.knot_vec.transform(scale, offset);
                for u in [0., 0.13, 0.5, 0.87, 1.] {
                    for v in [0., 0.17, 0.5, 0.79, 1.] {
                        let parameter = offset + scale * v;
                        let fast = surface.ders(2, u, parameter);
                        let general = surface.ders(3, u, parameter);
                        let reference = original.ders(3, u, v);
                        let first = surface.ders(1, u, parameter);
                        for (m, n) in [(0, 0), (1, 0), (0, 1)] {
                            let factor = scale.powi(n as i32);
                            for expected in [general[m][n] * factor, reference[m][n]] {
                                assert!(
                                    (first[m][n] * factor - expected).magnitude()
                                        < 1e-10 * expected.magnitude().max(1.)
                                );
                            }
                        }
                        for (m, n) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
                            // Compare derivatives in the original domain's units, including
                            // tiny derivatives on large domains (no absolute-tolerance escape).
                            let factor = scale.powi(n as i32);
                            let actual = fast[m][n] * factor;
                            for expected in [general[m][n] * factor, reference[m][n]] {
                                assert!(
                                    (actual - expected).magnitude()
                                        < 1e-10 * expected.magnitude().max(1.),
                                    "u={u}, v={v}, scale={scale}, derivative=({m},{n})"
                                );
                            }
                        }
                        if u > 0. && u < 1. && v > 0. && v < 1. {
                            let h = 1e-5;
                            let du = (surface.subs(u + h, parameter)
                                - surface.subs(u - h, parameter))
                                / (2. * h);
                            let dv = (surface.subs(u, parameter + scale * h)
                                - surface.subs(u, parameter - scale * h))
                                / (2. * h);
                            for (actual, expected) in [(fast[1][0], du), (fast[0][1] * scale, dv)] {
                                assert!(
                                    (actual - expected).magnitude()
                                        < 1e-7 * expected.magnitude().max(1.)
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn presearch_matches_the_original_grid() {
        let fillet = RbfSurface::new(
            Processor::with_transform(
                UnitCircle::<Point3>::new(),
                Matrix4::from_scale(300_f64.sqrt()),
            ),
            Sphere::new(Point3::new(0.0, 0.0, 10.0), 20.0),
            Sphere::new(Point3::new(0.0, 0.0, -10.0), 20.0),
            10.0,
        );
        let surface =
            ApproxFilletSurface::approx_rolling_ball_fillet(&fillet, (0.3, 5.7), 0.001).unwrap();
        for range in [
            surface.range_tuple(),
            ((0.2, 0.8), (1.0, 4.0)),
            ((0.8, 0.2), (4.0, 1.0)),
            ((0.0, 0.0), (2.0, 2.0)),
        ] {
            for (u, v, offset) in [(0.0, 0.3, 0.0), (0.35, 2.4, 0.0), (1.0, 5.7, 0.1)] {
                let point = surface.subs(u, v) + Vector3::unit_z() * offset;
                let original = algo::surface::presearch(&surface, point, range, PRESEARCH_DIVISION);
                assert_eq!(surface.presearch(point, range), original);
                assert_eq!(
                    surface.search_parameter(point, SPHint2D::Range(range.0, range.1), 100),
                    surface.search_parameter(point, original, 100)
                );
                assert_eq!(
                    surface.search_nearest_parameter(point, SPHint2D::Range(range.0, range.1), 100),
                    surface.search_nearest_parameter(point, original, 100)
                );
            }
        }
    }

    #[test]
    fn adaptive_contact_failure_is_propagated() {
        use std::f64::consts::PI;

        #[derive(Clone)]
        struct PinchingRadius;
        impl ScalarFunctionD1 for PinchingRadius {
            fn der_n(&self, n: usize, t: f64) -> f64 {
                let frequency = 4.0 * PI;
                let offset = if n == 0 { 0.2 } else { 0.0 };
                offset
                    + 0.2 * frequency.powi(n as i32) * (frequency * t + n as f64 * PI / 2.0).cos()
            }
        }
        let fillet = RbfSurface::new(
            Line(Point3::origin(), Point3::new(1.0, 0.0, 0.0)),
            Plane::xy(),
            Plane::zx(),
            PinchingRadius,
        );
        for t in [0.0, 0.5, 1.0] {
            assert!(fillet.contact_circle(t).is_some());
        }
        assert!(fillet.contact_circle(0.25).is_none());
        assert!(
            ApproxFilletSurface::approx_rolling_ball_fillet(&fillet, (0.0, 1.0), 0.001).is_none()
        );
    }

    #[property_test]
    fn plane_cylinder(#[strategy = 0.0..=1.0] u: f64, #[strategy = 0.0..=1.0] v: f64) {
        let surface = ApproxFilletSurface {
            search_grid: Default::default(),
            knot_vec: KnotVec::bezier_knot(1),
            surface0: Plane::xy(),
            side_control_points0: vec![(-1.0, 0.0).into(), (-1.0, 1.0).into()],
            tangent_vecs0: vec![(f64::sqrt(2.0), 0.0).into(); 2],
            surface1: Plane::yz(),
            side_control_points1: vec![(0.0, -1.0).into(), (1.0, -1.0).into()],
            tangent_vecs1: vec![(-f64::sqrt(2.0), 0.0).into(); 2],
            weights: vec![(1.0 + f64::sqrt(2.0)) / 3.0; 2],
        };
        let w = 1.0 / f64::sqrt(2.0);
        let nurbs_surface = NurbsSurface::new(BSplineSurface::<Vector4>::new(
            (KnotVec::bezier_knot(2), KnotVec::bezier_knot(1)),
            vec![
                vec![(-1.0, 0.0, 0.0, 1.0).into(), (-1.0, 1.0, 0.0, 1.0).into()],
                vec![(0.0, 0.0, 0.0, w).into(), (0.0, w, 0.0, w).into()],
                vec![(0.0, 0.0, -1.0, 1.0).into(), (0.0, 1.0, -1.0, 1.0).into()],
            ],
        ));

        prop_assert_near!(surface.subs(u, v), nurbs_surface.subs(u, v));
        prop_assert_near!(surface.ders(3, u, v), nurbs_surface.ders(3, u, v));
    }

    #[derive(Clone)]
    struct CountedDerivatives<S>(S, std::rc::Rc<std::cell::Cell<usize>>);

    impl<S: ParametricSurface3D> ParametricSurface for CountedDerivatives<S> {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, u: f64, v: f64) -> Point3 { self.0.subs(u, v) }
        fn uder(&self, u: f64, v: f64) -> Vector3 { self.0.uder(u, v) }
        fn vder(&self, u: f64, v: f64) -> Vector3 { self.0.vder(u, v) }
        fn uuder(&self, u: f64, v: f64) -> Vector3 { self.0.uuder(u, v) }
        fn uvder(&self, u: f64, v: f64) -> Vector3 { self.0.uvder(u, v) }
        fn vvder(&self, u: f64, v: f64) -> Vector3 { self.0.vvder(u, v) }
        fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Vector3 {
            self.ders(m + n, u, v)[m][n]
        }
        fn ders(&self, order: usize, u: f64, v: f64) -> SurfaceDers<Vector3> {
            self.1.set(self.1.get() + 1);
            self.0.ders(order, u, v)
        }
    }

    #[test]
    fn processed_fillet_reuses_each_derivative_order_without_changing_bits() {
        let calls = std::rc::Rc::new(std::cell::Cell::new(0));
        for (scale, offset) in [(1., 0.), (1e-9, -3e-9), (1e9, -3e9)] {
            let mut surface = curved_support_fixture();
            surface.weights = vec![0.6, 2.3, 1.2];
            surface.knot_vec.transform(scale, offset);
            let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
                * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73))
                * Matrix4::from_nonuniform_scale(2.5, 0.8, 1.3);
            let mut processor =
                Processor::with_transform(CountedDerivatives(surface, calls.clone()), transform);
            for inverse in [false, true] {
                if inverse {
                    processor.invert();
                }
                for u in [0., 0.17, 0.5, 1.] {
                    for v in [0., 0.29, 0.79, 1.] {
                        let v = offset + scale * v;
                        let (u, v) = if inverse { (v, u) } else { (u, v) };
                        for order in 0..=3 {
                            calls.set(0);
                            let actual = processor.ders(order, u, v);
                            assert_eq!(
                                calls.get(),
                                order,
                                "one support batch per derivative order"
                            );
                            for m in 0..=order {
                                for n in 0..=order - m {
                                    let expected = processor.der_mn(m, n, u, v);
                                    for axis in 0..3 {
                                        assert_eq!(
                                            actual[m][n][axis].to_bits(),
                                            expected[axis].to_bits()
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    fn curved_support_fixture(
    ) -> ApproxFilletSurface<BSplineSurface<Point3>, BSplineSurface<Point3>> {
        #[rustfmt::skip]
        let surface0 = BSplineSurface::<Point3>::new(
            (KnotVec::bezier_knot(2), KnotVec::bezier_knot(2)),
            vec![
                vec![(-1.0, 0.0, 0.0).into(), (-1.0, 0.5, 0.0).into(), (-1.0, 1.0, 0.0).into()],
                vec![(-0.5, 0.0, 0.0).into(), (-0.5, 0.5, 1.0).into(), (-0.5, 1.0, 0.0).into()],
                vec![(0.0, 0.0, 0.0).into(), (0.0, 0.5, 0.0).into(), (0.0, 1.0, 0.0).into()],
            ]
        );
        #[rustfmt::skip]
        let surface1 = BSplineSurface::<Point3>::new(
            (KnotVec::bezier_knot(2), KnotVec::bezier_knot(2)),
            vec![
                vec![(0.0, 0.0, -1.0).into(), (0.0, 0.0, -0.5).into(), (0.0, 0.0, 0.0).into()],
                vec![(0.0, 0.5, -1.0).into(), (1.0, 0.5, -0.5).into(), (0.0, 0.5, 0.0).into()],
                vec![(0.0, 1.0, -1.0).into(), (0.0, 1.0, -0.5).into(), (0.0, 1.0, 0.0).into()],
            ]
        );

        ApproxFilletSurface {
            search_grid: Default::default(),
            knot_vec: KnotVec::bezier_knot(2),
            surface0,
            side_control_points0: vec![(0.8, 0.0).into(), (0.5, 0.5).into(), (0.8, 1.0).into()],
            tangent_vecs0: vec![(0.2, -0.1).into(), (0.4, 0.0).into(), (0.2, 0.1).into()],
            surface1,
            side_control_points1: vec![(0.0, 0.8).into(), (0.5, 0.5).into(), (1.0, 0.8).into()],
            tangent_vecs1: vec![(-0.2, -0.1).into(), (-0.4, 0.0).into(), (-0.2, 0.1).into()],
            weights: vec![1.0, 2.0, 1.0],
        }
    }

    #[property_test]
    fn test_ders(#[strategy = 0.0..=1.0] u: f64, #[strategy = 0.0..=1.0] v: f64) {
        let surface = curved_support_fixture();
        let (surface0, surface1) = (surface.surface0(), surface.surface1());

        let pt = surface.subs(u, v);
        let ders = surface.ders(3, u, v);
        assert_near!(pt.to_vec(), ders[0][0]);

        const EPS: f64 = 1.0e-4;

        let upders = surface.ders(2, u + EPS, v);
        let umders = surface.ders(2, u - EPS, v);
        let calc_uders = upders.element_wise_ders(&umders, |x, y| x - y) / (2.0 * EPS);
        let res_uders = ders.uder();

        let iter = res_uders
            .slice_iter()
            .flatten()
            .zip(calc_uders.slice_iter().flatten());
        for (a, b) in iter {
            prop_assert!((a - b).magnitude() < 10.0 * EPS);
        }

        let vpders = surface.ders(2, u, v + EPS);
        let vmders = surface.ders(2, u, v - EPS);
        let calc_vders = vpders.element_wise_ders(&vmders, |x, y| x - y) / (2.0 * EPS);
        let res_vders = ders.vder();

        let iter = res_vders
            .slice_iter()
            .flatten()
            .zip(calc_vders.slice_iter().flatten());
        for (a, b) in iter {
            prop_assert!((a - b).magnitude() < 10.0 * EPS);
        }

        let pt0 = surface.subs(0.0, v);
        let (u0, v0) = surface0.search_parameter(pt0, (0.5, 0.5), 100).unwrap();
        assert_near!(surface.normal(0.0, v), surface0.normal(u0, v0));

        let pt1 = surface.subs(1.0, v);
        let (u1, v1) = surface1.search_parameter(pt1, (0.5, 0.5), 100).unwrap();
        assert_near!(surface.normal(1.0, v), surface1.normal(u1, v1));
    }
}
