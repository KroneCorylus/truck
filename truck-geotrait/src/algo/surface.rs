use newton::Jacobian;

use super::*;

/// Divides the domain into equal parts, examines all the values, and returns `(u, v)` such that `surface.subs(u, v)` is closest to `point`.
/// This method is useful to get an efficient hint of `search_nearest_parameter`.
/// Values that the surface cannot resolve are left out. If that leaves none, returns the start of both
/// ranges, where the searches find nothing.
pub fn presearch<S>(
    surface: &S,
    point: S::Point,
    (urange, vrange): ((f64, f64), (f64, f64)),
    division: usize,
) -> (f64, f64)
where
    S: ParametricSurface,
    S::Point: MetricSpace<Metric = f64> + Copy,
{
    let ((u0, u1), (v0, v1)) = (urange, vrange);
    let mut res = (u0, v0);
    let mut min = f64::INFINITY;
    for i in 0..=division {
        for j in 0..=division {
            let p = i as f64 / division as f64;
            let q = j as f64 / division as f64;
            let u = u0 * (1.0 - p) + u1 * p;
            let v = v0 * (1.0 - q) + v1 * q;
            let Some(sample) = surface.try_subs(u, v) else {
                continue;
            };
            let dist = sample.distance2(point);
            if dist < min {
                min = dist;
                res = (u, v);
            }
        }
    }
    res
}

/// Chooses a seed for projecting an ordered boundary. At coincident nonperiodic
/// domain ends, use a following point away from the seam to select the branch.
/// The returned seed must still be used to invert the original first point.
/// Returns `None` when no alternative branch seed is available or needed.
pub fn boundary_search_hint<S: ParametricSurface3D>(
    surface: &S,
    points: impl IntoIterator<Item = Point3>,
    search: impl Fn(&S, Point3, Option<(f64, f64)>) -> Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    let mut points = points.into_iter();
    let first = search(surface, points.next()?, None)?;
    let (urange, vrange) = surface.try_range_tuple();
    let ranges = [urange, vrange];
    let ambiguous = |(u, v): (f64, f64)| {
        let point = surface.subs(u, v);
        [
            (u, surface.u_period(), surface.uder(u, v)),
            (v, surface.v_period(), surface.vder(u, v)),
        ]
        .into_iter()
        .zip(ranges)
        .enumerate()
        .any(|(axis, ((t, period, tangent), range))| {
            let Some((a, b)) = range else { return false };
            if period.is_some() || tangent.so_small() || !a.is_finite() || !b.is_finite() {
                return false;
            }
            let other = if t.near(&a) {
                b
            } else if t.near(&b) {
                a
            } else {
                return false;
            };
            let opposite = if axis == 0 {
                surface.try_subs(other, v)
            } else {
                surface.try_subs(u, other)
            };
            opposite.is_some_and(|opposite| point.near(&opposite))
        })
    };
    if !ambiguous(first) {
        return None;
    }
    let valid = |point: Point3, &(u, v): &(f64, f64)| {
        [u, v].into_iter().zip(ranges).all(|(t, range)| {
            t.is_finite()
                && range.is_none_or(|(a, b)| t >= a.min(b) - TOLERANCE && t <= a.max(b) + TOLERANCE)
        }) && surface.subs(u, v).near(&point)
    };
    let mut previous = Some(first);
    points.find_map(|point| {
        let parameter = search(surface, point, previous)
            .filter(|uv| valid(point, uv))
            .or_else(|| search(surface, point, None).filter(|uv| valid(point, uv)))?;
        previous = Some(parameter);
        (!ambiguous(parameter)).then_some(parameter)
    })
}

/// The affine parameter of a ruled surface.
#[derive(Clone, Copy, Debug)]
pub enum LinearAxis {
    /// Rulings have constant `v`.
    U,
    /// Rulings have constant `u`.
    V,
}

/// Seeds a search by projecting onto sampled rulings, then falls back to the grid if
/// the range or all rulings are degenerate. The caller must ensure the selected
/// parameter is affine throughout `range`. This is a seed, not a nearest-point solver.
pub fn presearch_linear<S>(
    surface: &S,
    point: S::Point,
    range: ((f64, f64), (f64, f64)),
    division: usize,
    axis: LinearAxis,
) -> (f64, f64)
where
    S: ParametricSurface,
    S::Point: EuclideanSpace<Scalar = f64, Diff = S::Vector> + MetricSpace<Metric = f64>,
    S::Vector: InnerSpace<Scalar = f64>,
{
    let ruling = |t| {
        Some(match axis {
            LinearAxis::U => [
                surface.try_subs(range.0 .0, t)?,
                surface.try_subs(range.0 .1, t)?,
            ],
            LinearAxis::V => [
                surface.try_subs(t, range.1 .0)?,
                surface.try_subs(t, range.1 .1)?,
            ],
        })
    };
    presearch_rulings(point, range, division, axis, ruling)
        .unwrap_or_else(|| presearch(surface, point, range, division))
}

/// Seeds a ruled-surface search using a specialized ruling evaluator.
/// `ruling(t)` returns the two endpoints over the linear parameter range at the
/// nonlinear parameter `t`, or `None` to leave the ruling out. Returns `None` for invalid ranges
/// or degenerate rulings.
pub fn presearch_rulings<P>(
    point: P,
    range: ((f64, f64), (f64, f64)),
    division: usize,
    axis: LinearAxis,
    mut ruling: impl FnMut(f64) -> Option<[P; 2]>,
) -> Option<(f64, f64)>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64>,
    P::Diff: InnerSpace<Scalar = f64>,
{
    let swap = matches!(axis, LinearAxis::U);
    let ((a, b), (c, d)) = if swap { (range.1, range.0) } else { range };
    let uv = |u, v| if swap { (v, u) } else { (u, v) };
    let mut best = None;
    let mut distance = f64::INFINITY;
    if division > 0 && [a, b, c, d].iter().all(|x| x.is_finite()) {
        for i in 0..=division {
            let t = i as f64 / division as f64;
            let u = a * (1.0 - t) + b * t;
            let Some([start, end]) = ruling(u) else {
                continue;
            };
            let direction = end - start;
            let norm = direction.magnitude2();
            if !norm.is_finite() || norm <= TOLERANCE * TOLERANCE {
                continue;
            }
            let t = ((point - start).dot(direction) / norm).clamp(0.0, 1.0);
            let dist = (start + direction * t).distance2(point);
            if dist < distance {
                distance = dist;
                best = Some(uv(u, c * (1.0 - t) + d * t));
            }
        }
    }
    best
}

/// Vectors whose points returned by the surface that can be the target of [`search_nearest_parameter`].
pub trait SsnpVector: InnerSpace<Scalar = f64> + Tolerance {
    #[doc(hidden)]
    type Point;
    #[doc(hidden)]
    type Matrix: Jacobian<Self>;
    #[doc(hidden)]
    fn subs<S>(surface: &S, point: Self::Point, param: Self) -> CalcOutput<Self, Self::Matrix>
    where S: ParametricSurface<Point = Self::Point, Vector = Self>;
    #[doc(hidden)]
    fn into_param(self) -> (f64, f64);
    #[doc(hidden)]
    fn from_param(param: (f64, f64)) -> Self;
}

impl SsnpVector for Vector2 {
    type Point = Point2;
    type Matrix = Matrix2;
    fn subs<S>(
        surface: &S,
        point: Point2,
        Vector2 { x: u, y: v }: Vector2,
    ) -> CalcOutput<Self, Matrix2>
    where
        S: ParametricSurface<Point = Point2, Vector = Vector2>,
    {
        let sample = (u.is_finite() && v.is_finite())
            .then(|| surface.try_subs(u, v))
            .flatten();
        let Some(sample) = sample else {
            return CalcOutput {
                value: Vector2::zero(),
                derivation: Matrix2::zero(),
            };
        };
        CalcOutput {
            value: sample - point,
            derivation: Matrix2::from_cols(surface.uder(u, v), surface.vder(u, v)),
        }
    }
    fn into_param(self) -> (f64, f64) { self.into() }
    fn from_param(param: (f64, f64)) -> Self { param.into() }
}

impl SsnpVector for Vector3 {
    type Point = Point3;
    type Matrix = Matrix3;
    fn subs<S>(
        surface: &S,
        point: Self::Point,
        Vector3 { x: u, y: v, z: w }: Vector3,
    ) -> CalcOutput<Self, Self::Matrix>
    where
        S: ParametricSurface<Point = Self::Point, Vector = Self>,
    {
        let ders = (u.is_finite() && v.is_finite() && w.is_finite())
            .then(|| surface.try_ders(2, u, v))
            .flatten();
        let Some(ders) = ders else {
            return CalcOutput {
                value: Vector3::zero(),
                derivation: Matrix3::zero(),
            };
        };
        let diff = Point3::from_vec(ders[0][0]) - point;
        let (uder, vder) = (ders[1][0], ders[0][1]);
        let (uuder, uvder, vvder) = (ders[2][0], ders[1][1], ders[0][2]);
        let uv_cross = uder.cross(vder);
        CalcOutput {
            value: diff + uv_cross * w,
            derivation: Matrix3::from_cols(
                uder + (uuder.cross(vder) + uder.cross(uvder)) * w,
                vder + (uvder.cross(vder) + uder.cross(vvder)) * w,
                uv_cross,
            ),
        }
    }
    fn into_param(self) -> (f64, f64) { self.truncate().into() }
    fn from_param((u, v): (f64, f64)) -> Self { Self::new(u, v, 0.0) }
}

/// Searches the parameter by Newton's method. Finds nothing if the search needs a point that the
/// surface cannot resolve.
#[inline(always)]
pub fn search_nearest_parameter<P, S>(
    surface: &S,
    point: P,
    hint: (f64, f64),
    trials: usize,
) -> Option<(f64, f64)>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64>,
    P::Diff: SsnpVector<Point = P>,
    S: ParametricSurface<Point = P, Vector = P::Diff>,
{
    if !hint.0.is_finite() || !hint.1.is_finite() {
        return None;
    }
    // A polar seed can already be converged even though its Jacobian is singular.
    if surface.try_subs(hint.0, hint.1)?.distance2(point) < TOLERANCE2 * TOLERANCE2 {
        return Some(hint);
    }
    let function = move |param: P::Diff| SsnpVector::subs(surface, point, param);
    let res = newton::solve(function, P::Diff::from_param(hint), trials);
    res.ok().map(P::Diff::into_param)
}

/// Vectors whose points returned by the surface that can be the target of [`search_parameter`].
pub trait SspVector: InnerSpace<Scalar = f64> + Tolerance {
    #[doc(hidden)]
    type Point;
    #[doc(hidden)]
    fn subs<S>(surface: &S, point: Self::Point, param: Vector2) -> CalcOutput<Vector2, Matrix2>
    where S: ParametricSurface<Point = Self::Point, Vector = Self>;
}

impl SspVector for Vector2 {
    type Point = Point2;
    fn subs<S>(
        surface: &S,
        point: Point2,
        Vector2 { x: u, y: v }: Vector2,
    ) -> CalcOutput<Vector2, Matrix2>
    where
        S: ParametricSurface<Point = Point2, Vector = Vector2>,
    {
        CalcOutput {
            value: surface.subs(u, v) - point,
            derivation: Matrix2::from_cols(surface.uder(u, v), surface.vder(u, v)),
        }
    }
}

impl SspVector for Vector3 {
    type Point = Point3;
    fn subs<S>(
        surface: &S,
        point: Self::Point,
        Vector2 { x: u, y: v }: Vector2,
    ) -> CalcOutput<Vector2, Matrix2>
    where
        S: ParametricSurface<Point = Self::Point, Vector = Self>,
    {
        let diff = surface.subs(u, v) - point;
        let (uder, vder) = (surface.uder(u, v), surface.vder(u, v));
        let (uu, uv, vv) = (uder.dot(uder), uder.dot(vder), vder.dot(vder));
        CalcOutput {
            value: Vector2::new(uder.dot(diff), vder.dot(diff)),
            derivation: Matrix2::new(uu, uv, uv, vv),
        }
    }
}

/// Searches the parameter by Newton's method. Finds nothing if the search needs a point that the
/// surface cannot resolve.
#[inline(always)]
pub fn search_parameter<P, S>(
    surface: &S,
    point: P,
    hint: (f64, f64),
    trials: usize,
) -> Option<(f64, f64)>
where
    P: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + Tolerance,
    P::Diff: SspVector<Point = P>,
    S: ParametricSurface<Point = P, Vector = P::Diff>,
{
    let function = move |param: Vector2| {
        let sample = (param.x.is_finite() && param.y.is_finite())
            .then(|| surface.try_subs(param.x, param.y))
            .flatten();
        let Some(sample) = sample else {
            return CalcOutput {
                value: Vector2::zero(),
                derivation: Matrix2::zero(),
            };
        };
        // Thin patches amplify roundoff into parameter changes. An already exact
        // geometric residual must not fail because those changes keep oscillating.
        if sample.near2(&point) {
            CalcOutput {
                value: Vector2::zero(),
                derivation: Matrix2::identity(),
            }
        } else {
            SspVector::subs(surface, point, param)
        }
    };
    let res = newton::solve(function, hint.into(), trials);
    res.ok().and_then(
        |Vector2 { x: u, y: v }| match surface.subs(u, v).near(&point) {
            true => Some((u, v)),
            false => None,
        },
    )
}

/// Searches the parameters of the intersection point of `surface` and `curve`. Finds nothing if
/// the search needs a point that either cannot resolve.
pub fn search_intersection_parameter<C, S>(
    surface: &S,
    hint0: (f64, f64),
    curve: &C,
    hint1: f64,
    trials: usize,
) -> Option<((f64, f64), f64)>
where
    C: ParametricCurve3D,
    S: ParametricSurface3D,
{
    let function = move |Vector3 { x, y, z }: Vector3| {
        let samples = (x.is_finite() && y.is_finite() && z.is_finite())
            .then(|| surface.try_subs(x, y).zip(curve.try_subs(z)))
            .flatten();
        let Some((on_surface, on_curve)) = samples else {
            return CalcOutput {
                value: Vector3::zero(),
                derivation: Matrix3::zero(),
            };
        };
        CalcOutput {
            value: on_surface - on_curve,
            derivation: Matrix3::from_cols(surface.uder(x, y), surface.vder(x, y), -curve.der(z)),
        }
    };
    let hint = Vector3::new(hint0.0, hint0.1, hint1);
    let Vector3 { x, y, z } = newton::solve(function, hint, trials).ok()?;
    match surface.subs(x, y).near(&curve.subs(z)) {
        true => Some(((x, y), z)),
        false => None,
    }
}

/// Creates the surface division
///
/// # Panics
///
/// `tol` must be more than `TOLERANCE`. For surfaces made of implicit geometry that can lack a
/// point, use [`try_parameter_division`].
#[inline(always)]
pub fn parameter_division<S>(
    surface: &S,
    range: ((f64, f64), (f64, f64)),
    tol: f64,
) -> (Vec<f64>, Vec<f64>)
where
    S: ParametricSurface,
    S::Point: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
{
    try_parameter_division(surface, range, tol).expect("unresolved surface sample")
}

/// Creates the surface division as [`parameter_division`] does, unless it needs a point that the
/// surface cannot resolve.
#[inline(always)]
pub fn try_parameter_division<S>(
    surface: &S,
    (urange, vrange): ((f64, f64), (f64, f64)),
    tol: f64,
) -> Option<(Vec<f64>, Vec<f64>)>
where
    S: ParametricSurface,
    S::Point: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
{
    nonpositive_tolerance!(tol);
    let (mut udiv, mut vdiv) = (vec![urange.0, urange.1], vec![vrange.0, vrange.1]);
    sub_parameter_division(surface, (&mut udiv, &mut vdiv), tol, 100)?;
    Some((udiv, vdiv))
}

fn sub_parameter_division<S>(
    surface: &S,
    (udiv, vdiv): (&mut Vec<f64>, &mut Vec<f64>),
    tol: f64,
    trials: usize,
) -> Option<()>
where
    S: ParametricSurface,
    S::Point: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64> + HashGen<f64>,
{
    if trials == 0 {
        return Some(());
    }
    let mut divide_flag0 = vec![false; udiv.len() - 1];
    let mut divide_flag1 = vec![false; vdiv.len() - 1];

    for (u, ub) in udiv.windows(2).zip(&mut divide_flag0) {
        for (v, vb) in vdiv.windows(2).zip(&mut divide_flag1) {
            if *ub && *vb {
                continue;
            }
            let (u_gen, v_gen) = ((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0);
            let hash = HashGen::hash2(surface.try_subs(u_gen, v_gen)?);
            let p = 0.5 + (0.2 * hash[0] - 0.1);
            let q = 0.5 + (0.2 * hash[1] - 0.1);
            let u0 = u[0] * (1.0 - p) + u[1] * p;
            let v0 = v[0] * (1.0 - q) + v[1] * q;
            let p0 = surface.try_subs(u0, v0)?;
            let pt00 = surface.try_subs(u[0], v[0])?;
            let pt01 = surface.try_subs(u[0], v[1])?;
            let pt10 = surface.try_subs(u[1], v[0])?;
            let pt11 = surface.try_subs(u[1], v[1])?;
            let pt = S::Point::from_vec(
                pt00.to_vec() * (1.0 - p) * (1.0 - q)
                    + pt01.to_vec() * (1.0 - p) * q
                    + pt10.to_vec() * p * (1.0 - q)
                    + pt11.to_vec() * p * q,
            );
            if p0.distance2(pt) > tol * tol {
                let delu = pt00.midpoint(pt01).distance(p0) + pt10.midpoint(pt11).distance(p0);
                let delv = pt00.midpoint(pt10).distance(p0) + pt01.midpoint(pt11).distance(p0);
                if delu > delv * 2.0 {
                    *ub = true;
                } else if delv > delu * 2.0 {
                    *vb = true;
                } else {
                    (*ub, *vb) = (true, true);
                }
            }
        }
    }

    let mut new_udiv = vec![udiv[0]];
    for (u, ub) in udiv.windows(2).zip(divide_flag0) {
        if ub {
            new_udiv.push((u[0] + u[1]) / 2.0);
        }
        new_udiv.push(u[1]);
    }

    let mut new_vdiv = vec![vdiv[0]];
    for (v, vb) in vdiv.windows(2).zip(divide_flag1) {
        if vb {
            new_vdiv.push((v[0] + v[1]) / 2.0);
        }
        new_vdiv.push(v[1]);
    }

    if udiv.len() != new_udiv.len() || vdiv.len() != new_vdiv.len() {
        *udiv = new_udiv;
        *vdiv = new_vdiv;
        sub_parameter_division(surface, (udiv, vdiv), tol, trials - 1)?;
    }
    Some(())
}

#[cfg(test)]
mod projection_tests {
    use super::*;
    #[derive(Clone)]
    struct Paraboloid(std::cell::Cell<usize>);
    impl ParametricSurface for Paraboloid {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, u: f64, v: f64) -> Point3 { Point3::new(u, v, u * u + v * v) }
        fn uder(&self, u: f64, _: f64) -> Vector3 { Vector3::new(1., 0., 2. * u) }
        fn vder(&self, _: f64, v: f64) -> Vector3 { Vector3::new(0., 1., 2. * v) }
        fn uuder(&self, _: f64, _: f64) -> Vector3 { Vector3::new(0., 0., 2.) }
        fn uvder(&self, _: f64, _: f64) -> Vector3 { Vector3::zero() }
        fn vvder(&self, _: f64, _: f64) -> Vector3 { Vector3::new(0., 0., 2.) }
        fn der_mn(&self, m: usize, n: usize, u: f64, v: f64) -> Vector3 {
            match (m, n) {
                (0, 0) => self.subs(u, v).to_vec(),
                (1, 0) => self.uder(u, v),
                (0, 1) => self.vder(u, v),
                (2, 0) | (0, 2) => Vector3::new(0., 0., 2.),
                _ => Vector3::zero(),
            }
        }
        fn ders(&self, order: usize, u: f64, v: f64) -> SurfaceDers<Vector3> {
            self.0.set(self.0.get() + 1);
            let mut d = SurfaceDers::new(order);
            for m in 0..=order {
                for n in 0..=order - m {
                    d[m][n] = self.der_mn(m, n, u, v);
                }
            }
            d
        }
    }
    #[test]
    fn nearest_projection_batches_surface_derivatives() {
        let surface = Paraboloid(std::cell::Cell::new(0));
        let result = <Vector3 as SsnpVector>::subs(
            &surface,
            Point3::new(0., 0., 0.),
            Vector3::new(1., 2., 0.5),
        );
        assert_eq!(result.value, Vector3::new(0., 0., 5.5));
        assert_eq!(
            result.derivation,
            Matrix3::from_cols(
                Vector3::new(0., 0., 2.),
                Vector3::new(0., 0., 4.),
                Vector3::new(-2., -4., 1.)
            )
        );
        assert_eq!(surface.0.get(), 1);
    }
}
