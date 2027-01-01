use crate::{prelude::*, *};
use std::sync::{Arc, OnceLock};
use truck_base::cgmath64::control_point::ControlPoint;

/// knot vector
#[derive(Clone, PartialEq, Debug, Default, Serialize)]
pub struct KnotVec(Vec<f64>);

#[derive(Clone, Debug, PartialEq)]
enum AltVec<T> {
    Inline([T; 32]),
    Heap(Vec<T>),
}

impl<T> AsMut<[T]> for AltVec<T> {
    fn as_mut(&mut self) -> &mut [T] {
        match self {
            Self::Inline(x) => x,
            Self::Heap(x) => x,
        }
    }
}

/// Stores the values of the B-spline basis functions that may be nonzero,
/// restricted to their active index window.
/// # Examples
/// ```
/// use truck_geometry::prelude::*;
///
/// let vec = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
/// let knot_vec = KnotVec::from(vec);
/// let degree = 2;
///
/// // the number of control points of `BSplineCurve`
/// let num_ctrl_pts = knot_vec.len() - degree - 1;
///
/// const N: usize = 80; // number of samples
/// for i in 0..N {
///     let t = 8.0 / (N as f64) * (i as f64);
///
///     // basis window of knot vector
///     let basis = knot_vec.bspline_basis_functions(degree, 0, t);
///
///     // the index of the first non-zero candidate
///     assert_eq!(basis.base(), f64::max(0.0, t - 2.0) as usize);
///     
///     // The length of this window is typically degree + 1, however
///     // the range of the window indices does not exceed the one of the control point array indices.
///     assert!(
///         basis.as_slice().len() == degree + 1
///             || basis.base() + basis.as_slice().len() == num_ctrl_pts
///     );
/// }
/// ```
#[derive(Clone, PartialEq, Debug)]
pub struct BasisWindow {
    base: usize,
    window: AltVec<f64>,
    len: usize,
    total_len: usize,
}

/// B-spline curve
/// # Examples
/// ```
/// use truck_geometry::prelude::*;
///
/// // the knot vector
/// let knot_vec = KnotVec::from(
///     vec![0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0]
/// );
///
/// // sign up the control points in the vector of all points
/// let ctrl_pts = vec![ // the vector of the indices of control points
///     Vector4::new(0.0, -2.0, 0.0, 2.0),
///     Vector4::new(1.0, -1.0, 0.0, 1.0),
///     Vector4::new(1.0, 0.0, 0.0, 1.0),
///     Vector4::new(1.0, 1.0, 0.0, 1.0),
///     Vector4::new(0.0, 2.0, 0.0, 2.0),
///     Vector4::new(-1.0, 1.0, 0.0, 1.0),
///     Vector4::new(-1.0, 0.0, 0.0, 1.0),
///     Vector4::new(-1.0, -1.0, 0.0, 1.0),
///     Vector4::new(0.0, -2.0, 0.0, 2.0),
/// ];
///
/// // construct the B-spline curve
/// let bspline = BSplineCurve::new(knot_vec, ctrl_pts);
///
/// // This B-spline curve is a nurbs representation of the unit circle.
/// const N : usize = 100; // sample size in test
/// for i in 0..N {
///     let t = 1.0 / (N as f64) * (i as f64);
///     let v = bspline.subs(t); // We can use the instances as a function.
///     let c = (v[0] / v[3]).powi(2) + (v[1] / v[3]).powi(2);
///     assert_near2!(c, 1.0);
/// }
/// ```
#[derive(Clone, PartialEq, Debug, Serialize, SelfSameGeometry)]
pub struct BSplineCurve<P> {
    knot_vec: KnotVec,      // the knot vector
    control_points: Vec<P>, // the indices of control points
}

/// B-spline surface
/// # Examples
/// ```
/// use truck_geometry::prelude::*;
/// const N : usize = 100; // sample size in test
///
/// // the knot vectors
/// let knot_vec0 = KnotVec::bezier_knot(3);
/// let knot_vec1 = KnotVec::from(
///     vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0]
/// );
/// let knot_vecs = (knot_vec0, knot_vec1);
///
/// // the control points
/// let mut v = vec![vec![Vector4::zero(); 7]; 4];
/// v[0][0] = Vector4::new(0.0, 0.0, 1.0, 1.0);
/// v[0][1] = &v[0][0] / 3.0;
/// v[0][2] = v[0][1].clone();
/// v[0][3] = v[0][0].clone();
/// v[0][4] = v[0][1].clone();
/// v[0][5] = v[0][1].clone();
/// v[0][6] = v[0][0].clone();
/// v[1][0] = Vector4::new(2.0, 0.0, 1.0, 1.0) / 3.0;
/// v[1][1] = Vector4::new(2.0, 4.0, 1.0, 1.0) / 9.0;
/// v[1][2] = Vector4::new(-2.0, 4.0, 1.0, 1.0) / 9.0;
/// v[1][3] = Vector4::new(-2.0, 0.0, 1.0, 1.0) / 3.0;
/// v[1][4] = Vector4::new(-2.0, -4.0, 1.0, 1.0) / 9.0;
/// v[1][5] = Vector4::new(2.0, -4.0, 1.0, 1.0) / 9.0;
/// v[1][6] = Vector4::new(2.0, 0.0, 1.0, 1.0) / 3.0;
/// v[2][0] = Vector4::new(2.0, 0.0, -1.0, 1.0) / 3.0;
/// v[2][1] = Vector4::new(2.0, 4.0, -1.0, 1.0) / 9.0;
/// v[2][2] = Vector4::new(-2.0, 4.0, -1.0, 1.0) / 9.0;
/// v[2][3] = Vector4::new(-2.0, 0.0, -1.0, 1.0) / 3.0;
/// v[2][4] = Vector4::new(-2.0, -4.0, -1.0, 1.0) / 9.0;
/// v[2][5] = Vector4::new(2.0, -4.0, -1.0, 1.0) / 9.0;
/// v[2][6] = Vector4::new(2.0, 0.0, -1.0, 1.0) / 3.0;
/// v[3][0] = Vector4::new(0.0, 0.0, -1.0, 1.0);
/// v[3][1] = &v[3][0] / 3.0;
/// v[3][2] = v[3][1].clone();
/// v[3][3] = v[3][0].clone();
/// v[3][4] = v[3][1].clone();
/// v[3][5] = v[3][1].clone();
/// v[3][6] = v[3][0].clone();
///
/// // cunstruct the B-spline curve
/// let bspline = BSplineSurface::new(knot_vecs, v);
///
/// // This B-spline curve is a nurbs representation of the unit sphere.
/// for i in 0..N {
///     for j in 0..N {
///         let u = 1.0 / (N as f64) * (i as f64);
///         let v = 1.0 / (N as f64) * (j as f64);
///         let v = bspline.subs(u, v); // We can use the instances as a function.
///         let c = (v[0] / v[3]).powi(2) + (v[1] / v[3]).powi(2) + (v[2] / v[3]).powi(2);
///         assert_near2!(c, 1.0);
///     }
/// }
/// ```
#[derive(Clone, Debug, Serialize, SelfSameGeometry)]
pub struct BSplineSurface<P> {
    knot_vecs: (KnotVec, KnotVec),
    control_points: Vec<Vec<P>>,
    // Immutable clones share grids; mutations clear only their own cache.
    #[serde(skip)]
    ruled_searches: OnceLock<Arc<Vec<RangeSearch<P>>>>,
}

type SurfaceRange = ((f64, f64), (f64, f64));
type RangeSearch<P> = (SurfaceRange, RuledSearch<P>);

impl<P: PartialEq> PartialEq for BSplineSurface<P> {
    fn eq(&self, other: &Self) -> bool {
        self.knot_vecs == other.knot_vecs && self.control_points == other.control_points
    }
}

/// NURBS curve
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize, SelfSameGeometry)]
pub struct NurbsCurve<V>(BSplineCurve<V>);

/// NURBS surface
#[derive(Clone, Debug, Serialize, Deserialize, SelfSameGeometry)]
#[serde(
    transparent,
    bound(deserialize = "BSplineSurface<V>: Deserialize<'de>")
)]
pub struct NurbsSurface<V>(
    BSplineSurface<V>,
    // Shared by immutable clones; every mutable surface entry point clears its copy.
    #[serde(skip)] OnceLock<Arc<Option<RuledSearch<V>>>>,
);

impl<V: PartialEq> PartialEq for NurbsSurface<V> {
    fn eq(&self, other: &Self) -> bool { self.0 == other.0 }
}

#[derive(Debug)]
struct RuledSearch<V> {
    axis: algo::surface::LinearAxis,
    samples: Vec<[V; 2]>,
}

impl<V: Copy> RuledSearch<V> {
    fn search<Q>(
        &self,
        point: Q,
        range: ((f64, f64), (f64, f64)),
        project: impl Fn(V) -> Q,
    ) -> Option<(f64, f64)>
    where
        Q: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64>,
        Q::Diff: InnerSpace<Scalar = f64>,
    {
        let mut samples = self.samples.iter();
        algo::surface::presearch_rulings(point, range, self.samples.len() - 1, self.axis, |_| {
            Some(samples.next().unwrap().map(&project))
        })
    }
}

mod bspcurve;
mod bspsurface;
mod knot_vec;
mod nurbscurve;
mod nurbssurface;

#[doc(hidden)]
#[inline(always)]
pub const fn inv_or_zero(delta: f64) -> f64 {
    // Knot spans are parameter intervals; a small nonzero span is not a repeated knot.
    if delta == 0.0 {
        0.0
    } else {
        1.0 / delta
    }
}

// This code is modified version of https://the-algorithms.com/algorithm/gaussian-elimination?lang=rust
mod gaussian_elimination {
    use truck_base::cgmath64::cgmath::BaseFloat;

    // Gaussian Elimination of Quadratic Matrices
    // Takes an augmented matrix as input, returns vector of results
    // Wikipedia reference: augmented matrix: https://en.wikipedia.org/wiki/Augmented_matrix
    // Wikipedia reference: algorithm: https://en.wikipedia.org/wiki/Gaussian_elimination

    pub fn gaussian_elimination<S: BaseFloat>(matrix: &mut [Vec<S>]) -> Option<Vec<S>> {
        let size = matrix.len();
        if size != matrix[0].len() - 1 {
            return None;
        }

        for i in 0..size - 1 {
            for j in i..size - 1 {
                echelon(matrix, i, j);
            }
        }

        for i in (1..size).rev() {
            eliminate(matrix, i);
        }

        // Disable cargo clippy warnings about needless range loops.
        // Checking the diagonal like this is simpler than any alternative.
        #[allow(clippy::needless_range_loop)]
        for i in 0..size {
            if matrix[i][i].is_zero() {
                return None;
            }
        }

        Some((0..size).map(|i| matrix[i][size] / matrix[i][i]).collect())
    }

    fn echelon<S: BaseFloat>(matrix: &mut [Vec<S>], i: usize, j: usize) {
        let size = matrix.len();
        if matrix[i][i] != S::zero() && matrix[j + 1][i] != S::zero() {
            let factor = matrix[j + 1][i] / matrix[i][i];
            (i..size + 1).for_each(|k| {
                matrix[j + 1][k] = matrix[j + 1][k] - factor * matrix[i][k];
            });
        }
    }

    fn eliminate<S: BaseFloat>(matrix: &mut [Vec<S>], i: usize) {
        let size = matrix.len();
        if matrix[i][i] != S::zero() {
            for j in (1..i + 1).rev() {
                if matrix[j - 1][i] != S::zero() {
                    let factor = matrix[j - 1][i] / matrix[i][i];
                    for k in (i..size + 1).rev() {
                        matrix[j - 1][k] = matrix[j - 1][k] - factor * matrix[i][k];
                    }
                }
            }
        }
    }
}

// Collapse the affine parameter once per search and reuse the nonlinear basis for
// both ends of every ruling. Rational surfaces supply homogeneous coefficients.
#[cfg(test)]
fn presearch_ruled<P: Copy, Q, V>(
    surface: &BSplineSurface<P>,
    point: Q,
    range: ((f64, f64), (f64, f64)),
    axis: algo::surface::LinearAxis,
    to_vec: impl Fn(P) -> V,
    project: impl Fn(V) -> Q,
) -> Option<(f64, f64)>
where
    Q: EuclideanSpace<Scalar = f64> + MetricSpace<Metric = f64>,
    Q::Diff: InnerSpace<Scalar = f64>,
    V: VectorSpace<Scalar = f64>,
{
    prepare_ruled(surface, range, axis, to_vec)?.search(point, range, project)
}

fn prepare_ruled<P: Copy, V: VectorSpace<Scalar = f64>>(
    surface: &BSplineSurface<P>,
    range: ((f64, f64), (f64, f64)),
    axis: algo::surface::LinearAxis,
    to_vec: impl Fn(P) -> V,
) -> Option<RuledSearch<V>> {
    use algo::surface::LinearAxis;
    let points = &surface.control_points;
    let (knots, linear_knots, linear_range) = match axis {
        LinearAxis::U => (&surface.knot_vecs.1, &surface.knot_vecs.0, range.0),
        LinearAxis::V => (&surface.knot_vecs.0, &surface.knot_vecs.1, range.1),
    };
    let (a, b) = (linear_knots[0], linear_knots[3]);
    if !(a..=b).contains(&linear_range.0) || !(a..=b).contains(&linear_range.1) {
        return None;
    }
    let fractions = [
        (linear_range.0 - a) / (b - a),
        (linear_range.1 - a) / (b - a),
    ];
    let pair = |p, q| {
        let (p, q) = (to_vec(p), to_vec(q));
        fractions.map(|t| p * (1.0 - t) + q * t)
    };
    let coefficients: Vec<_> = match axis {
        LinearAxis::U => points[0]
            .iter()
            .zip(&points[1])
            .map(|(&p, &q)| pair(p, q))
            .collect(),
        LinearAxis::V => points.iter().map(|row| pair(row[0], row[1])).collect(),
    };
    let degree = knots.len() - coefficients.len() - 1;
    let nonlinear_range = match axis {
        LinearAxis::U => range.1,
        LinearAxis::V => range.0,
    };
    let spans = knots
        .windows(2)
        .filter(|w| w[0] < w[1] && w[1] > nonlinear_range.0 && w[0] < nonlinear_range.1)
        .count();
    let division = PRESEARCH_DIVISION.max((spans + 1) * degree);
    let samples = (0..=division)
        .map(|i| {
            let t = i as f64 / division as f64;
            let t = nonlinear_range.0 * (1.0 - t) + nonlinear_range.1 * t;
            let basis = knots.bspline_basis_functions(degree, 0, t);
            let mut sum = [V::zero(); 2];
            for (pair, b) in coefficients[basis.base..].iter().zip(basis.as_slice()) {
                sum[0] = sum[0] + pair[0] * *b;
                sum[1] = sum[1] + pair[1] * *b;
            }
            sum
        })
        .collect();
    Some(RuledSearch { axis, samples })
}
