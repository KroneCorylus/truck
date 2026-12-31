use super::*;
use crate::errors::Error;
use std::slice::SliceIndex;
use std::vec::Vec;

impl KnotVec {
    /// empty constructor
    pub const fn new() -> KnotVec { KnotVec(Vec::new()) }

    /// Returns the length of range.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// let knot_vec = KnotVec::from(vec![0.0, 6.0]);
    /// assert_eq!(knot_vec.range_length(), 6.0);
    /// ```
    #[inline(always)]
    pub fn range_length(&self) -> f64 {
        match self.is_empty() {
            true => 0.0,
            false => self[self.len() - 1] - self[0],
        }
    }

    pub(super) fn validate_range(&self) -> Result<()> {
        let range = self.range_length();
        if range == 0.0 {
            return Err(Error::ZeroRange);
        }
        if !self[0].is_finite()
            || !self[self.len() - 1].is_finite()
            || !range.is_finite()
            || !(1.0 / range).is_finite()
        {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        Ok(())
    }

    pub(super) fn validate_spans(&self, degree: usize) -> Result<f64> {
        self.validate_range()?;
        if self.windows(2).any(|pair| {
            let span = pair[1] - pair[0];
            span != 0.0 && !(1.0 / span).is_finite()
        }) {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        let support_bound = |order: usize| {
            let width = self
                .windows(order + 1)
                .map(|knots| knots[order] - knots[0])
                .filter(|width| *width > 0.0)
                .fold(f64::INFINITY, f64::min);
            2.0 * order as f64 / width
        };
        // Derivative denominators span degree-wide supports, not just adjacent knots.
        let first = if degree > 0 {
            support_bound(degree)
        } else {
            0.0
        };
        let second = if degree > 1 {
            first * support_bound(degree - 1)
        } else {
            0.0
        };
        if !first.is_finite() || !second.is_finite() {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        Ok(first)
    }

    /// Returns the number of basis functions of degree `degree`. Without any, returns
    /// [`Error::TooLargeDegree`] if the knots are too few and [`Error::ZeroRange`] if they are all
    /// equal.
    pub(super) fn basis_count(&self, degree: usize) -> Result<usize> {
        match self.len().saturating_sub(degree).saturating_sub(1) {
            0 => Err(Error::TooLargeDegree(self.len(), degree)),
            _ if self.first() == self.last() => Err(Error::ZeroRange),
            count => Ok(count),
        }
    }

    /// Returns the basis functions of degree `degree` at `t`, or [`Error::NonFiniteKnotArithmetic`]
    /// if `t` or one of them is not finite. Unlike [`Self::try_bspline_basis_functions`], accepts
    /// any knot range on which they are finite.
    pub(super) fn finite_basis_functions(&self, degree: usize, t: f64) -> Result<BasisWindow> {
        let basis = self.compute_bspline_basis_functions(degree, 0, t, false)?;
        match t.is_finite() && basis.as_slice().iter().all(|value| value.is_finite()) {
            true => Ok(basis),
            false => Err(Error::NonFiniteKnotArithmetic),
        }
    }

    /// Returns whether two knot vectors have the same range.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// let knot_vec0 = KnotVec::new(); // empty knot vector
    /// let knot_vec1 = KnotVec::from(vec![0.0, 0.0, 1.0, 1.0]);
    /// let knot_vec2 = KnotVec::from(vec![0.0, 0.5, 1.0]);
    /// let knot_vec3 = KnotVec::from(vec![0.0, 0.0, 2.0, 2.0]);
    /// assert!(knot_vec0.same_range(&KnotVec::new())); // both empty knot vector
    /// assert!(!knot_vec0.same_range(&knot_vec1));
    /// assert!(knot_vec1.same_range(&knot_vec2)); // the range of both knot vector is [0, 1].
    /// assert!(!knot_vec1.same_range(&knot_vec3));
    /// ```
    #[inline(always)]
    pub fn same_range(&self, other: &KnotVec) -> bool {
        match (self.is_empty(), other.is_empty()) {
            (false, false) => {
                self[0].near(&other[0]) && self.range_length().near(&other.range_length())
            }
            (true, true) => true,
            _ => false,
        }
    }

    /// Removes one item.
    #[inline(always)]
    pub fn remove(&mut self, idx: usize) -> f64 { self.0.remove(idx) }

    /// Returns the maximum index `i` of `self[i] <= x`
    /// Return `None` if `x < self[0] or self.len() == 0`.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0]);
    /// let idx = knot_vec.floor(1.5).unwrap();
    /// assert_eq!(idx, 2);
    /// ```
    #[inline(always)]
    pub fn floor(&self, x: f64) -> Option<usize> {
        self.partition_point(|t| *t <= x).checked_sub(1)
    }

    /// Returns the multiplicity of the `i`th knot
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from(vec![0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0]);
    /// assert_eq!(knot_vec.multiplicity(5), 3);
    /// ```
    #[inline(always)]
    pub fn multiplicity(&self, i: usize) -> usize { self.iter().filter(|u| self[i] == **u).count() }

    /// Adds a knot and return the index of the added knot.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0]);
    /// let idx0 = knot_vec.add_knot(1.5);
    /// assert_eq!(idx0, 3);
    /// let idx1 = knot_vec.add_knot(-1.0);
    /// assert_eq!(idx1, 0);
    /// let ansvec = KnotVec::from(vec![-1.0, 0.0, 0.0, 1.0, 1.5, 2.0, 3.0, 3.0]);
    /// assert_eq!(knot_vec, ansvec);
    /// ```
    #[inline(always)]
    pub fn add_knot(&mut self, knot: f64) -> usize {
        match self.floor(knot) {
            Some(idx) => {
                self.0.insert(idx + 1, knot);
                idx + 1
            }
            None => {
                self.0.insert(0, knot);
                0
            }
        }
    }

    /// Calculates B-spline basis functions at `t` with degree `degree` and `der_rank`th-order derivation.
    /// # Panics
    /// Panics for a zero knot range or when the knot count is insufficient for `degree`.
    /// # Arithmetic
    /// This infallible evaluator follows IEEE arithmetic: non-finite parameters or
    /// arithmetic overflow may produce non-finite coefficients. Use
    /// [`Self::try_bspline_basis_functions`] to reject these conditions explicitly.
    /// # Remarks
    /// In this package, the B-spline basis function is based on the characteristic function of
    /// the right-open intervals [s, t). So, the value corresponding to the end point t = t_n is always 0.0.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// const N : usize = 100; // sample size in tests
    ///
    /// // B-spline basis functions is a partition of unity in (t_k, t_{n - k}).
    /// let vec = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
    /// let knot_vec = KnotVec::from(vec);
    /// let degree = 2;
    /// for i in 0..N {
    ///     let t = 2.0 + 4.0 / (N as f64) * (i as f64);
    ///     let res = knot_vec.bspline_basis_functions(degree, 0, t);
    ///     let sum = res.as_slice().iter().fold(0.0, |sum, a| sum + a);
    ///     assert_near2!(sum, 1.0);
    /// }
    /// ```
    /// ```
    /// use truck_geometry::prelude::*;
    /// const N : usize = 100; // sample size in tests
    ///
    /// // In some case, B-spline basis functions coincide with Bernstein polynomials.
    /// let vec = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    /// let knot_vec = KnotVec::from(vec);
    /// let degree = 3;
    /// for i in 0..=N {
    ///     let t = 1.0 / (N as f64) * (i as f64);
    ///     // substitution
    ///     let res = knot_vec
    ///         .bspline_basis_functions(degree, 0, t)
    ///         .to_full_array();
    ///     let ans = [
    ///         1.0 * (1.0 - t) * (1.0 - t) * (1.0 - t),
    ///         3.0 * t * (1.0 - t) * (1.0 - t),
    ///         3.0 * t * t * (1.0 - t),
    ///         1.0 * t * t * t,
    ///     ];
    ///     for i in 0..4 { assert_near2!(res[i], ans[i]); }
    ///
    ///     // 2nd-order derivation
    ///     let res = knot_vec
    ///         .bspline_basis_functions(degree, 2, t)
    ///         .to_full_array();
    ///     let ans = [
    ///         6.0 * (1.0 - t),
    ///         6.0 * (3.0 * t - 2.0),
    ///         6.0 * (1.0 - 3.0 * t),
    ///         6.0 * t,
    ///     ];
    ///     for i in 0..4 { assert_near2!(res[i], ans[i]); }
    /// }
    /// ```
    pub fn bspline_basis_functions(&self, degree: usize, der_rank: usize, t: f64) -> BasisWindow {
        match self.compute_bspline_basis_functions(degree, der_rank, t, false) {
            Ok(got) => got,
            Err(error) => panic!("{}", error),
        }
    }

    /// Calculates B-spline basis functions at `t` with degree `degree` and `der_rank`th-order derivation.
    /// # Failures
    /// - If the range of the knot vector is zero, returns [`Error::ZeroRange`].
    /// - If the length of `self` is not more than `degree + 1`, no basis function exists and this
    ///   returns [`Error::TooLargeDegree`].
    /// - If the parameter, knot arithmetic or resulting basis coefficients are non-finite,
    ///   returns [`Error::NonFiniteKnotArithmetic`].
    /// # Remarks
    /// In this package, the B-spline basis function is based on the characteristic function of
    /// the right-open intervals [s, t). So, the value corresponding to the end point t = t_n is always 0.0.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// const N : usize = 100; // sample size in tests
    ///
    /// // B-spline basis functions is a partition of unity in (t_k, t_{n - k}).
    /// let vec = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0];
    /// let knot_vec = KnotVec::from(vec);
    /// let degree = 2;
    /// for i in 0..N {
    ///     let t = 2.0 + 4.0 / (N as f64) * (i as f64);
    ///     let res = knot_vec
    ///         .try_bspline_basis_functions(degree, 0, t)
    ///         .unwrap();
    ///     let sum = res.as_slice().iter().fold(0.0, |sum, a| sum + a);
    ///     assert_near2!(sum, 1.0);
    /// }
    /// ```
    /// ```
    /// use truck_geometry::prelude::*;
    /// const N : usize = 100; // sample size in tests
    ///
    /// // In some case, B-spline basis functions coincide with Bernstein polynomials.
    /// let vec = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    /// let knot_vec = KnotVec::from(vec);
    /// let degree = 3;
    /// for i in 0..=N {
    ///     let t = i as f64 / N as f64;
    ///     // substitution
    ///     let res = knot_vec
    ///         .try_bspline_basis_functions(degree, 0, t)
    ///         .unwrap()
    ///         .to_full_array();
    ///     let ans = [
    ///         1.0 * (1.0 - t) * (1.0 - t) * (1.0 - t),
    ///         3.0 * t * (1.0 - t) * (1.0 - t),
    ///         3.0 * t * t * (1.0 - t),
    ///         1.0 * t * t * t,
    ///     ];
    ///     for i in 0..4 { assert_near2!(res[i], ans[i]); }
    ///
    ///     // 2nd-order derivation
    ///     let res = knot_vec
    ///         .try_bspline_basis_functions(degree, 2, t)
    ///         .unwrap()
    ///         .to_full_array();
    ///     let ans = [
    ///         6.0 * (1.0 - t),
    ///         6.0 * (3.0 * t - 2.0),
    ///         6.0 * (1.0 - 3.0 * t),
    ///         6.0 * t,
    ///     ];
    ///     for i in 0..4 { assert_near2!(res[i], ans[i]); }
    /// }
    /// ```
    pub fn try_bspline_basis_functions(
        &self,
        degree: usize,
        der_rank: usize,
        t: f64,
    ) -> Result<BasisWindow> {
        self.compute_bspline_basis_functions(degree, der_rank, t, true)
    }

    #[inline]
    fn compute_bspline_basis_functions(
        &self,
        degree: usize,
        der_rank: usize,
        t: f64,
        check_arithmetic: bool,
    ) -> Result<BasisWindow> {
        if check_arithmetic {
            self.validate_range()?;
            if !t.is_finite() {
                return Err(Error::NonFiniteKnotArithmetic);
            }
        } else if self.range_length() == 0.0 {
            return Err(Error::ZeroRange);
        }
        let n = self.len() - 1;
        if n <= degree {
            return Err(Error::TooLargeDegree(n + 1, degree));
        }
        if degree < der_rank {
            return Ok(BasisWindow::empty(n - degree));
        }

        let idx = {
            let idx = self
                .floor(t)
                .unwrap_or_else(|| self.floor(self[0]).unwrap());
            if idx == n {
                n - self.multiplicity(n)
            } else {
                idx
            }
        };

        let global_base = idx.saturating_sub(degree);
        let mut _eval = match degree > 30 {
            true => AltVec::Heap(vec![0.0; degree + 2]),
            false => AltVec::Inline([0.0; 32]),
        };
        let eval = _eval.as_mut();
        eval[idx - global_base] = 1.0;

        for k in 1..=(degree - der_rank) {
            let base = idx.saturating_sub(k);
            let delta = self[base + k] - self[base];
            let mut a = inv_or_zero(delta) * (t - self[base]);
            for i in base..=usize::min(idx, n - k - 1) {
                let delta = self[i + k + 1] - self[i + 1];
                let b = inv_or_zero(delta) * (self[i + k + 1] - t);
                let j = i - global_base;
                eval[j] = a * eval[j] + b * eval[j + 1];
                a = 1.0 - b;
            }
        }

        for k in (degree - der_rank + 1)..=degree {
            let base = idx.saturating_sub(k);
            let delta = self[base + k] - self[base];
            let mut a = inv_or_zero(delta);
            for i in base..=usize::min(idx, n - k - 1) {
                let delta = self[i + k + 1] - self[i + 1];
                let b = inv_or_zero(delta);
                let j = i - global_base;
                eval[j] = (a * eval[j] - b * eval[j + 1]) * k as f64;
                a = b;
            }
        }

        if check_arithmetic && eval.iter().any(|value| !value.is_finite()) {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        let len = usize::min(degree + 1, n - degree - global_base);
        Ok(BasisWindow::new(global_base, _eval, len, n - degree))
    }

    #[doc(hidden)]
    pub fn maximum_points(&self, degree: usize) -> Vec<f64> {
        let n = self.len();
        let m = n - degree - 1;
        let range = self.range_length();
        const N: i32 = 100;

        let mut res = vec![0.0; m];
        let mut max = vec![0.0; m];
        for i in 1..N {
            let t = self[0] + range * (i as f64) / (N as f64);
            let basis = self.try_bspline_basis_functions(degree, 0, t).unwrap();
            let base = basis.base();
            let vals = basis.as_slice();
            for j in 0..vals.len() {
                if max[base + j] < vals[j] {
                    max[base + j] = vals[j];
                    res[base + j] = t;
                }
            }
        }

        res
    }

    /// Transforms the knot vector
    /// # Examples
    /// ```
    /// use std::vec::Vec;
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0]);
    /// knot_vec.transform(2.0, 3.0);
    /// let res : Vec<f64> = knot_vec.into();
    /// assert_eq!(res, vec![5.0, 5.0, 7.0, 9.0, 11.0, 13.0, 13.0]);
    /// ```
    /// # Panics
    /// Panic occurs if `scalar` is not positive.
    pub fn transform(&mut self, scalar: f64, r#move: f64) -> &mut Self {
        assert!(scalar > 0.0, "The scalar {scalar} is not positive.");
        self.0
            .iter_mut()
            .for_each(move |vec| *vec = *vec * scalar + r#move);
        self
    }

    /// Normalizes the knot vector i.e. makes the first value 0 and the last value 1.
    /// # Failures
    /// Returns [`Error::ZeroRange`] for a zero range, [`Error::NonFiniteKnotArithmetic`]
    /// for non-finite arithmetic, or [`Error::CollapsedKnotSpan`] if distinct knots
    /// would become equal. Failure leaves the vector unchanged.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0]);
    /// knot_vec.try_normalize().unwrap();
    /// let res : Vec<f64> = knot_vec.into();
    /// assert_eq!(res, vec![0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0]);
    /// ```
    pub fn try_normalize(&mut self) -> Result<&mut Self> {
        let range = self.range_length();
        if range == 0.0 {
            return Err(Error::ZeroRange);
        }
        let first = self[0];
        if !first.is_finite() || !range.is_finite() {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        let normalized: Vec<_> = self.iter().map(|knot| (knot - first) / range).collect();
        if normalized.iter().any(|knot| !knot.is_finite()) {
            return Err(Error::NonFiniteKnotArithmetic);
        }
        if self
            .windows(2)
            .zip(normalized.windows(2))
            .any(|(before, after)| before[0] < before[1] && after[0] >= after[1])
        {
            return Err(Error::CollapsedKnotSpan);
        }
        self.0 = normalized;
        Ok(self)
    }

    /// Normalizes the knot vector i.e. makes the first value 0 and the last value 1.
    /// # Panics
    /// Panics if the range is zero, normalization is non-finite, or distinct knots collapse.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0]);
    /// knot_vec.normalize();
    /// let res : Vec<f64> = knot_vec.into();
    /// assert_eq!(res, vec![0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0]);
    /// ```
    #[inline(always)]
    pub fn normalize(&mut self) -> &mut Self {
        self.try_normalize()
            .unwrap_or_else(|error| panic!("{}", error))
    }

    /// Translates the knot vector
    /// # Example
    /// ```
    /// use std::vec::Vec;
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![1.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0]);
    /// knot_vec.translate(3.0);
    /// let res : Vec<f64> = knot_vec.into();
    /// assert_eq!(res, vec![4.0, 4.0, 5.0, 6.0, 7.0, 8.0, 8.0]);
    /// ```
    pub fn translate(&mut self, x: f64) -> &mut Self { self.transform(1.0, x) }

    /// Inverts the knot vector
    /// # Example
    /// ```
    /// use std::vec::Vec;
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec = KnotVec::from(vec![1.0, 1.0, 1.0, 3.0, 5.0, 6.0]);
    /// knot_vec.invert();
    /// let res : Vec<f64> = knot_vec.into();
    /// assert_eq!(res, vec![1.0, 2.0, 4.0, 6.0, 6.0, 6.0]);
    ///
    /// ```
    pub fn invert(&mut self) -> &mut Self {
        let n = self.len();
        if n == 0 {
            return self;
        }
        let range = self[0] + self[n - 1];
        let clone = self.0.clone();
        for (knot1, knot0) in clone.iter().rev().zip(&mut self.0) {
            *knot0 = range - knot1;
        }
        self
    }

    /// Determines the knot vector is clamped for the given degree.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from(vec![0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0]);
    /// assert!(knot_vec.is_clamped(2));
    /// assert!(!knot_vec.is_clamped(3));
    /// ```
    #[inline(always)]
    pub fn is_clamped(&self, degree: usize) -> bool {
        self.multiplicity(0) > degree && self.multiplicity(self.len() - 1) > degree
    }

    /// Concats two knot vectors.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec0 = KnotVec::from(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
    /// let knot_vec1 = KnotVec::from(vec![1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    /// knot_vec0.try_concat(&knot_vec1, 2).unwrap();
    /// assert_eq!(knot_vec0.as_slice(), &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    /// ```
    /// # Failures
    /// - If at least one of `self` or `other` is not clamped, returns [`Error::NotClampedKnotVector`]
    /// - If the last knot of `self` and the first knot of `other` are different, returns [`Error::DifferentBackFront`].
    pub fn try_concat(&mut self, other: &KnotVec, degree: usize) -> Result<&mut Self> {
        if !self.is_clamped(degree) || !other.is_clamped(degree) {
            return Err(Error::NotClampedKnotVector);
        }
        let back = self.0.last().unwrap();
        let front = other.0.first().unwrap();
        if front < back || !front.near(back) {
            return Err(Error::DifferentBackFront(*back, *front));
        }

        self.0.truncate(self.len() - degree - 1);
        self.0.extend(other.0.iter().copied());

        Ok(self)
    }

    /// Concats two knot vectors.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let mut knot_vec0 = KnotVec::from(vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
    /// let knot_vec1 = KnotVec::from(vec![1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    /// knot_vec0.concat(&knot_vec1, 2);
    /// assert_eq!(knot_vec0.as_slice(), &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0]);
    /// ```
    /// # Panics
    /// Panic occurs if:
    /// - at least one of `self` or `other` is not clamped.
    /// - the last knot of `self` and the first knot of `other` are different.
    #[inline(always)]
    pub fn concat(&mut self, other: &KnotVec, degree: usize) -> &mut Self {
        self.try_concat(other, degree)
            .unwrap_or_else(|error| panic!("{}", error))
    }

    /// Returns trimmed vector by the specified range.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// let knot_vec = KnotVec::from(vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
    /// let sub_vec = knot_vec.sub_vec(1..3);
    /// assert_eq!(sub_vec, KnotVec::from(vec![1.0, 2.0]));
    /// ```
    #[inline(always)]
    pub fn sub_vec<I: SliceIndex<[f64], Output = [f64]>>(&self, range: I) -> KnotVec {
        KnotVec(Vec::from(&self.0[range]))
    }

    /// To single-multi description. i.e. decompose the unique vector of knots and the vector of
    /// multiplicity of knots.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from(vec![0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0, 3.0, 3.0]);
    /// let (knots, mults) = knot_vec.to_single_multi();
    /// assert_eq!(knots, vec![0.0, 1.0, 2.0, 3.0]);
    /// assert_eq!(mults, vec![3, 1, 4, 2]);
    /// ```
    pub fn to_single_multi(&self) -> (Vec<f64>, Vec<usize>) {
        let mut knots = Vec::new();
        let mut mults = Vec::new();

        let mut iter = self.as_slice().iter().peekable();
        let mut mult = 1;
        while let Some(knot) = iter.next() {
            if let Some(next) = iter.peek() {
                if knot == *next {
                    mult += 1;
                } else {
                    knots.push(*knot);
                    mults.push(mult);
                    mult = 1;
                }
            } else {
                knots.push(*knot);
                mults.push(mult);
            }
        }
        (knots, mults)
    }

    /// Constructs from single-multi description.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knots = vec![0.0, 1.0, 2.0, 3.0];
    /// let mults = vec![3, 1, 4, 2];
    /// let knot_vec = KnotVec::from_single_multi(knots, mults).unwrap();
    /// assert_eq!(knot_vec, KnotVec::from(vec![0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0, 3.0, 3.0]));
    /// ```
    pub fn from_single_multi(knots: Vec<f64>, mults: Vec<usize>) -> Result<KnotVec> {
        if !is_sorted(&knots) {
            return Err(Error::NotSortedVector);
        }

        let mut vec = Vec::new();
        for i in 0..knots.len() {
            for _ in 0..mults[i] {
                vec.push(knots[i]);
            }
        }
        Ok(KnotVec(vec))
    }
    /// Constructs from `Vec<f64>`. do not sort, only check sorted.
    pub fn try_from(vec: Vec<f64>) -> Result<KnotVec> {
        match is_sorted(&vec) {
            true => Ok(KnotVec(vec)),
            false => Err(Error::NotSortedVector),
        }
    }

    /// Constructs the knot vector for the bezier spline.
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// assert_eq!(
    ///     *KnotVec::bezier_knot(3),
    ///     vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
    /// );
    /// ```
    pub fn bezier_knot(degree: usize) -> KnotVec {
        let mut vec = vec![0.0; degree + 1];
        vec.extend(std::iter::repeat_n(1.0, degree + 1));
        KnotVec(vec)
    }

    /// Constructs the uniform knot vector
    /// # Examples
    /// ```
    /// use truck_geometry::prelude::*;
    /// assert_eq!(
    ///     *KnotVec::uniform_knot(2, 5),
    ///     vec![0.0, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0],
    /// );
    /// ```
    pub fn uniform_knot(degree: usize, division: usize) -> KnotVec {
        let mut vec = vec![0.0; degree + 1];
        vec.extend((1..division).map(|i| i as f64 / division as f64));
        vec.extend(std::iter::repeat_n(1.0, degree + 1));
        KnotVec(vec)
    }
}

impl From<Vec<f64>> for KnotVec {
    /// constructs from `Vec<f64>`. The vector will sorted by the order.
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from(vec![1.0, 0.0, 3.0, 2.0]);
    /// let arr : Vec<f64> = knot_vec.into();
    /// assert_eq!(arr, vec![0.0, 1.0, 2.0, 3.0]);
    /// ```
    fn from(mut vec: Vec<f64>) -> KnotVec {
        vec.sort_by(|a, b| a.partial_cmp(b).unwrap());
        KnotVec(vec)
    }
}

impl From<&[f64]> for KnotVec {
    /// Constructs by the reference of vector. The clone of vector is sorted by the order.
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from([1.0, 0.0, 3.0, 2.0].as_slice());
    /// let arr : Vec<f64> = knot_vec.into();
    /// assert_eq!(arr, vec![0.0, 1.0, 2.0, 3.0]);
    /// ```
    #[inline(always)]
    fn from(vec: &[f64]) -> KnotVec {
        let mut copy_vec = vec.to_vec();
        copy_vec.sort_by(|a, b| a.partial_cmp(b).unwrap());
        KnotVec(copy_vec)
    }
}

impl From<&Vec<f64>> for KnotVec {
    /// Constructs by the reference of vector. The clone of vector is sorted by the order.
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let knot_vec = KnotVec::from(&vec![1.0, 0.0, 3.0, 2.0]);
    /// let arr : Vec<f64> = knot_vec.into();
    /// assert_eq!(arr, vec![0.0, 1.0, 2.0, 3.0]);
    /// ```
    #[inline(always)]
    fn from(vec: &Vec<f64>) -> KnotVec {
        let mut copy_vec = vec.clone();
        copy_vec.sort_by(|a, b| a.partial_cmp(b).unwrap());
        KnotVec(copy_vec)
    }
}

impl From<KnotVec> for Vec<f64> {
    /// `KnotVec` into `Vec<f64>`
    /// ```
    /// use truck_geometry::prelude::KnotVec;
    /// let vec = vec![0.0, 1.0, 2.0, 3.0];
    /// let knot_vec = KnotVec::from(&vec);
    /// let vec0 : Vec<f64> = knot_vec.into();
    /// assert_eq!(vec, vec0);
    /// ```
    #[inline(always)]
    fn from(knotvec: KnotVec) -> Vec<f64> { knotvec.0 }
}

impl FromIterator<f64> for KnotVec {
    #[inline(always)]
    fn from_iter<I: IntoIterator<Item = f64>>(iter: I) -> KnotVec {
        KnotVec::try_from(iter.into_iter().collect::<Vec<_>>()).unwrap()
    }
}

impl<'a> IntoIterator for &'a KnotVec {
    type Item = &'a f64;
    type IntoIter = std::slice::Iter<'a, f64>;
    #[inline(always)]
    fn into_iter(self) -> Self::IntoIter { self.0.iter() }
}

impl std::ops::Deref for KnotVec {
    type Target = Vec<f64>;
    #[inline(always)]
    fn deref(&self) -> &Vec<f64> { &self.0 }
}

impl AsRef<[f64]> for KnotVec {
    #[inline(always)]
    fn as_ref(&self) -> &[f64] { &self.0 }
}

impl<'de> Deserialize<'de> for KnotVec {
    fn deserialize<D>(deserializer: D) -> std::result::Result<Self, D::Error>
    where D: serde::Deserializer<'de> {
        let vec = Vec::<f64>::deserialize(deserializer)?;
        Self::try_from(vec).map_err(serde::de::Error::custom)
    }
}

impl BasisWindow {
    /// Returns the base index
    #[inline(always)]
    pub const fn base(&self) -> usize { self.base }
    /// Extracts a slice containing the entire vector.
    #[inline(always)]
    pub fn as_slice(&self) -> &[f64] {
        match &self.window {
            AltVec::Inline(x) => &x[..self.len],
            AltVec::Heap(x) => &x[..self.len],
        }
    }
    #[inline(always)]
    fn empty(total_len: usize) -> Self {
        Self {
            base: 0,
            window: AltVec::Inline([0.0; 32]),
            len: 0,
            total_len,
        }
    }
    #[inline(always)]
    fn new(base: usize, window: AltVec<f64>, len: usize, total_len: usize) -> Self {
        Self {
            base,
            window,
            len,
            total_len,
        }
    }
    /// Returns the full array of basis function values, including zeros.
    pub fn to_full_array(&self) -> Vec<f64> {
        let mut res = vec![0.0; self.total_len];
        let (s, g) = (self.base, self.base + self.len);
        res[s..g].copy_from_slice(self.as_slice());
        res
    }
}

impl AsRef<[f64]> for BasisWindow {
    #[inline(always)]
    fn as_ref(&self) -> &[f64] { self.as_slice() }
}

/// Whether `knots` is sorted and free of NaN, which is out of order with every value.
fn is_sorted(knots: &[f64]) -> bool {
    knots.iter().all(|knot| !knot.is_nan()) && knots.windows(2).all(|pair| pair[0] <= pair[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floor_is_the_last_knot_not_above() {
        let knot_vec = KnotVec::from(vec![-1.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 2.0, 3.0, 3.0]);
        let linear = |x: f64| knot_vec.iter().rposition(|t| *t <= x);
        let mut samples = vec![-2.0, 4.0, f64::NEG_INFINITY, f64::INFINITY, f64::NAN];
        samples.extend(knot_vec.iter().copied());
        samples.extend((0..=100).map(|i| -1.5 + 5.0 * i as f64 / 100.0));
        for x in samples {
            assert_eq!(knot_vec.floor(x), linear(x), "x = {x}");
        }
        assert_eq!(KnotVec::new().floor(0.0), None);
    }

    #[test]
    fn nan_knots_are_rejected() {
        let not_sorted = |result: Result<KnotVec>| matches!(result, Err(Error::NotSortedVector));
        assert!(not_sorted(KnotVec::try_from(vec![0.0, f64::NAN, 1.0])));
        assert!(not_sorted(KnotVec::try_from(vec![f64::NAN])));
        assert!(not_sorted(KnotVec::from_single_multi(
            vec![0.0, f64::NAN],
            vec![1, 1]
        )));
    }
}
