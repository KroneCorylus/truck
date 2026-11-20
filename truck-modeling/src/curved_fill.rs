use crate::*;

/// A G0 Coons face with three or four exact boundary edges.
///
/// The wire must be oriented, closed and connected. Three sides collapse the fourth
/// parameter side to the first vertex; no extra topological edge is created. Curves
/// without an exact NURBS form, non-positive weights and other side counts are rejected.
/// Input edges (including their topology IDs) are retained for sewing.
/// This does not impose tangent continuity or repair self-intersecting boundaries.
pub fn try_fill(wire: &Wire, tolerance: f64) -> Result<Face> {
    use errors::Error::InvalidFill;
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(InvalidFill("tolerance must be finite and positive"));
    }
    if !(3..=4).contains(&wire.len()) {
        return Err(InvalidFill(
            "curved Fill requires exactly three or four boundary edges",
        ));
    }
    let _ = truck_topology::Face::try_new(vec![wire.clone()], ())?;
    let mut curves = Vec::new();
    for edge in wire {
        let curve = edge.oriented_curve();
        if edge.front().point().distance(edge.back().point()) <= tolerance {
            return Err(InvalidFill("boundary contains a collapsed edge"));
        }
        if curve.front().distance(edge.front().point()) > tolerance
            || curve.back().distance(edge.back().point()) > tolerance
        {
            return Err(InvalidFill(
                "boundary curve endpoints do not match their vertices",
            ));
        }
        let mut lifted = curve.try_lift_up().ok_or(InvalidFill(
            "boundary curve has no exact NURBS form (intersection curves and pcurves are unsupported)",
        ))?;
        lifted.clamp().knot_normalize();
        if lifted.degree() == 0
            || lifted
                .control_points()
                .iter()
                .any(|p| !p.is_finite() || p.w <= 0.0)
        {
            return Err(InvalidFill(
                "boundary requires finite control points and positive weights",
            ));
        }
        curves.push(unit_end_weights(lifted));
    }
    if curves.len() == 3 {
        let p = wire.front().unwrap().front().point().to_vec().extend(1.0);
        curves.push(BSplineCurve::new(KnotVec::bezier_knot(1), vec![p, p]));
    }
    // Match corners in homogeneous coordinates as well as in Euclidean space.
    // Moving only the endpoint within tolerance also reconciles roundoff at shared vertices.
    for (i, curve) in curves.iter_mut().enumerate() {
        let start = wire[i % wire.len()].front().point().to_vec().extend(1.0);
        let end = if i < wire.len() {
            wire[i].back().point().to_vec().extend(1.0)
        } else {
            start
        };
        *curve.control_points_mut().next().unwrap() = start;
        *curve.control_points_mut().last().unwrap() = end;
    }
    let surface = coons(curves.try_into().unwrap())?;
    Ok(Face::new(vec![wire.clone()], surface.into()))
}

pub(super) fn coons(curves: [BSplineCurve<Vector4>; 4]) -> Result<NurbsSurface<Vector4>> {
    use errors::Error::InvalidFill;
    let [mut bottom, mut right, mut top, mut left]: [_; 4] = curves;
    top.invert();
    left.invert();
    bottom.syncro_degree(&mut top);
    bottom.syncro_knots(&mut top);
    left.syncro_degree(&mut right);
    left.syncro_knots(&mut right);
    let greville = |curve: &BSplineCurve<Vector4>, i: usize| {
        let degree = curve.degree();
        (1..=degree).map(|j| curve.knot_vec()[i + j]).sum::<f64>() / degree as f64
    };
    let (p00, p10, p01, p11) = (bottom.front(), bottom.back(), top.front(), top.back());
    let controls = bottom
        .control_points()
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let u = greville(&bottom, i);
            left.control_points()
                .iter()
                .enumerate()
                .map(|(j, l)| {
                    let v = greville(&left, j);
                    let bilinear = p00 * ((1.0 - u) * (1.0 - v))
                        + p10 * (u * (1.0 - v))
                        + p01 * ((1.0 - u) * v)
                        + p11 * (u * v);
                    *b * (1.0 - v)
                        + top.control_points()[i] * v
                        + *l * (1.0 - u)
                        + right.control_points()[j] * u
                        - bilinear
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    if controls
        .iter()
        .flatten()
        .any(|p| !p.is_finite() || p.w <= 0.0)
    {
        return Err(InvalidFill(
            "Coons patch has non-positive weights; split the boundary",
        ));
    }
    let surface = NurbsSurface::new(BSplineSurface::new(
        (bottom.knot_vec().clone(), left.knot_vec().clone()),
        controls,
    ));
    for i in 1..8 {
        for j in 1..8 {
            let (u, v) = (i as f64 / 8.0, j as f64 / 8.0);
            let jacobian = surface.uder(u, v).cross(surface.vder(u, v));
            if !jacobian.is_finite() || jacobian.magnitude2() <= f64::MIN_POSITIVE {
                return Err(InvalidFill(
                    "Coons patch has a singular interior; split the boundary",
                ));
            }
        }
    }
    Ok(surface)
}

// Multiplication by a positive linear scalar preserves the rational curve and its
// parameterization, while giving every corner weight 1. Apply the Bernstein product
// on each Bezier span so unequal endpoint weights work without a curve fit.
pub(super) fn unit_end_weights(curve: BSplineCurve<Vector4>) -> BSplineCurve<Vector4> {
    let (a, b) = (curve.front().w.recip(), curve.back().w.recip());
    if (a - b).abs() <= f64::EPSILON * a.abs().max(b.abs()) {
        let mut curve = curve;
        for p in curve.control_points_mut() {
            *p *= a;
        }
        return curve;
    }
    let mut result: Option<BSplineCurve<Vector4>> = None;
    for span in curve.bezier_decomposition() {
        let (s, t) = span.range_tuple();
        let (f, g) = (a * (1.0 - s) + b * s, a * (1.0 - t) + b * t);
        let n = span.degree() + 1;
        let points = (0..=n)
            .map(|k| {
                let mut p = Vector4::zero();
                if k < n {
                    p += span.control_points()[k] * (f * (n - k) as f64 / n as f64);
                }
                if k > 0 {
                    p += span.control_points()[k - 1] * (g * k as f64 / n as f64);
                }
                p
            })
            .collect();
        let mut knots = KnotVec::bezier_knot(n);
        knots.transform(t - s, s);
        let next = BSplineCurve::new(knots, points);
        if let Some(result) = &mut result {
            *result = result.concat(&next);
        } else {
            result = Some(next);
        }
    }
    result.unwrap()
}
