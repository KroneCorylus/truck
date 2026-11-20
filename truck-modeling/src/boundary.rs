use crate::curved_fill::{coons, unit_end_weights};
use crate::errors::Error;
use crate::*;

fn invalid(message: impl Into<String>) -> Error {
    Error::InvalidBoundary(message.into())
}

/// One G0 NURBS face through an ordered rectangular network of exact curves.
///
/// U curves run from the first V curve to the last; V curves run from the first
/// U curve to the last. Individual curves may be reversed. The outer crossings
/// must be endpoints. Curves are split at crossings, made compatible, and blended
/// by Coons spans joined at full knot multiplicity. Thus interior joins are G0,
/// not G1/G2. A 2×2 network is precisely [`builder::try_fill`]'s Coons patch.
/// No curve fitting is used. Intersection curves and pcurves are unsupported.
pub fn try_boundary(u: &[Curve], v: &[Curve], tolerance: f64) -> Result<Face> {
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(invalid("tolerance must be finite and positive"));
    }
    if u.len() < 2 || v.len() < 2 {
        return Err(invalid("select at least two curves in each direction"));
    }
    let lift = |curves: &[Curve]| -> Result<Vec<NurbsCurve<Vector4>>> {
        curves
            .iter()
            .map(|curve| {
                let mut curve = curve
                    .try_lift_up()
                    .ok_or_else(|| invalid("curve has no exact NURBS form"))?;
                curve.clamp().knot_normalize();
                if curve.degree() == 0
                    || curve
                        .control_points()
                        .iter()
                        .any(|p| !p.is_finite() || p.w <= 0.0)
                {
                    return Err(invalid(
                        "curves require finite controls and positive weights",
                    ));
                }
                Ok(NurbsCurve::new(curve))
            })
            .collect()
    };
    let (mut us, mut vs) = (lift(u)?, lift(v)?);
    let mut ut = vec![vec![0.0; v.len()]; u.len()];
    let mut vt = vec![vec![0.0; u.len()]; v.len()];
    for (i, a) in us.iter().enumerate() {
        for (j, b) in vs.iter().enumerate() {
            let (s, t) = crossing(a, b, tolerance).ok_or_else(|| {
                invalid(format!(
                    "U curve {} and V curve {} do not intersect consistently",
                    i + 1,
                    j + 1
                ))
            })?;
            ut[i][j] = s;
            vt[j][i] = t;
        }
    }
    let orient = |curves: &mut [NurbsCurve<Vector4>],
                  parameters: &mut [Vec<f64>],
                  direction: &str|
     -> Result<()> {
        for (i, (curve, ts)) in curves.iter_mut().zip(parameters).enumerate() {
            if ts[0] > ts[ts.len() - 1] {
                curve.invert();
                for t in ts.iter_mut() {
                    *t = 1.0 - *t;
                }
            }
            if ts.windows(2).any(|w| w[1] - w[0] <= 1e-10) {
                return Err(invalid(format!(
                    "{direction} curve {} has repeated or out-of-order crossings",
                    i + 1
                )));
            }
            if curve.front().distance(curve.subs(ts[0])) > tolerance
                || curve.back().distance(curve.subs(ts[ts.len() - 1])) > tolerance
            {
                return Err(invalid(format!(
                    "{direction} curve {} must end on the outer curves",
                    i + 1
                )));
            }
            ts[0] = 0.0;
            *ts.last_mut().unwrap() = 1.0;
        }
        Ok(())
    };
    orient(&mut us, &mut ut, "U")?;
    orient(&mut vs, &mut vt, "V")?;
    let grid: Vec<Vec<_>> = us
        .iter()
        .enumerate()
        .map(|(i, c)| {
            ut[i]
                .iter()
                .enumerate()
                .map(|(j, t)| builder::vertex(c.subs(*t).midpoint(vs[j].subs(vt[j][i]))))
                .collect()
        })
        .collect();
    let segments = |curves: &[NurbsCurve<Vector4>], parameters: &[Vec<f64>], transpose: bool| {
        curves
            .iter()
            .enumerate()
            .map(|(i, c)| {
                parameters[i]
                    .windows(2)
                    .enumerate()
                    .map(|(j, ts)| {
                        let mut segment = c.non_rationalized().clone();
                        if ts[1] < 1.0 {
                            let _ = segment.cut(ts[1]);
                        }
                        if ts[0] > 0.0 {
                            segment = segment.cut(ts[0]);
                        }
                        segment.knot_normalize();
                        let mut segment = unit_end_weights(segment);
                        let (a, b) = if transpose {
                            (&grid[j][i], &grid[j + 1][i])
                        } else {
                            (&grid[i][j], &grid[i][j + 1])
                        };
                        *segment.control_points_mut().next().unwrap() =
                            a.point().to_vec().extend(1.0);
                        *segment.control_points_mut().last().unwrap() =
                            b.point().to_vec().extend(1.0);
                        segment
                    })
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>()
    };
    let (mut uc, mut vc) = (segments(&us, &ut, false), segments(&vs, &vt, true));
    compatible(&mut uc);
    compatible(&mut vc);
    let mut patches = Vec::new();
    for j in 0..v.len() - 1 {
        let mut column = Vec::new();
        for i in 0..u.len() - 1 {
            let mut top = uc[i + 1][j].clone();
            top.invert();
            let mut left = vc[j][i].clone();
            left.invert();
            let patch = coons([uc[i][j].clone(), vc[j + 1][i].clone(), top, left])
                .map_err(|e| invalid(e.to_string()))?;
            column.push(patch.non_rationalized().clone());
        }
        patches.push(column);
    }
    let (ku, kv) = patches[0][0].knot_vecs();
    let (nu, nv) = (
        patches[0][0].control_points().len() - 1,
        patches[0][0].control_points()[0].len() - 1,
    );
    let mut controls = vec![vec![Vector4::zero(); nv * (u.len() - 1) + 1]; nu * (v.len() - 1) + 1];
    for (j, column) in patches.iter().enumerate() {
        for (i, patch) in column.iter().enumerate() {
            for (a, row) in patch.control_points().iter().enumerate() {
                for (b, p) in row.iter().enumerate() {
                    controls[j * nu + a][i * nv + b] = *p;
                }
            }
        }
    }
    let joined_knots = |knots: &KnotVec, degree: usize, count: usize| {
        let mut result = vec![0.0; degree + 1];
        for span in 0..count {
            result.extend(
                knots
                    .iter()
                    .skip(degree + 1)
                    .take(knots.len() - 2 * (degree + 1))
                    .map(|t| (span as f64 + t) / count as f64),
            );
            result.extend(vec![
                (span + 1) as f64 / count as f64;
                degree + usize::from(span + 1 == count)
            ]);
        }
        KnotVec::from(result)
    };
    let surface = NurbsSurface::new(BSplineSurface::new(
        (
            joined_knots(ku, patches[0][0].udegree(), v.len() - 1),
            joined_knots(kv, patches[0][0].vdegree(), u.len() - 1),
        ),
        controls,
    ));
    // Four topological edges retain the complete outer curves; internal spans add no seams.
    let boundary_curve = |segments: &[BSplineCurve<Vector4>]| {
        let mut result = segments[0].clone();
        let count = segments.len() as f64;
        result.parameter_transform(1.0 / count, 0.0);
        for (i, segment) in segments.iter().enumerate().skip(1) {
            let mut next = segment.clone();
            next.parameter_transform(1.0 / count, i as f64 / count);
            result = result.concat(&next);
        }
        Curve::from(NurbsCurve::new(result))
    };
    let (m, n) = (u.len() - 1, v.len() - 1);
    let wire: Wire = vec![
        Edge::new(&grid[0][0], &grid[0][n], boundary_curve(&uc[0])),
        Edge::new(&grid[0][n], &grid[m][n], boundary_curve(&vc[n])),
        Edge::new(&grid[m][0], &grid[m][n], boundary_curve(&uc[m])).inverse(),
        Edge::new(&grid[0][0], &grid[m][0], boundary_curve(&vc[0])).inverse(),
    ]
    .into();
    Ok(Face::new(vec![wire], surface.into()))
}

fn compatible(curves: &mut [Vec<BSplineCurve<Vector4>>]) {
    let mut template = curves[0][0].clone();
    for curve in curves.iter_mut().flatten() {
        template.syncro_degree(curve);
        template.syncro_knots(curve);
    }
    for curve in curves.iter_mut().flatten() {
        template.syncro_degree(curve);
        template.syncro_knots(curve);
    }
}

fn crossing(
    a: &NurbsCurve<Vector4>,
    b: &NurbsCurve<Vector4>,
    tolerance: f64,
) -> Option<(f64, f64)> {
    let mut best = (f64::INFINITY, 0.0, 0.0);
    for i in 0..=16 {
        for j in 0..=16 {
            let (s, t) = (i as f64 / 16.0, j as f64 / 16.0);
            let d = a.subs(s).distance2(b.subs(t));
            if d < best.0 {
                best = (d, s, t);
            }
        }
    }
    let (mut s, mut t) = (best.1, best.2);
    for _ in 0..100 {
        let r = a.subs(s) - b.subs(t);
        if r.magnitude() <= tolerance * 0.01 {
            return Some((s, t));
        }
        let (da, db) = (a.der(s), b.der(t));
        let (aa, ab, bb) = (da.dot(da), da.dot(db), db.dot(db));
        let det = aa * bb - ab * ab;
        if det <= f64::EPSILON * aa * bb {
            return None;
        }
        let (ra, rb) = (r.dot(da), r.dot(db));
        let ds = (-bb * ra + ab * rb) / det;
        let dt = (-ab * ra + aa * rb) / det;
        let mut factor = 1.0;
        while factor > 1e-8 {
            let (ns, nt) = (
                (s + factor * ds).clamp(0.0, 1.0),
                (t + factor * dt).clamp(0.0, 1.0),
            );
            if a.subs(ns).distance2(b.subs(nt)) < r.magnitude2() {
                s = ns;
                t = nt;
                break;
            }
            factor *= 0.5;
        }
        if factor <= 1e-8 {
            break;
        }
    }
    (a.subs(s).distance(b.subs(t)) <= tolerance).then_some((s, t))
}
