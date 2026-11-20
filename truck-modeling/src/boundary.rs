use crate::curved_fill::{coons, unit_end_weights};
use crate::errors::Error;
use crate::*;

fn invalid(message: impl Into<String>) -> Error {
    Error::InvalidBoundary(message.into())
}

/// One smooth NURBS face through an ordered rectangular network of exact curves.
///
/// U curves run from the first V curve to the last; V curves run from the first
/// U curve to the last. Individual curves may be reversed. The outer crossings
/// must be endpoints. Smooth cubic skins interpolate every section; their Gordon
/// Boolean sum subtracts the intersection-grid interpolant. Exact smooth rational
/// reparameterization reconciles nonuniform crossings. Smooth input curves give C1
/// interior joins; input corners are retained. A 2×2 network is precisely Fill.
/// No curve fitting is used. Intersection curves and pcurves are unsupported.
pub fn try_boundary(u: &[Curve], v: &[Curve], tolerance: f64) -> Result<Face> {
    build(u, v, tolerance).map(|(face, _, _)| face)
}

/// Smooth Boundary with Position (`None`) or tangent supports in outer wire order:
/// first U, last V, last U, first V. Interior network curves remain interpolated.
/// Constraints incompatible with an incident network tangent return a diagnostic.
pub fn try_boundary_with_tangency(
    u: &[Curve],
    v: &[Curve],
    supports: &[Option<Surface>],
    tolerance: f64,
    angular_tolerance: f64,
) -> Result<Face> {
    if supports.len() != 4 {
        return Err(invalid("four outer boundary conditions are required"));
    }
    let (face, un, vn) = build(u, v, tolerance)?;
    tangent_fill::constrain(face, supports, tolerance, angular_tolerance, &un, &vn)
        .map_err(|e| invalid(e.to_string()))
}

fn build(u: &[Curve], v: &[Curve], tolerance: f64) -> Result<(Face, Vec<f64>, Vec<f64>)> {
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
    let nodes = |parameters: &[Vec<f64>]| {
        (0..parameters[0].len())
            .map(|j| parameters.iter().map(|ts| ts[j]).sum::<f64>() / parameters.len() as f64)
            .collect::<Vec<_>>()
    };
    let (un, vn) = (nodes(&ut), nodes(&vt));
    let prepare = |curves: &[NurbsCurve<Vector4>], ts: &[Vec<f64>], nodes: &[f64]| {
        curves
            .iter()
            .zip(ts)
            .map(|(c, ts)| reparameterize(c, ts, nodes))
            .collect::<Result<Vec<_>>>()
    };
    let (mut uc, mut vc) = if u.len() == 2 && v.len() == 2 {
        (
            us.iter()
                .map(|c| unit_end_weights(c.non_rationalized().clone()))
                .collect::<Vec<_>>(),
            vs.iter()
                .map(|c| unit_end_weights(c.non_rationalized().clone()))
                .collect::<Vec<_>>(),
        )
    } else {
        (prepare(&us, &ut, &un)?, prepare(&vs, &vt, &vn)?)
    };
    let surface = if u.len() == 2 && v.len() == 2 {
        let mut top = uc[1].clone();
        let mut left = vc[0].clone();
        top.invert();
        left.invert();
        coons([uc[0].clone(), vc[1].clone(), top, left]).map_err(|e| invalid(e.to_string()))?
    } else {
        gordon(&mut uc, &mut vc, &un, &vn, &grid)?
    };
    let boundary_curve =
        |curve: &BSplineCurve<Vector4>| Curve::from(NurbsCurve::new(curve.clone()));
    let (m, n) = (u.len() - 1, v.len() - 1);
    let wire: Wire = vec![
        Edge::new(&grid[0][0], &grid[0][n], boundary_curve(&uc[0])),
        Edge::new(&grid[0][n], &grid[m][n], boundary_curve(&vc[n])),
        Edge::new(&grid[m][0], &grid[m][n], boundary_curve(&uc[m])).inverse(),
        Edge::new(&grid[0][0], &grid[m][0], boundary_curve(&vc[0])).inverse(),
    ]
    .into();
    Ok((Face::new(vec![wire], surface.into()), un, vn))
}

type HCurve = BSplineCurve<Vector4>;

pub(super) fn span_knots(degree: usize, a: f64, b: f64) -> KnotVec {
    KnotVec::from([vec![a; degree + 1], vec![b; degree + 1]].concat())
}

pub(super) fn compatible(curves: &mut [HCurve]) {
    let mut template = curves[0].clone();
    for curve in curves.iter_mut() {
        template.syncro_degree(curve);
        template.syncro_knots(curve);
    }
    for curve in curves {
        template.syncro_degree(curve);
        template.syncro_knots(curve);
    }
}

// Local quadratic section slopes give a C1 cubic interpolant (linear for two
// sections). In particular three sections reproduce quadratic analytic patches.
fn cardinal(nodes: &[f64], index: usize) -> HCurve {
    let values = (0..nodes.len())
        .map(|i| f64::from(i == index))
        .collect::<Vec<_>>();
    let slope = |i: usize| {
        if nodes.len() == 2 {
            return values[1] - values[0];
        }
        let start = i.saturating_sub(1).min(nodes.len() - 3);
        (start..start + 3)
            .map(|j| {
                let others = (start..start + 3).filter(|&k| k != j).collect::<Vec<_>>();
                values[j] * (2.0 * nodes[i] - nodes[others[0]] - nodes[others[1]])
                    / ((nodes[j] - nodes[others[0]]) * (nodes[j] - nodes[others[1]]))
            })
            .sum()
    };
    let mut result: Option<HCurve> = None;
    for i in 0..nodes.len() - 1 {
        let h = nodes[i + 1] - nodes[i];
        let knots = span_knots(3, nodes[i], nodes[i + 1]);
        let c = HCurve::new(
            knots,
            [
                values[i],
                values[i] + h * slope(i) / 3.0,
                values[i + 1] - h * slope(i + 1) / 3.0,
                values[i + 1],
            ]
            .map(|x| Vector4::new(x, 0.0, 0.0, 0.0))
            .to_vec(),
        );
        result = Some(if let Some(r) = result {
            r.concat(&c)
        } else {
            c
        });
    }
    result.unwrap()
}

fn gordon(
    uc: &mut [HCurve],
    vc: &mut [HCurve],
    un: &[f64],
    vn: &[f64],
    grid: &[Vec<Vertex>],
) -> Result<NurbsSurface<Vector4>> {
    let mut us = (0..un.len()).map(|i| cardinal(un, i)).collect::<Vec<_>>();
    let mut vs = (0..vn.len()).map(|i| cardinal(vn, i)).collect::<Vec<_>>();
    let mut all = uc.iter().chain(&us).cloned().collect::<Vec<_>>();
    compatible(&mut all);
    uc.clone_from_slice(&all[..uc.len()]);
    us.clone_from_slice(&all[uc.len()..]);
    let mut all = vc.iter().chain(&vs).cloned().collect::<Vec<_>>();
    compatible(&mut all);
    vc.clone_from_slice(&all[..vc.len()]);
    vs.clone_from_slice(&all[vc.len()..]);
    let controls = (0..uc[0].control_points().len())
        .map(|a| {
            (0..vc[0].control_points().len())
                .map(|b| {
                    let mut p = Vector4::zero();
                    for (i, c) in uc.iter().enumerate() {
                        p += c.control_points()[a] * vs[i].control_points()[b].x;
                    }
                    for (j, c) in vc.iter().enumerate() {
                        p += c.control_points()[b] * us[j].control_points()[a].x;
                    }
                    for (i, row) in grid.iter().enumerate() {
                        for (j, vertex) in row.iter().enumerate() {
                            p -= vertex.point().to_vec().extend(1.0)
                                * (us[j].control_points()[a].x * vs[i].control_points()[b].x);
                        }
                    }
                    p
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    if controls
        .iter()
        .flatten()
        .any(|p| !p.is_finite() || p.w <= 0.0)
    {
        return Err(invalid(
            "Gordon surface has non-positive weights; split the network",
        ));
    }
    let surface = NurbsSurface::new(BSplineSurface::new(
        (uc[0].knot_vec().clone(), vc[0].knot_vec().clone()),
        controls,
    ));
    for i in 1..32 {
        for j in 1..32 {
            let (u, v) = (i as f64 / 32.0, j as f64 / 32.0);
            let n = surface.uder(u, v).cross(surface.vder(u, v));
            if !n.is_finite() || n.magnitude2() < 1e-24 {
                return Err(invalid(
                    "Gordon surface has a singular interior; split the network",
                ));
            }
        }
    }
    Ok(surface)
}

// Bernstein product; used for exact polynomial composition and positive weight
// normalization, rather than fitting sampled points from the source curves.
fn product(points: &[Vector4], scalar: &[f64]) -> Vec<Vector4> {
    let choose = |n: usize, k: usize| (0..k).fold(1.0, |r, i| r * (n - i) as f64 / (i + 1) as f64);
    let (n, m) = (points.len() - 1, scalar.len() - 1);
    (0..=n + m)
        .map(|k| {
            (k.saturating_sub(m)..=k.min(n))
                .map(|i| {
                    points[i] * (scalar[k - i] * choose(n, i) * choose(m, k - i) / choose(n + m, k))
                })
                .sum()
        })
        .collect()
}

fn reparameterize(curve: &NurbsCurve<Vector4>, ts: &[f64], nodes: &[f64]) -> Result<HCurve> {
    let source = curve.non_rationalized();
    let spans = source.bezier_decomposition();
    let slopes = ts
        .windows(2)
        .zip(nodes.windows(2))
        .map(|(t, x)| (t[1] - t[0]) / (x[1] - x[0]))
        .collect::<Vec<_>>();
    let slope = |i: usize| {
        if i == 0 {
            slopes[0]
        } else if i == ts.len() - 1 {
            slopes[i - 1]
        } else {
            2.0 / (1.0 / slopes[i - 1] + 1.0 / slopes[i])
        }
    };
    let mut result: Option<HCurve> = None;
    for i in 0..ts.len() - 1 {
        let (x, y) = (nodes[i], nodes[i + 1]);
        let affine = (slope(i) - slopes[i]).abs() <= 8.0 * f64::EPSILON * slopes[i].abs()
            && (slope(i + 1) - slopes[i]).abs() <= 8.0 * f64::EPSILON * slopes[i].abs();
        let parameters = if affine {
            vec![ts[i], ts[i + 1]]
        } else {
            vec![
                ts[i],
                ts[i] + (y - x) * slope(i) / 3.0,
                ts[i + 1] - (y - x) * slope(i + 1) / 3.0,
                ts[i + 1],
            ]
        };
        let map = HCurve::new(
            KnotVec::bezier_knot(parameters.len() - 1),
            parameters
                .into_iter()
                .map(|t| Vector4::new(t, 0.0, 0.0, 0.0))
                .collect(),
        );
        let mut breaks = vec![0.0, 1.0];
        for &k in source
            .knot_vec()
            .iter()
            .filter(|&&k| k > ts[i] && k < ts[i + 1])
        {
            let (mut a, mut b) = (0.0, 1.0);
            for _ in 0..52 {
                let m = (a + b) * 0.5;
                if map.subs(m).x < k {
                    a = m;
                } else {
                    b = m;
                }
            }
            breaks.push((a + b) * 0.5);
        }
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        let (wa, wb) = (
            source.subs(ts[i]).w.recip(),
            source.subs(ts[i + 1]).w.recip(),
        );
        let weight = HCurve::new(
            KnotVec::bezier_knot(3),
            [wa, wa, wb, wb]
                .map(|t| Vector4::new(t, 0.0, 0.0, 0.0))
                .to_vec(),
        );
        for pair in breaks.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let restrict = |c: &HCurve| {
                let mut c = c.clone();
                if b < 1.0 {
                    let _ = c.cut(b);
                }
                if a > 0.0 {
                    c = c.cut(a);
                }
                c
            };
            let midpoint = map.subs((a + b) * 0.5).x;
            let c = spans
                .iter()
                .find(|span| {
                    let (s, t) = span.range_tuple();
                    midpoint >= s && midpoint <= t
                })
                .ok_or_else(|| invalid("cannot reconcile network curve parameters"))?;
            let (s, t) = c.range_tuple();
            let q = restrict(&map)
                .control_points()
                .iter()
                .map(|p| (p.x - s) / (t - s))
                .collect::<Vec<_>>();
            let r = q.iter().map(|t| 1.0 - t).collect::<Vec<_>>();
            let mut level = c
                .control_points()
                .iter()
                .map(|p| vec![*p])
                .collect::<Vec<_>>();
            while level.len() > 1 {
                level = level
                    .windows(2)
                    .map(|w| {
                        product(&w[0], &r)
                            .into_iter()
                            .zip(product(&w[1], &q))
                            .map(|(a, b)| a + b)
                            .collect()
                    })
                    .collect();
            }
            let weights = restrict(&weight)
                .control_points()
                .iter()
                .map(|p| p.x)
                .collect::<Vec<_>>();
            let points = if (wa - wb).abs() <= f64::EPSILON * wa.abs().max(wb.abs()) {
                level[0].iter().map(|p| p * wa).collect()
            } else {
                product(&level[0], &weights)
            };
            let knots = span_knots(
                points.len() - 1,
                if a == 0.0 { x } else { x + (y - x) * a },
                if b == 1.0 { y } else { x + (y - x) * b },
            );
            let next = HCurve::new(knots, points);
            result = Some(if let Some(mut c) = result {
                let mut next = next;
                c.syncro_degree(&mut next);
                c.try_concat(&next).map_err(|e| invalid(e.to_string()))?
            } else {
                next
            });
        }
    }
    result.ok_or_else(|| invalid("empty network curve"))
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
