use crate::{errors::Error::InvalidFill, *};

type Field = BSplineCurve<Vector4>;

/// Fill with optional adjacent support surfaces, in wire order. `None` is Position.
///
/// The Position-only route is exactly [`builder::try_fill`]. Tangent constraints use
/// a homogeneous Hermite-Coons correction with shared corner twists. Boundary curves
/// and topology are unchanged. Cross fields are adaptively approximated and checked
/// against the supports to `angular_tolerance` (radians); this is G1, not G2.
/// Incompatible corner planes, missing support geometry and singular patches fail.
pub fn try_fill_with_tangency(
    wire: &Wire,
    supports: &[Option<Surface>],
    tolerance: f64,
    angular_tolerance: f64,
) -> Result<Face> {
    let base = builder::try_fill(wire, tolerance)?;
    constrain(
        base,
        supports,
        tolerance,
        angular_tolerance,
        &[0.0, 1.0],
        &[0.0, 1.0],
    )
}

pub(super) fn constrain(
    base: Face,
    supports: &[Option<Surface>],
    tolerance: f64,
    angular_tolerance: f64,
    un: &[f64],
    vn: &[f64],
) -> Result<Face> {
    let boundaries = base.boundaries();
    let wire = &boundaries[0];
    if supports.len() != wire.len() {
        return Err(InvalidFill("one boundary condition is required per edge"));
    }
    if !angular_tolerance.is_finite() || angular_tolerance <= 0.0 || angular_tolerance > 0.1 {
        return Err(InvalidFill("angular tolerance must be in (0, 0.1] radians"));
    }
    if supports.iter().all(Option::is_none) {
        return Ok(base);
    }
    let Surface::NurbsSurface(original) = base.surface() else {
        unreachable!()
    };
    let normal = |side: usize, t: f64| -> Result<Option<Vector3>> {
        let Some(support) = supports.get(side).and_then(Option::as_ref) else {
            return Ok(None);
        };
        let (u, v) = parameters(side, t);
        let p = original.subs(u, v);
        let uv = support
            .search_nearest_parameter(p, None, 100)
            .ok_or(InvalidFill("cannot locate boundary on tangent support"))?;
        if support.subs(uv.0, uv.1).distance(p) > tolerance {
            return Err(InvalidFill("boundary does not lie on tangent support"));
        }
        let n = support.normal(uv.0, uv.1);
        if !n.is_finite() || n.magnitude2() < 1e-24 {
            return Err(InvalidFill("singular tangent support on boundary"));
        }
        Ok(Some(n.normalize()))
    };
    // Both incident exact edge tangents must lie in every constrained corner plane.
    for i in 0..wire.len() {
        let previous = (i + wire.len() - 1) % wire.len();
        let a = normal(i, if i < 2 { 0.0 } else { 1.0 })?;
        let b = normal(previous, if previous < 2 { 1.0 } else { 0.0 })?;
        let current = wire[i].oriented_curve();
        let prior = wire[previous].oriented_curve();
        let tangents = [
            current.der(current.range_tuple().0),
            prior.der(prior.range_tuple().1),
        ];
        for n in [a, b].into_iter().flatten() {
            if tangents.iter().any(|d| {
                !d.is_finite()
                    || d.magnitude2() < 1e-24
                    || n.dot(d.normalize()).abs() > angular_tolerance.sin() * 0.1
            }) {
                return Err(InvalidFill(
                    "incompatible tangent planes at boundary corner",
                ));
            }
        }
        if let (Some(n), Some(m)) = (a, b) {
            if n.cross(m).magnitude() > angular_tolerance.sin() * 0.1 {
                return Err(InvalidFill(
                    "incompatible neighbouring tangent planes at corner",
                ));
            }
        }
    }
    let field = |side: usize, t: f64| -> Result<Vector4> {
        let Some(n) = normal(side, t)? else {
            return Ok(Vector4::zero());
        };
        let (u, v) = parameters(side, t);
        let d = if side.is_multiple_of(2) {
            original.vder(u, v)
        } else {
            original.uder(u, v)
        };
        // Keep the rational denominator unchanged: homogeneous delta = weight * delta xyz.
        let w = original.non_rationalized().subs(u, v).w;
        Ok((-n * n.dot(d) * w).extend(0.0))
    };
    for side in 0usize..4 {
        let nodes = if side.is_multiple_of(2) { un } else { vn };
        for &t in &nodes[1..nodes.len() - 1] {
            let (u, v) = parameters(side, t);
            let scale = original
                .uder(u, v)
                .magnitude()
                .max(original.vder(u, v).magnitude());
            if field(side, t)?.magnitude() > tolerance * scale.max(1.0) {
                return Err(InvalidFill(
                    "tangent support is incompatible with an interior network curve",
                ));
            }
        }
    }
    let derivative = |side: usize, t: f64| -> Result<Vector4> {
        let a = (t - 1e-5).max(0.0);
        let b = (t + 1e-5).min(1.0);
        Ok((field(side, b)? - field(side, a)?) / (b - a))
    };
    let mut twists = [[Vector4::zero(); 2]; 2];
    for (a, row) in twists.iter_mut().enumerate() {
        for (b, twist) in row.iter_mut().enumerate() {
            let sides = [if b == 0 { 0 } else { 2 }, if a == 0 { 3 } else { 1 }];
            let count = sides
                .iter()
                .filter(|&&s| supports.get(s).is_some_and(Option::is_some))
                .count()
                .max(1);
            *twist =
                (derivative(sides[0], a as f64)? + derivative(sides[1], b as f64)?) / count as f64;
        }
    }
    for divisions in [4, 8, 16, 32, 64, 128] {
        let fields = (0usize..4)
            .map(|side| {
                let knots = if side.is_multiple_of(2) {
                    original.non_rationalized().uknot_vec()
                } else {
                    original.non_rationalized().vknot_vec()
                };
                let mut breaks = knots.iter().copied().collect::<Vec<_>>();
                let nodes = if side.is_multiple_of(2) { un } else { vn };
                breaks.extend_from_slice(nodes);
                breaks.extend((0..=divisions).map(|i| i as f64 / divisions as f64));
                breaks.sort_by(f64::total_cmp);
                breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
                let mut result: Option<Field> = None;
                for pair in breaks.windows(2) {
                    let (a, b) = (pair[0], pair[1]);
                    let value = |t: f64| {
                        if nodes.iter().any(|n| (t - n).abs() < 1e-12) {
                            Ok(Vector4::zero())
                        } else {
                            field(side, t)
                        }
                    };
                    let slope = |t| {
                        if t == 0.0 || t == 1.0 {
                            let end = usize::from(t == 1.0);
                            Ok(match side {
                                0 => twists[end][0],
                                1 => twists[1][end],
                                2 => twists[end][1],
                                _ => twists[0][end],
                            })
                        } else {
                            derivative(side, t)
                        }
                    };
                    let (p, q) = (value(a)?, value(b)?);
                    let knots = boundary::span_knots(3, a, b);
                    let span = Field::new(
                        knots,
                        vec![
                            p,
                            p + slope(a)? * ((b - a) / 3.0),
                            q - slope(b)? * ((b - a) / 3.0),
                            q,
                        ],
                    );
                    result = Some(if let Some(c) = result {
                        c.concat(&span)
                    } else {
                        span
                    });
                }
                result.ok_or(InvalidFill("empty cross-boundary field"))
            })
            .collect::<Result<Vec<_>>>()?;
        let surface = corrected(original.non_rationalized().clone(), fields, twists, un, vn);
        let mut valid = true;
        for side in 0..wire.len() {
            let knots = if side.is_multiple_of(2) {
                original.non_rationalized().uknot_vec()
            } else {
                original.non_rationalized().vknot_vec()
            };
            let mut samples = (0..=divisions * 8)
                .map(|k| k as f64 / (divisions * 8) as f64)
                .collect::<Vec<_>>();
            for span in knots.windows(2).filter(|w| w[1] > w[0]) {
                samples.extend((0..=16).map(|k| span[0] + (span[1] - span[0]) * k as f64 / 16.0));
            }
            for t in samples {
                if let Some(n) = normal(side, t)? {
                    let (u, v) = parameters(side, t);
                    let cross = surface.uder(u, v).cross(surface.vder(u, v));
                    if !cross.is_finite() {
                        valid = false;
                    } else if cross.magnitude2() <= 1e-24 {
                        if wire.len() == 3 && u == 0.0 {
                            continue;
                        }
                        valid = false;
                    } else if n.cross(cross.normalize()).magnitude() > angular_tolerance.sin() * 0.5
                    {
                        valid = false;
                    }
                }
            }
        }
        if valid {
            for i in 1..32 {
                for j in 1..32 {
                    let (u, v) = (i as f64 / 32.0, j as f64 / 32.0);
                    let cross = surface.uder(u, v).cross(surface.vder(u, v));
                    if !cross.is_finite() || cross.magnitude2() <= 1e-24 {
                        return Err(InvalidFill("tangent Coons patch has a singular interior"));
                    }
                }
            }
            return Ok(Face::new(vec![wire.clone()], surface.into()));
        }
    }
    Err(InvalidFill(
        "cross-boundary fields cannot meet tangent angular tolerance; split the boundary",
    ))
}

fn parameters(side: usize, t: f64) -> (f64, f64) {
    match side {
        0 => (t, 0.0),
        1 => (1.0, t),
        2 => (t, 1.0),
        _ => (0.0, t),
    }
}

fn corrected(
    mut base: BSplineSurface<Vector4>,
    fields: Vec<Field>,
    twists: [[Vector4; 2]; 2],
    un: &[f64],
    vn: &[f64],
) -> NurbsSurface<Vector4> {
    let basis = |nodes: &[f64], end: bool| {
        let mut result: Option<Field> = None;
        for (i, pair) in nodes.windows(2).enumerate() {
            let h = pair[1] - pair[0];
            let mut points = vec![Vector4::zero(); 4];
            if !end && i == 0 {
                points[1].x = h / 3.0;
            }
            if end && i == nodes.len() - 2 {
                points[2].x = -h / 3.0;
            }
            let knots = boundary::span_knots(3, pair[0], pair[1]);
            let c = Field::new(knots, points);
            result = Some(if let Some(r) = result {
                r.concat(&c)
            } else {
                c
            });
        }
        result.unwrap()
    };
    let template = |u: bool| {
        Field::new(
            if u {
                base.uknot_vec().clone()
            } else {
                base.vknot_vec().clone()
            },
            vec![
                Vector4::zero();
                if u {
                    base.control_points().len()
                } else {
                    base.control_points()[0].len()
                }
            ],
        )
    };
    let mut us = vec![
        template(true),
        fields[0].clone(),
        fields[2].clone(),
        basis(un, false),
        basis(un, true),
    ];
    let mut vs = vec![
        template(false),
        fields[3].clone(),
        fields[1].clone(),
        basis(vn, false),
        basis(vn, true),
    ];
    let align = |curves: &mut Vec<Field>| {
        let mut template = curves[0].clone();
        for c in curves.iter_mut() {
            template.syncro_degree(c);
            template.syncro_knots(c);
        }
        for c in curves {
            template.syncro_degree(c);
            template.syncro_knots(c);
        }
    };
    align(&mut us);
    align(&mut vs);
    while base.udegree() < us[0].degree() {
        base.elevate_udegree();
    }
    while base.vdegree() < vs[0].degree() {
        base.elevate_vdegree();
    }
    for (u, knots) in [(true, us[0].knot_vec()), (false, vs[0].knot_vec())] {
        let mut previous = f64::NEG_INFINITY;
        for &t in knots.iter() {
            if t == previous {
                continue;
            }
            previous = t;
            let want = knots.iter().filter(|&&k| k == t).count();
            let have = if u {
                base.uknot_vec()
            } else {
                base.vknot_vec()
            }
            .iter()
            .filter(|&&k| k == t)
            .count();
            for _ in have..want {
                if u {
                    base.add_uknot(t);
                } else {
                    base.add_vknot(t);
                }
            }
        }
    }
    let mut points = base.control_points().clone();
    // Boolean sum of transverse Hermite strips, subtracting their shared twists once.
    for (i, row) in points.iter_mut().enumerate() {
        for (j, p) in row.iter_mut().enumerate() {
            for a in 0..2 {
                *p += us[1 + a].control_points()[i] * vs[3 + a].control_points()[j].x;
                *p += vs[1 + a].control_points()[j] * us[3 + a].control_points()[i].x;
                for b in 0..2 {
                    *p -= twists[a][b]
                        * us[3 + a].control_points()[i].x
                        * vs[3 + b].control_points()[j].x;
                }
            }
        }
    }
    NurbsSurface::new(BSplineSurface::new(
        (base.uknot_vec().clone(), base.vknot_vec().clone()),
        points,
    ))
}
