//! An axial frustum centered on a wall of a rectangular prism.
use super::*;

struct Frustum {
    p: Point3,
    d: Vector3,
    r: f64,
    s: f64,
    h: f64,
}

impl Frustum {
    fn recognize(shell: &Shell) -> Option<Self> {
        let mut cone = None;
        let mut caps = Vec::new();
        for f in shell.iter() {
            let (support, forward) = f.surface().elementary()?;
            match support {
                Elementary::Cone {
                    apex,
                    axis,
                    half_angle,
                } if forward == f.orientation() => {
                    let slope = half_angle.tan();
                    if cone.is_some_and(|(p, d, t): (Point3, Vector3, f64)| {
                        p.distance(apex) > 1e-9
                            || (axis + d).magnitude() > 1e-10
                            || (slope - t).abs() > 1e-10
                    }) {
                        return None;
                    }
                    cone = Some((apex, -axis, slope));
                }
                Elementary::Plane(_) => caps.push(f),
                _ => return None,
            }
        }
        let (apex, d, slope) = cone?;
        let mut ends = Vec::new();
        for cap in caps {
            let Surface::Plane(pl) = cap.oriented_surface() else {
                return None;
            };
            let h = (apex - pl.origin()).dot(d);
            let center = apex - h * d;
            if cap.absolute_boundaries().len() != 1 || pl.normal().cross(d).magnitude() > 1e-10 {
                return None;
            }
            let mut turn = 0.;
            for edge in cap.edge_iter() {
                let Curve::Conic(arc) = edge.oriented_curve() else {
                    return None;
                };
                let (p, r, n) = round_circle(&arc)?;
                if p.distance(center) > 1e-9
                    || (r - h * slope).abs() > 1e-9
                    || n.cross(d).magnitude() > 1e-10
                {
                    return None;
                }
                let (a, b) = arc.range_tuple();
                turn += (b - a) * n.dot(pl.normal()) * if arc.orientation() { 1. } else { -1. };
            }
            if (turn - std::f64::consts::TAU).abs() > 1e-9 {
                return None;
            }
            ends.push((h, pl.normal().dot(d)));
        }
        ends.sort_by(|x, y| x.0.total_cmp(&y.0));
        let [(b, nb), (a, na)] = *ends.as_slice() else {
            return None;
        };
        if b * slope <= TOLERANCE || a - b <= TOLERANCE || na > 0. || nb < 0. {
            return None;
        }
        Some(Self {
            p: apex - a * d,
            d,
            r: a * slope,
            s: b * slope,
            h: a - b,
        })
    }
}

// A boundary patch between two generators, followed around its perimeter.
fn patch(
    out: &mut Assembly,
    left: Curve,
    right: Curve,
    flip: bool,
    source: Option<FaceID>,
) -> Option<()> {
    let (a, b) = (left.front(), right.front());
    let (u, v) = (left.back(), right.back());
    let mut wire = Wire::new();
    if let Some(e) = out.line(a, b) {
        wire.push_back(e);
    }
    wire.push_back(out.edge(right)?);
    if let Some(e) = out.line(v, u) {
        wire.push_back(e);
    }
    wire.push_back(out.edge(left)?.inverse());
    let surface = builder::try_attach_plane(std::slice::from_ref(&wire))
        .ok()?
        .surface();
    out.add(wire, surface, source)?;
    if flip {
        out.shell.last_mut()?.invert();
    }
    Some(())
}

pub(super) fn solve(block: &Shell, cone: &Shell, op: Op, cone_first: bool) -> Option<Solution> {
    if block.len() != 6 {
        return None;
    }
    let Frustum { p, d, r, s, h } = Frustum::recognize(cone)?;
    let planes = convex::planes(block)?;
    if cone_first
        && planes.iter().any(|(n, q, _)| {
            n.cross(d).magnitude() < 1e-10
                && (p - *q).dot(*n).min((p + h * d - *q).dot(*n)) >= -1e-9
        })
    {
        return Some(SubtractionResult {
            solid: Solid::try_new(vec![cone.clone()]).ok()?,
            removed_material: false,
            face_sources: cone.iter().map(|f| (f.id(), f.id())).collect(),
        });
    }
    let y = -planes
        .iter()
        .find(|(n, q, _)| n.dot(d).abs() < 1e-10 && (p - *q).dot(*n).abs() < 1e-9)?
        .0;
    let x = y.cross(d);
    let plane = |dir: Vector3| {
        planes
            .iter()
            .find(|(n, _, _)| (*n - dir).magnitude() < 1e-10)
            .map(|(n, q, id)| ((*q - p).dot(*n), *id))
    };
    let (w, plus) = plane(x)?;
    let (depth, back) = plane(y)?;
    let (width, minus) = plane(-x)?;
    if (w - width).abs() > 1e-9
        || depth < r + TOLERANCE
        || plane(-d)?.0.abs() > 1e-9
        || (plane(d)?.0 - h).abs() > 1e-9
    {
        return None;
    }
    let clipped = r > w + 1e-9;
    if (clipped && (s - w).abs() > 1e-9) || (!clipped && !cone_first) {
        return None;
    }
    let mut out = Assembly::default();
    let straight = |a, b| Curve::Line(Line(a, b));
    let corner = |a: f64, b: f64| {
        let q = p + a * x + b * y;
        straight(q, q + h * d)
    };
    let seam = |sign: f64| {
        let u = sign * x;
        if !clipped {
            return Some(straight(p + r * u, p + h * d + s * u));
        }
        // rho² - y² = w². The endpoint tangents intersect on the small
        // cap and the rational quadratic weight is cosh(half the rapidity).
        let length = (r * r - w * w).sqrt();
        let a = p + w * u + length * y;
        let b = p + h * d + w * u;
        let mid = b + w * (r - w) / length * y;
        let weight = ((r + w) / (2. * w)).sqrt();
        let curve = BSplineCurve::try_new(
            KnotVec::bezier_knot(2),
            vec![
                a.to_homogeneous(),
                mid.to_homogeneous() * weight,
                b.to_homogeneous(),
            ],
        )
        .ok()?;
        Some(Curve::NurbsCurve(NurbsCurve::new(curve)))
    };
    let (left, right) = (seam(-1.)?, seam(1.)?);
    let front = op == Op::Common || (op == Op::Cut && !cone_first);
    let (a, b, dir) = if front {
        (&right, &left, y)
    } else {
        (&left, &right, -y)
    };
    let arc = |q: Point3, t: Point3, via: Point3| {
        let e: Edge = builder::circle_arc(&builder::vertex(q), &builder::vertex(t), via);
        e.curve()
    };
    let bottom = arc(a.front(), b.front(), p + r * dir);
    let top = arc(a.back(), b.back(), p + h * d + s * dir);
    let generator = straight(p + h * d - s * dir, p - r * dir);
    let surface = RevolutedCurve::by_revolution(generator, p, d);
    let wall = vec![
        out.edge(bottom)?,
        out.edge(b.clone())?,
        out.edge(top)?.inverse(),
        out.edge(a.clone())?.inverse(),
    ];
    out.add(wall.into(), Processor::new(surface).into(), None)?;
    if op == Op::Cut && !cone_first {
        out.shell.last_mut()?.invert();
    }
    if op == Op::Common || cone_first {
        let (l, m) = if clipped {
            (corner(-w, 0.), corner(w, 0.))
        } else {
            (left.clone(), right.clone())
        };
        patch(
            &mut out,
            l.clone(),
            m.clone(),
            cone_first,
            Some(plane(-y)?.1),
        )?;
        if clipped {
            patch(&mut out, m, right, cone_first, Some(plus))?;
            patch(&mut out, left, l, cone_first, Some(minus))?;
        }
    } else {
        patch(&mut out, right, corner(w, depth), false, Some(plus))?;
        patch(
            &mut out,
            corner(w, depth),
            corner(-w, depth),
            false,
            Some(back),
        )?;
        patch(&mut out, corner(-w, depth), left, false, Some(minus))?;
    }
    for wire in out.shell.extract_boundaries() {
        let face: Face = builder::try_attach_plane(&[wire.inverse()]).ok()?;
        if op == Op::Common || (op == Op::Cut && !cone_first) {
            out.sources
                .insert(face.id(), plane(face.oriented_surface().normal(0., 0.))?.1);
        }
        out.shell.push(face);
    }
    out.finish()
}
