use super::*;

// Intersect each convex face polygon with the half-spaces of the opposite
// shell. Section edges then have the same two endpoints in both polygons.
fn planes(shell: &Shell) -> Option<Vec<(Vector3, Point3, FaceID)>> {
    if shell.len() > 48 {
        return None;
    }
    let mut result = Vec::new();
    for face in shell.iter() {
        if face.absolute_boundaries().len() != 1
            || face.absolute_boundaries()[0].len() < 3
            || !face.edge_iter().all(|e| match e.curve() {
                Curve::Line(_) => true,
                Curve::NurbsCurve(c) => c.non_rationalized().control_points().len() == 2,
                Curve::BSplineCurve(c) => c.control_points().len() == 2,
                _ => false,
            })
        {
            return None;
        }
        let (Elementary::Plane(pl), outward) = face.surface().elementary()? else {
            return None;
        };
        let n = if outward == face.orientation() {
            pl.normal()
        } else {
            -pl.normal()
        };
        if !n.is_finite()
            || shell
                .vertex_iter()
                .any(|v| (v.point() - pl.origin()).dot(n) > 1e-9)
        {
            return None;
        }
        result.push((n, pl.origin(), face.id()));
    }
    Some(result)
}

pub(super) fn planar(a: &Shell, b: &Shell) -> Option<Solution> {
    let (pa, pb) = (planes(a)?, planes(b)?);
    let mut out = Assembly::default();
    for (shell, own, other, second) in [(a, &pa, &pb, false), (b, &pb, &pa, true)] {
        for (face, &(normal, origin, id)) in shell.iter().zip(own) {
            if second
                && other.iter().any(|&(n, p, _)| {
                    (n - normal).magnitude() < 1e-10 && (p - origin).dot(n).abs() < 1e-9
                })
            {
                continue;
            }
            let mut points = face.boundaries()[0]
                .iter()
                .map(|e| e.front().point())
                .collect::<Vec<_>>();
            for &(n, p, _) in other {
                let mut clipped = Vec::new();
                for i in 0..points.len() {
                    let (u, v) = (points[i], points[(i + 1) % points.len()]);
                    let (s, t) = ((u - p).dot(n), (v - p).dot(n));
                    if s <= 1e-9 {
                        clipped.push(u);
                    }
                    if (s > 1e-9 && t < -1e-9) || (s < -1e-9 && t > 1e-9) {
                        clipped.push(u + (v - u) * (s / (s - t)));
                    }
                }
                points = clipped;
            }
            // A clipping plane through a corner can emit that vertex twice.
            // Point and edge contacts contribute no boundary polygon.
            points.dedup_by(|a, b| a.distance(*b) < 1e-9);
            if points.len() > 1 && points[0].distance(*points.last()?) < 1e-9 {
                points.pop();
            }
            if points.len() < 3 {
                continue;
            }
            let wire = (0..points.len())
                .map(|i| out.line(points[i], points[(i + 1) % points.len()]))
                .collect::<Option<Wire>>()?;
            out.add(wire, face.oriented_surface(), Some(id))?;
        }
    }
    out.finish()
}

// Parallel cuts through a post, including a diametral split. A tangent
// support leaves the cylinder untouched.
pub(super) fn post(stock: &Shell, tool: &Shell) -> Option<Solution> {
    let (base, d, r, h) = through_hole::cylinder(tool)?;
    let mut lo = 0f64;
    let mut hi = h;
    let mut split = None;
    for (n, p, _) in planes(stock)? {
        let s = (p - base).dot(n);
        if n.cross(d).magnitude() < 1e-10 {
            if n.dot(d) > 0. {
                hi = hi.min(s)
            } else {
                lo = lo.max(-s)
            }
        } else if n.dot(d).abs() > 1e-10
            || (s < r - 1e-9 && (s.abs() > 1e-9 || split.replace(n).is_some()))
        {
            return None;
        }
    }
    if hi - lo <= TOLERANCE {
        return None;
    }
    let mut sources = HashMap::default();
    if lo == 0. && hi == h && split.is_none() {
        let solid = Solid::try_new(vec![tool.clone()]).ok()?;
        sources.extend(tool.iter().map(|f| (f.id(), f.id())));
        return Some(SubtractionResult {
            solid,
            removed_material: true,
            face_sources: sources,
        });
    }
    let center = base + lo * d;
    let x = if let Some(n) = split {
        d.cross(n)
    } else {
        d.cross(if d.z.abs() < 0.9 {
            Vector3::unit_z()
        } else {
            Vector3::unit_y()
        })
        .normalize()
    };
    let start = builder::vertex(center + r * x);
    let mut disk: Wire = builder::rsweep(
        &start,
        center,
        d,
        Rad(if split.is_some() {
            std::f64::consts::PI
        } else {
            std::f64::consts::TAU
        }),
        2,
    );
    if split.is_some() {
        let edge = builder::line(disk.back_vertex()?, &start);
        disk.push_back(edge);
    }
    let profile = builder::try_attach_plane(&[disk]).ok()?;
    let solid: Solid = builder::tsweep(&profile, (hi - lo) * d);
    for face in solid.face_iter() {
        if let Surface::Plane(plane) = face.oriented_surface() {
            if let Some(src)=stock.iter().chain(tool.iter()).find(|f|matches!(f.oriented_surface(),Surface::Plane(p) if p.normal().near(&plane.normal()) && (p.origin()-plane.origin()).dot(plane.normal()).abs()<1e-9)){
                sources.insert(face.id(),src.id());
            }
        }
    }
    Some(SubtractionResult {
        solid,
        removed_material: true,
        face_sources: sources,
    })
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Region {
    Common,
    Union,
    StockMinusBall,
    BallMinusStock,
}

fn quarter(center: Point3, x: Vector3, y: Vector3) -> Curve {
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::new(), (0., std::f64::consts::FRAC_PI_2)),
        Matrix4::from_cols(
            x.extend(0.),
            y.extend(0.),
            x.cross(y).normalize().extend(0.),
            center.to_homogeneous(),
        ),
    ))
}

// A sphere centred on a trihedral right corner. The three through-centre
// planes induce eight octants, irrespective of the sphere's original poles.
pub(super) fn corner(stock: &Shell, ball: &Shell, region: Region, tol: f64) -> Option<Solution> {
    use Region::*;
    let (center, r) = super::super::spherical_pocket::sphere(ball)?;
    if r <= tol.max(TOLERANCE) {
        return None;
    }
    let mut axes = Vec::new();
    for (n, p, _) in planes(stock)? {
        let h = (p - center).dot(n);
        if h.abs() < 1e-9 {
            axes.push(-n);
        } else if h < r - 1e-9 {
            return None;
        }
    }
    let [x, y, z]: [Vector3; 3] = axes.try_into().ok()?;
    if x.dot(y).abs().max(y.dot(z).abs()).max(z.dot(x).abs()) > 1e-10 {
        return None;
    }
    let mut out = Assembly::default();
    for f in stock.iter() {
        let mut poly: Vec<_> = f.boundaries()[0]
            .iter()
            .map(|e| e.front().point())
            .collect();
        let contact = poly.iter().position(|p| p.distance(center) < 1e-9);
        if let Some(index) = contact {
            poly.rotate_left(index);
        }
        let mut w = Wire::new();
        let mut surface = f.oriented_surface();
        if contact.is_some() {
            if poly[1].distance(center) < r - 1e-9 || poly.last()?.distance(center) < r - 1e-9 {
                return None;
            }
            let a = (poly[1] - center).normalize() * r;
            let b = (*poly.last()? - center).normalize() * r;
            if matches!(region, Common | BallMinusStock) {
                w.push_back(out.line(center, center + a)?);
                w.push_back(out.edge(quarter(center, a, b))?);
                w.push_back(out.line(center + b, center)?);
                if region == BallMinusStock {
                    w.invert();
                    surface.invert();
                }
            } else {
                poly[0] = center + a;
                poly.push(center + b);
                for pair in poly.windows(2) {
                    if pair[0].distance(pair[1]) > 1e-9 {
                        w.push_back(out.line(pair[0], pair[1])?);
                    }
                }
                w.push_back(out.edge(quarter(center, b, a))?);
            }
        } else if matches!(region, StockMinusBall | Union) {
            for i in 0..poly.len() {
                w.push_back(out.line(poly[i], poly[(i + 1) % poly.len()])?);
            }
        } else {
            continue;
        }
        out.add(w, surface, Some(f.id()))?;
    }
    for mask in 0..8 {
        if (mask == 0) != matches!(region, Common | StockMinusBall) {
            continue;
        }
        let [mut a, mut b, c] = [0, 1, 2].map(|i| {
            let v = r * [x, y, z][i];
            if mask & (1 << i) == 0 {
                v
            } else {
                -v
            }
        });
        if a.cross(b).dot(c) < 0. {
            std::mem::swap(&mut a, &mut b);
        }
        let meridian = quarter(center, c, a);
        let mut wire: Wire = vec![
            out.edge(quarter(center, a, b))?,
            out.edge(quarter(center, b, c))?,
            out.edge(meridian.clone())?,
        ]
        .into();
        let mut surface = Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
            meridian,
            center,
            c.normalize(),
        )));
        if region == StockMinusBall {
            wire.invert();
            surface.invert();
        }
        out.add(wire, surface, None)?;
    }
    out.finish()
}
