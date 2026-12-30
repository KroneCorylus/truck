use super::*;
use std::f64::consts::TAU;

// A coaxial ring crossing a post at the major radius leaves a semicircle
// in the meridian. Construct both differences from that profile.
pub(super) fn groove(post: &Shell, ring: &Shell, outside: bool) -> Option<Solution> {
    let (p, d, r, h) = through_hole::cylinder(post)?;
    let mut meridian = None;
    for face in ring.iter() {
        let (
            Elementary::Torus {
                center,
                axis,
                major,
                minor,
            },
            forward,
        ) = face.surface().elementary()?
        else {
            return None;
        };
        let height = (center - p).dot(d);
        if forward != face.orientation()
            || axis.cross(d).magnitude() > 1e-10
            || (center - p).cross(d).magnitude() > 1e-9
            || (major - r).abs() > 1e-9
            || minor <= TOLERANCE
            || minor >= r - TOLERANCE
            || height.min(h - height) <= minor + TOLERANCE
            || meridian.is_some_and(|(z, t): (f64, f64)| {
                (height - z).abs() > 1e-9 || (minor - t).abs() > 1e-9
            })
        {
            return None;
        }
        meridian = Some((height, minor));
    }
    let (z, t) = meridian?;
    let x = d
        .cross(if d.x.abs() < 0.9 {
            Vector3::unit_x()
        } else {
            Vector3::unit_y()
        })
        .normalize();
    let c = p + r * x + z * d;
    let high = builder::vertex(c + t * d);
    let low = builder::vertex(c - t * d);
    let middle = builder::vertex(c + if outside { t * x } else { -t * x });
    let mut wire = Wire::new();
    if !outside {
        wire.push_back(builder::line(&builder::vertex(p + h * d + r * x), &high));
    }
    wire.push_back(builder::circle_arc(&high, &middle, middle.point() - c));
    wire.push_back(builder::circle_arc(&middle, &low, -d));
    if outside {
        wire.push_back(builder::line(&low, &high));
    } else {
        wire.push_back(builder::line(&low, &builder::vertex(p + r * x)));
    }
    let mut shell: Shell = builder::rsweep(&wire, p, d, Rad(TAU), 4);
    let mut face_sources = HashMap::default();
    for w in shell.extract_boundaries() {
        let cap: Face = builder::try_attach_plane(&[w.inverse()]).ok()?;
        let q = w.front()?.front().point();
        let source = post.iter().find(
            |f| matches!(f.surface(), Surface::Plane(pl) if (pl.origin()-q).dot(d).abs()<1e-9),
        )?;
        face_sources.insert(cap.id(), source.id());
        shell.push(cap);
    }
    let solid = Solid::try_new(vec![shell]).ok()?;
    solid
        .is_geometric_consistent()
        .then_some(SubtractionResult {
            solid,
            removed_material: true,
            face_sources,
        })
}

// A through bore tangent to the small end of a conical boss. The outer
// rim and bore meet at one vertex, so split the annulus across the diameter.
pub(super) fn drill(stock: &Shell, tool: &Shell) -> Option<Solution> {
    let (base, d, r, h) = through_hole::cylinder(tool)?;
    let mut small = None;
    let mut bottom = None;
    let mut outside = None;
    for face in stock.iter() {
        let (support, forward) = face.surface().elementary()?;
        match support {
            Elementary::Cone {
                apex,
                axis,
                half_angle,
            } if forward == face.orientation() && (axis + d).magnitude() < 1e-9 => {
                let q = apex - d * (apex - base).dot(d);
                let t = half_angle.tan();
                let end = (apex - base).dot(d) - ((base - q).magnitude() + r) / t;
                if small.is_some_and(|(p, z): (Point3, f64)| {
                    p.distance(q) > 1e-8 || (z - end).abs() > 1e-8
                }) {
                    return None;
                }
                small = Some((q, end));
            }
            Elementary::Cylinder {
                origin,
                axis,
                radius,
            } if forward == face.orientation() && axis.cross(d).magnitude() < 1e-9 => {
                let q = origin - d * (origin - base).dot(d);
                if (q - base).magnitude() + r >= radius - TOLERANCE
                    || outside.is_some_and(|p: Point3| p.distance(q) > 1e-9)
                {
                    return None;
                }
                outside = Some(q);
            }
            Elementary::Plane(pl) if pl.normal().cross(d).magnitude() < 1e-10 => {
                if face.absolute_boundaries().len() == 1
                    && (forward == face.orientation()) != (pl.normal().dot(d) > 0.)
                    && bottom.replace(face).is_some()
                {
                    return None;
                }
            }
            _ => return None,
        }
    }
    let (q, end) = small?;
    let bottom = bottom?;
    let center = base + d * end;
    let x = (base - q).normalize();
    if !x.is_finite() || outside?.distance(q) > 1e-8 || end > h + 1e-9 {
        return None;
    }
    let top = stock.iter().find(|f| matches!(f.oriented_surface(),Surface::Plane(pl) if (pl.normal()-d).magnitude()<1e-9 && (pl.origin()-center).dot(d).abs()<1e-8))?;
    if top.absolute_boundaries().len() != 1 {
        return None;
    }
    let mut rim = top.boundaries().pop()?;
    let radius = (base - q).magnitude() + r;
    for e in &rim {
        let Curve::Conic(c) = e.curve() else {
            return None;
        };
        let (o, t, _) = round_circle(&c)?;
        if (t - radius).abs() > 1e-8 || o.distance(q + end * d) > 1e-8 {
            return None;
        }
    }
    let contact = rim
        .iter()
        .position(|e| e.front().point().distance(center + r * x) < 1e-8)?;
    rim.rotate_left(contact);
    let opposite = rim
        .iter()
        .position(|e| e.front().point().distance(q + end * d - radius * x) < 1e-8)?;
    let other = rim.split_off(opposite);
    let mut inner: Wire = builder::rsweep(rim.front()?.front(), center, d, Rad(TAU), 4);
    let split = builder::line(other.front()?.front(), inner[2].front());
    let Surface::Plane(pl) = bottom.oriented_surface() else {
        return None;
    };
    let lo = (pl.origin() - base).dot(d);
    if lo < -1e-9
        || end - lo <= TOLERANCE
        || !through_hole::disk_inside(bottom, base + lo * d, d, r)?
    {
        return None;
    }
    let mut shell: Shell = builder::tsweep(&inner, (lo - end) * d);
    let lower = shell.extract_boundaries().into_iter().find(|w| {
        w.front()
            .is_some_and(|e| (e.front().point() - base).dot(d) < (end + lo) * 0.5)
    })?;
    let mut floor = bottom.clone();
    floor.try_add_boundary(lower.inverse()).ok()?;
    let mut sources = HashMap::default();
    sources.insert(floor.id(), bottom.id());
    shell.push(floor);
    let second = inner.split_off(2);
    rim.push_back(split.clone());
    rim.extend(inner.inverse());
    let mut rest = other;
    rest.extend(second.inverse());
    rest.push_back(split.inverse());
    for wire in [rim, rest] {
        let face = Face::try_new(vec![wire], top.oriented_surface()).ok()?;
        sources.insert(face.id(), top.id());
        shell.push(face);
    }
    for face in stock.iter().filter(|f| *f != top && *f != bottom) {
        sources.insert(face.id(), face.id());
        shell.push(face.clone());
    }
    let solid = Solid::try_new(vec![shell]).ok()?;
    solid
        .is_geometric_consistent()
        .then_some(SubtractionResult {
            solid,
            removed_material: true,
            face_sources: sources,
        })
}

#[derive(Clone, Copy)]
struct Disk {
    p: Point3,
    r: f64,
}

impl Disk {
    fn contains(self, p: Point3) -> bool { self.p.distance(p) < self.r }
    fn hits(self, other: Disk, d: Vector3) -> Option<[Point3; 2]> {
        let delta = other.p - self.p;
        let h = delta.magnitude();
        if h <= (self.r - other.r).abs() + TOLERANCE || h >= self.r + other.r - TOLERANCE {
            return None;
        }
        let t = (self.r * self.r - other.r * other.r + h * h) / (2. * h);
        let foot = self.p + delta * (t / h);
        let v = d.cross(delta) * ((self.r * self.r - t * t).sqrt() / h);
        Some([foot + v, foot - v])
    }
}

// At a shared pocket depth the surviving wall arcs are those inside
// the stock disk and outside every other cutter.
pub(super) fn pockets(stock: &Shell, tool: &Shell) -> Option<Solution> {
    let (base, axis, r, h) = through_hole::cylinder(tool)?;
    let mut caps = Vec::new();
    let mut outer = None;
    let mut bore = None;
    let project = |p: Point3| p - axis * (p - base).dot(axis);
    for face in stock.iter() {
        let (support, forward) = face.surface().elementary()?;
        match support {
            Elementary::Plane(p)
                if p.normal().cross(axis).magnitude() < 1e-10
                    && face.absolute_boundaries().len() == 1 =>
            {
                caps.push((
                    (p.origin() - base).dot(axis),
                    (p.normal().dot(axis) > 0.) == (forward == face.orientation()),
                    face,
                ));
            }
            Elementary::Cylinder {
                origin,
                axis: u,
                radius,
            } if u.cross(axis).magnitude() < 1e-10 => {
                let disk = Disk {
                    p: project(origin),
                    r: radius,
                };
                let prior = if forward == face.orientation() {
                    &mut outer
                } else {
                    &mut bore
                };
                if prior
                    .replace(disk)
                    .is_some_and(|x| x.p.distance(disk.p) > 1e-8 || (x.r - radius).abs() > 1e-8)
                {
                    return None;
                }
            }
            _ => return None,
        }
    }
    caps.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (d, low, floor, top, lo, hi) = match caps.as_slice() {
        [(l, false, a), (f, true, _), (t, true, b)] if f.abs() < 1e-8 && *t <= h + 1e-8 => {
            (axis, *l, *f, *t, *a, *b)
        }
        [(t, false, b), (f, false, _), (l, true, a)] if (f - h).abs() < 1e-8 && *t >= -1e-8 => {
            (-axis, -*l, -*f, -*t, *a, *b)
        }
        _ => return None,
    };
    let circles = [outer?, bore?, Disk { p: base, r }];
    if floor - low <= TOLERANCE
        || top - floor <= TOLERANCE
        || stock.vertex_iter().any(|v| {
            let z = (v.point() - base).dot(d);
            z < low - 1e-8
                || z > top + 1e-8
                || ((z - low).abs() < 1e-8
                    && (project(v.point()).distance(circles[0].p) - circles[0].r).abs() > 1e-8)
        })
    {
        return None;
    }
    let delta = circles[1].p - circles[0].p;
    if delta.magnitude() <= TOLERANCE {
        return None;
    }
    let x = delta.normalize();
    let y = d.cross(x);
    let mut out = Assembly::default();
    let mut removes_material = false;
    for (i, &c) in circles.iter().enumerate() {
        let mut cuts = vec![0., TAU / 4., TAU / 2., 3. * TAU / 4., TAU];
        for (j, &other) in circles.iter().enumerate() {
            if i == j {
                continue;
            }
            for p in c.hits(other, d)? {
                cuts.push((p - c.p).dot(y).atan2((p - c.p).dot(x)).rem_euclid(TAU));
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
        for w in cuts.windows(2) {
            let angle = (w[0] + w[1]) / 2.;
            let p = c.p + c.r * (x * angle.cos() + y * angle.sin());
            let visible = (i == 0 || circles[0].contains(p))
                && (i == 1 || !circles[1].contains(p))
                && (i == 2 || !circles[2].contains(p));
            if i != 0 && !visible {
                continue;
            }
            removes_material |= i == 2;
            let a = if i == 0 { low } else { floor };
            let b = if visible { top } else { floor };
            let arc = |z| {
                Curve::Conic(Processor::with_transform(
                    TrimmedCurve::new(UnitCircle::new(), (w[0], w[1])),
                    Matrix4::from_cols(
                        (c.r * x).extend(0.),
                        (c.r * y).extend(0.),
                        d.extend(0.),
                        (c.p + d * z).to_homogeneous(),
                    ),
                ))
            };
            let mut wire = Wire::from(vec![out.edge(arc(a))?]);
            let upper = out.edge(arc(b))?;
            let rail = |out: &mut Assembly, t: f64| -> Option<Wire> {
                let p = c.p + c.r * (x * t.cos() + y * t.sin());
                let mut rail = Wire::new();
                if i == 0 {
                    rail.push_back(out.line(p + low * d, p + floor * d)?);
                }
                if visible {
                    rail.push_back(out.line(p + floor * d, p + top * d)?);
                }
                Some(rail)
            };
            wire.extend(rail(&mut out, w[1])?);
            wire.push_back(upper.inverse());
            wire.extend(rail(&mut out, w[0])?.inverse());
            out.add(
                wire,
                Surface::Extruded(ExtrudedCurve::by_extrusion(arc(a), d * (b - a))),
                None,
            )?;
            if i != 0 {
                out.shell.last_mut()?.invert();
            }
        }
    }
    let rims = out.shell.extract_boundaries();
    if !removes_material || rims.len() != 3 {
        return None;
    }
    for wire in rims {
        let z = (wire.front()?.front().point() - base).dot(d);
        let cap: Face = builder::try_attach_plane(&[wire.inverse()]).ok()?;
        if (z - top).abs() < 1e-8 {
            out.sources.insert(cap.id(), hi.id());
        }
        if (z - low).abs() < 1e-8 {
            out.sources.insert(cap.id(), lo.id());
        }
        out.shell.push(cap);
    }
    out.finish()
}
