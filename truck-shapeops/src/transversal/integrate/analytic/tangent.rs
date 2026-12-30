//! Perpendicular cylinders internally tangent in their common normal plane.
use super::*;
use std::f64::consts::PI;

struct Post {
    center: Point3,
    d: Vector3,
    r: f64,
    ends: [f64; 2],
}

impl Post {
    fn new(shell: &Shell) -> Option<Self> {
        let (center, d, r, h) = through_hole::cylinder(shell)?;
        Some(Self {
            center,
            d,
            r,
            ends: [0., h],
        })
    }
    fn shift(&mut self, t: f64) {
        self.center += t * self.d;
        self.ends = self.ends.map(|h| h - t);
    }

    fn arc(&self, x: Vector3, y: Vector3, angle: f64, h: f64) -> Curve {
        let matrix = Matrix4::from_cols(
            (x * self.r).extend(0.),
            (y * self.r).extend(0.),
            self.d.extend(0.),
            (self.center + h * self.d).to_homogeneous(),
        );
        Curve::Conic(Processor::with_transform(
            TrimmedCurve::new(UnitCircle::new(), (0., angle)),
            matrix,
        ))
    }

    fn band(
        &self,
        out: &mut Assembly,
        frame: [Vector3; 2],
        angle: f64,
        limits: [Option<Curve>; 2],
        inward: bool,
    ) -> Option<()> {
        let [x, y] = frame;
        let [lo, hi] = self.ends;
        let base = self.arc(x, y, angle, lo);
        let surface = Surface::Extruded(ExtrudedCurve::by_extrusion(
            base.clone(),
            (hi - lo) * self.d,
        ));
        let [bottom, top] = limits;
        let a = out.edge(bottom.unwrap_or(base))?;
        let b = out.edge(top.unwrap_or_else(|| self.arc(x, y, angle, hi)))?;
        let mut wire = Wire::from(vec![a.clone()]);
        if let Some(e) = out.line(a.back().point(), b.back().point()) {
            wire.push_back(e);
        }
        wire.push_back(b.inverse());
        if let Some(e) = out.line(b.front().point(), a.front().point()) {
            wire.push_back(e);
        }
        out.add(wire, surface, None)?;
        if (x.cross(y).dot(self.d) < 0.) != inward {
            out.shell.last_mut()?.invert();
        }
        Some(())
    }
}

// The two intersection branches have the same point at the tangency.
// Factoring the square root before differentiation gives finite one-sided
// derivatives there. Fit cubic Hermite spans to modeling precision.
fn section(big: &Post, small: &Post, x: Vector3, sy: f64, sz: f64) -> Option<Curve> {
    let r = small.r;
    let eval = |t: f64| {
        let (s, c) = (t / 2.).sin_cos();
        let w = (r * (big.r - r * s * s)).sqrt();
        let y = sy * small.d;
        let z = sz * big.d;
        let p = small.center + r * (x * t.cos() + z * t.sin()) + 2. * s * w * y;
        let v = r * (-x * t.sin() + z * t.cos()) + c * (w - r * r * s * s / w) * y;
        (p, v)
    };
    for power in 1..=10 {
        let n = 1 << power;
        let dt = PI / n as f64;
        let mut points = vec![eval(0.).0];
        let mut knots = vec![0.; 4];
        for i in 0..n {
            let t = i as f64 * dt;
            let (a, da) = eval(t);
            let (b, db) = eval(t + dt);
            let (c, d) = (a + da * (dt / 3.), b - db * (dt / 3.));
            if [0.25, 0.5, 0.75].into_iter().any(|u| {
                let v = 1. - u;
                let p =
                    a + 3. * v * v * u * (c - a) + 3. * v * u * u * (d - a) + u * u * u * (b - a);
                p.distance(eval(t + dt * u).0) > TOLERANCE / 32.
            }) {
                break;
            }
            points.extend([c, d, b]);
            knots.extend([dt * (i + 1) as f64; 3]);
        }
        if points.len() == 3 * n + 1 {
            knots.push(PI);
            return Some(Curve::BSplineCurve(
                BSplineCurve::try_new(knots.into(), points).ok()?,
            ));
        }
    }
    None
}

fn close(mut out: Assembly, a: &Shell, b: &Shell) -> Option<Solution> {
    for wire in out.shell.extract_boundaries() {
        let face: Face = builder::try_attach_plane(&[wire.inverse()]).ok()?;
        let p = wire.front()?.front().point();
        let normal = face.oriented_surface().normal(0., 0.);
        let src = a.iter().chain(b.iter()).find(|f| {
            matches!(f.oriented_surface(),Surface::Plane(pl) if pl.normal().near(&normal) && (p-pl.origin()).dot(normal).abs()<1e-9)
        })?;
        out.sources.insert(face.id(), src.id());
        out.shell.push(face);
    }
    out.finish()
}

pub(super) fn solve(a: &Shell, b: &Shell, op: Op, tol: f64) -> Option<Solution> {
    let (mut big, mut small) = (Post::new(a)?, Post::new(b)?);
    if big.r > small.r {
        if op == Op::Cut {
            return None;
        }
    } else {
        std::mem::swap(&mut big, &mut small);
    }
    let (z, y) = (big.d, small.d);
    if z.dot(y).abs() > 1e-10 || small.r <= tol || big.r - small.r <= tol {
        return None;
    }
    let delta = small.center - big.center;
    big.shift(delta.dot(z));
    small.shift(-delta.dot(y));
    let delta = small.center - big.center;
    if (delta.magnitude() - (big.r - small.r)).abs() > 1e-9
        || big.ends[1].min(-big.ends[0]) <= small.r + tol
        || small.ends[1].min(-small.ends[0]) <= big.r + tol
    {
        return None;
    }
    let x = delta.normalize();
    let angle = (1. - 2. * small.r / big.r).acos();
    let mut out = Assembly::default();
    let mut sources = HashMap::default();
    let mut shells = Vec::new();
    for sy in [-1., 1.] {
        let frame = [x, sy * y];
        let low = section(&big, &small, x, sy, -1.)?;
        let high = section(&big, &small, x, sy, 1.)?;
        if op == Op::Union {
            big.band(&mut out, frame, angle, [None, Some(low.clone())], false)?;
            big.band(&mut out, frame, angle, [Some(high.clone()), None], false)?;
            let middle = big.arc(-x, sy * y, PI - angle, 0.);
            big.band(
                &mut out,
                [-x, sy * y],
                PI - angle,
                [None, Some(middle.clone())],
                false,
            )?;
            big.band(
                &mut out,
                [-x, sy * y],
                PI - angle,
                [Some(middle), None],
                false,
            )?;
        } else {
            big.band(
                &mut out,
                frame,
                angle,
                [Some(low.clone()), Some(high.clone())],
                op == Op::Cut,
            )?;
        }
        for (sz, curve) in [(-1., low), (1., high)] {
            let limits = if op == Op::Common {
                if sy < 0. {
                    continue;
                }
                [Some(section(&big, &small, x, -1., sz)?), Some(curve)]
            } else if sy < 0. {
                [None, Some(curve)]
            } else {
                [Some(curve), None]
            };
            small.band(&mut out, [x, sz * z], PI, limits, false)?;
        }
        if op == Op::Cut {
            let solution = close(std::mem::take(&mut out), a, b)?;
            sources.extend(solution.face_sources);
            shells.extend(solution.solid.into_boundaries());
        }
    }
    if op != Op::Cut {
        return close(out, a, b);
    }
    Some(SubtractionResult {
        solid: Solid::try_new(shells).ok()?,
        face_sources: sources,
        removed_material: true,
    })
}
