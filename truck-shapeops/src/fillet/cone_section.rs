//! Rolling-ball geometry for a triangular section revolved about the local Z axis.
//! The near end is Y=0. The two walls have radii a+n*z and b-m*z.
use std::f64::consts::FRAC_PI_2;
use truck_modeling::*;

#[derive(Clone)]
pub(super) struct Section {
    pub origin: Point3,
    pub axes: [Vector3; 3],
    pub a: f64,
    pub b: f64,
    pub n: f64,
    pub m: f64,
    pub r: f64,
}

#[derive(Clone, Copy)]
pub(super) enum Trim {
    Ci,
    Bc,
    Dc,
}

pub(super) fn knots(values: &[f64]) -> KnotVec {
    let mut result = vec![values[0]];
    for &v in values {
        result.extend([v; 3]);
    }
    result.push(values[values.len() - 1]);
    KnotVec::from(result)
}

impl Section {
    pub fn point(&self, p: Point3) -> Point3 {
        self.origin + self.axes[0] * p.x + self.axes[1] * p.y + self.axes[2] * p.z
    }
    pub fn vector(&self, p: Vector3) -> Vector3 {
        self.axes[0] * p.x + self.axes[1] * p.y + self.axes[2] * p.z
    }
    pub fn height(&self) -> f64 { (self.b - self.a) / (self.m + self.n) }
    pub fn ring(&self) -> f64 { self.a + self.n * self.r + self.r * (1. + self.n * self.n).sqrt() }

    // The centre runs on the intersection of the offset outer cone and
    // the plane y=r. Return its x-coordinate and the radial section direction.
    pub fn scalars(&self, t: f64) -> Option<([f64; 3], [f64; 3])> {
        let q = self.b - self.m * t - self.r * (1. + self.m * self.m).sqrt();
        if q <= self.r {
            return None;
        }
        let h = (q * q - self.r * self.r).sqrt();
        let d = ((1. + self.m * self.m) * q * q - self.r * self.r).sqrt();
        let hp = -self.m * q / h;
        let dp = -(1. + self.m * self.m) * self.m * q / d;
        let value = [h, h / d, self.m * q / d];
        let derivative = [
            hp,
            hp / d - h * dp / (d * d),
            -self.m * self.m / d - self.m * q * dp / (d * d),
        ];
        if value
            .iter()
            .chain(derivative.iter())
            .any(|v| !v.is_finite())
        {
            return None;
        }
        Some((value, derivative))
    }

    pub fn canal(&self, t: f64, phi: f64) -> Option<(Point3, Vector3, Vector3)> {
        let ([h, a, b], [ht, at, bt]) = self.scalars(t)?;
        if !phi.is_finite() || !(-4. ..=4.).contains(&phi) {
            return None;
        }
        let (s, c) = phi.sin_cos();
        Some((
            Point3::new(h + self.r * a * s, self.r * (1. - c), t + self.r * b * s),
            Vector3::new(ht + self.r * at * s, 0., 1. + self.r * bt * s),
            Vector3::new(self.r * a * c, self.r * s, self.r * b * c),
        ))
    }
    pub fn outer_phi(&self, t: f64) -> Option<f64> {
        let q = self.b - self.m * t - self.r * (1. + self.m * self.m).sqrt();
        let c = -self.r / ((1. + self.m * self.m).sqrt() * q);
        if !c.is_finite() || !(-1. ..0.).contains(&c) {
            return None;
        }
        Some(c.acos())
    }
    pub fn trim_at(&self, t: f64, phi: f64, kind: Trim) -> Option<(Point3, Vector3)> {
        let (p, pt, pp) = self.canal(t, phi)?;
        let (ft, fp) = match kind {
            Trim::Ci => {
                let rho = p.x.hypot(p.y);
                (
                    self.n * pt.z - (p.x * pt.x + p.y * pt.y) / rho,
                    self.n * pp.z - (p.x * pp.x + p.y * pp.y) / rho,
                )
            }
            Trim::Bc => (pt.z, pp.z + self.r * phi.cos()),
            Trim::Dc => (pt.z, pp.z),
        };
        if !ft.is_finite() || ft <= 0. {
            return None;
        }
        Some((p, pp - pt * (fp / ft)))
    }
    pub fn ab(&self, phi: f64) -> Option<(Point3, Vector3)> {
        if !phi.is_finite() || !(-4. ..=4.).contains(&phi) {
            return None;
        }
        let (s, c) = phi.sin_cos();
        let y = self.r * (1. - c);
        let rho = self.ring() - self.r * c;
        let x = (rho * rho - y * y).sqrt();
        if !x.is_finite() || x <= 0. {
            return None;
        }
        Some((
            Point3::new(x, y, self.r * (1. - s)),
            Vector3::new(self.r * s * (rho - y) / x, self.r * s, -self.r * c),
        ))
    }
}

// Cubic Hermite spans along the centreline and exact rational circular
// sections across it. The caller checks the fit before building the surface.
pub(super) fn canal_controls(input: &Section, ts: &[f64], s: f64) -> Option<Vec<Vec<Vector4>>> {
    if !s.is_finite() || s <= 0. {
        return None;
    }
    let weights = [1., 1., 1. + s * s];
    let sine = [0., s, 2. * s];
    let cosine = [1., 1., 1. - s * s];
    let mut rows = Vec::new();
    let row = |t: f64, v: [f64; 3]| {
        (0..3)
            .map(|j| {
                let w = weights[j];
                let p = input.origin.to_vec() * w
                    + input.vector(Vector3::new(
                        v[0] * w + input.r * v[1] * sine[j],
                        input.r * (w - cosine[j]),
                        t * w + input.r * v[2] * sine[j],
                    ));
                Vector4::new(p.x, p.y, p.z, w)
            })
            .collect::<Vec<_>>()
    };
    rows.push(row(ts[0], input.scalars(ts[0])?.0));
    for pair in ts.windows(2) {
        let (a, da) = input.scalars(pair[0])?;
        let (b, db) = input.scalars(pair[1])?;
        let dt = (pair[1] - pair[0]) / 3.;
        rows.push(row(
            pair[0] + dt,
            std::array::from_fn(|i| a[i] + dt * da[i]),
        ));
        rows.push(row(
            pair[1] - dt,
            std::array::from_fn(|i| b[i] - dt * db[i]),
        ));
        rows.push(row(pair[1], b));
    }
    if rows.iter().flatten().any(|p| {
        !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() || !p.w.is_finite() || p.w <= 0.
    }) {
        return None;
    }
    Some(rows)
}

pub(super) fn canal_patch(ts: &[f64], s: f64, rows: Vec<Vec<Vector4>>) -> Surface {
    NurbsSurface::new(BSplineSurface::new(
        (knots(ts), KnotVec::from(vec![0., 0., 0., s, s, s])),
        rows,
    ))
    .into()
}

fn circle(input: &Section, center: Point3, cosine: Vector3, sine: Vector3, end: f64) -> Curve {
    let cosine = input.vector(cosine);
    let sine = input.vector(sine);
    let matrix = Matrix4::from_cols(
        cosine.extend(0.),
        sine.extend(0.),
        cosine.cross(sine).normalize().extend(0.),
        input.point(center).to_homogeneous(),
    );
    Curve::Conic(Processor::with_transform(
        TrimmedCurve::new(UnitCircle::<Point3>::new(), (0., end)),
        matrix,
    ))
}

pub(super) const ENDS: [(usize, usize); 18] = [
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (4, 0),
    (1, 8),
    (8, 7),
    (7, 6),
    (6, 0),
    (2, 9),
    (9, 8),
    (3, 11),
    (11, 10),
    (10, 9),
    (4, 5),
    (5, 11),
    (6, 5),
    (7, 10),
];
// Signed one-based edge cycles. D is the base, A/B/C the three rounds,
// O/I the outer and inner cones, Q/S the far and near radial ends.
pub(super) const LOOPS: [&[i32]; 8] = [
    &[-5, -4, -3, -2, -1],
    &[1, 6, 7, 8, 9],
    &[2, 10, 11, -6],
    &[3, 12, 13, 14, -10],
    &[4, 15, 16, -12],
    &[5, -9, 17, -15],
    &[-8, 18, -13, -16, -17],
    &[-7, -11, -14, -18],
];

pub(super) type Trace<'a> = dyn Fn(f64) -> Option<(Point3, Vector3)> + 'a;

pub(super) fn trace_controls(input: &Section, ts: &[f64], f: &Trace<'_>) -> Option<Vec<Point3>> {
    let mut controls = Vec::with_capacity(3 * ts.len() - 2);
    let (mut p, mut d) = f(ts[0])?;
    controls.push(input.point(p));
    for pair in ts.windows(2) {
        let (q, e) = f(pair[1])?;
        let dt = (pair[1] - pair[0]) / 3.;
        controls.extend([
            input.point(p + d * dt),
            input.point(q - e * dt),
            input.point(q),
        ]);
        p = q;
        d = e;
    }
    if controls
        .iter()
        .any(|p| !p.to_vec().magnitude2().is_finite())
    {
        return None;
    }
    Some(controls)
}

// Share the contact equations and topology between the tolerance-based fit
// and the interval-checked construction. Each supplies its own root and fit checks.
pub(super) fn construct<T>(
    input: &Section,
    supports: &[Surface; 5],
    far: Vector3,
    trim: impl Fn(f64, Trim) -> Option<(Point3, Vector3)>,
    surface: impl FnOnce(f64, f64) -> Option<(Surface, T)>,
    mut fit_trace: impl FnMut(usize, (f64, f64), &Trace<'_>, &Vertex, &Vertex) -> Option<Edge>,
) -> Option<(Shell, T)> {
    let r = input.r;
    let height = input.height();
    let ring = input.ring();
    let base_t = -r * input.m / (1. + input.m * input.m).sqrt();
    let ridge_t = height + base_t;
    let phi_base = input.outer_phi(base_t)?;
    let phi_ridge = input.outer_phi(ridge_t)?;
    let ci0 = trim(0., Trim::Ci)?.0;
    let ci1 = trim(phi_ridge, Trim::Ci)?.0;
    let bc0 = trim(0., Trim::Bc)?.0;
    let bc1 = trim(FRAC_PI_2, Trim::Bc)?.0;
    let dc1 = trim(phi_base, Trim::Dc)?.0;
    let ab0 = input.ab(0.)?.0;
    let ab1 = input.ab(FRAC_PI_2)?.0;
    let z_contact = r + r * input.n / (1. + input.n * input.n).sqrt();
    let rho_contact = input.a + input.n * z_contact;
    if z_contact >= ci0.z || bc1.distance(dc1) == 0. || phi_base >= phi_ridge {
        return None;
    }
    let end = |rho, z| Point3::new(far.x * rho, far.y * rho, z);
    let local = [
        end(ring, 0.),
        ab1,
        bc1,
        dc1,
        end(input.b, 0.),
        end(input.a + input.n * height, height),
        end(rho_contact, z_contact),
        Point3::new(rho_contact, 0., z_contact),
        ab0,
        bc0,
        ci0,
        ci1,
    ];
    if local.iter().any(|p| !p.to_vec().magnitude2().is_finite()) {
        return None;
    }
    let vertices = local.map(|p| Vertex::new(input.point(p)));
    let line = |i: usize| {
        let (a, b) = ENDS[i];
        builder::line(&vertices[a], &vertices[b])
    };
    let arc = |i: usize, mid: Point3| {
        let (a, b) = ENDS[i];
        builder::circle_arc(&vertices[a], &vertices[b], input.point(mid))
    };
    let polar_arc = |i: usize| {
        let (a, b) = ENDS[i];
        let theta = (local[a].y.atan2(local[a].x) + local[b].y.atan2(local[b].x)) / 2.;
        if !theta.is_finite() || !(-4. ..=4.).contains(&theta) {
            return None;
        }
        let rho = local[a].x.hypot(local[a].y);
        Some(arc(
            i,
            Point3::new(rho * theta.cos(), rho * theta.sin(), local[a].z),
        ))
    };
    let mut fit = |i: usize, range, f: &Trace<'_>| {
        let (a, b) = ENDS[i];
        fit_trace(i, range, f, &vertices[a], &vertices[b])
    };
    let meridian = input.n.atan();
    let inv_normal = 1. / (1. + input.n * input.n).sqrt();
    let as_curve = circle(
        input,
        Point3::new(ring, 0., r),
        Vector3::new(-r, 0., 0.),
        Vector3::new(0., 0., r),
        meridian,
    );
    let aq_curve = circle(
        input,
        end(ring, r),
        far * (-r * inv_normal) + Vector3::unit_z() * (r * input.n * inv_normal),
        far * (-r * input.n * inv_normal) - Vector3::unit_z() * (r * inv_normal),
        meridian + FRAC_PI_2,
    );
    let co = |t: f64| {
        let phi = input.outer_phi(t)?;
        let q = input.b - input.m * t - r * (1. + input.m * input.m).sqrt();
        let c = -r / ((1. + input.m * input.m).sqrt() * q);
        let derivative =
            r * input.m / ((1. + input.m * input.m).sqrt() * q * q * (1. - c * c).sqrt());
        let (p, pt, pp) = input.canal(t, phi)?;
        Some((p, pt + pp * derivative))
    };
    let (mut c, canal_ledger) = surface(phi_ridge, ci0.z)?;
    c.invert();
    let cs: Curve = PCurve::new(
        BSplineCurve::new(
            KnotVec::from(vec![-ci0.z, -ci0.z, -r, -r]),
            vec![Point2::new(0., ci0.z), Point2::new(0., r)],
        ),
        Box::new(c.clone()),
    )
    .into();
    if cs.subs(-ci0.z).distance(vertices[10].point()) > 1e-10
        || cs.subs(-r).distance(vertices[9].point()) > 1e-10
    {
        return None;
    }
    let edges = [
        polar_arc(0)?,
        line(1),
        fit(2, (FRAC_PI_2, phi_base), &|p| trim(p, Trim::Dc))?,
        polar_arc(3)?,
        line(4),
        fit(5, (-FRAC_PI_2, 0.), &|p| input.ab(-p).map(|(q, d)| (q, -d)))?,
        Edge::new(&vertices[8], &vertices[7], as_curve),
        polar_arc(7)?,
        Edge::new(&vertices[6], &vertices[0], aq_curve),
        fit(9, (-FRAC_PI_2, 0.), &|p| {
            trim(-p, Trim::Bc).map(|(q, d)| (q, -d))
        })?,
        line(10),
        fit(11, (base_t, ridge_t), &co)?,
        fit(12, (-phi_ridge, 0.), &|p| {
            trim(-p, Trim::Ci).map(|(q, d)| (q, -d))
        })?,
        Edge::new(&vertices[10], &vertices[9], cs),
        line(14),
        polar_arc(15)?,
        line(16),
        line(17),
    ];
    let mirrored = input.axes[0].cross(input.axes[1]).dot(input.axes[2]) < 0.;
    let mut a: Surface = Processor::new(RevolutedCurve::by_revolution(
        edges[8].curve(),
        input.origin,
        if mirrored {
            -input.axes[2]
        } else {
            input.axes[2]
        },
    ))
    .into();
    let section = circle(
        input,
        Point3::new(0., r, r),
        Vector3::new(0., -r, 0.),
        Vector3::new(0., 0., -r),
        FRAC_PI_2,
    );
    let b: Surface = ExtrudedCurve::by_extrusion(section, input.axes[0] * input.b).into();
    a.invert();
    let surfaces = [
        supports[0].clone(),
        a,
        b,
        c,
        supports[4].clone(),
        supports[2].clone(),
        supports[3].clone(),
        supports[1].clone(),
    ];
    LOOPS
        .iter()
        .zip(surfaces)
        .enumerate()
        .map(|(i, (indices, mut surface))| {
            let mut wire: Wire = indices
                .iter()
                .map(|&i| {
                    if i > 0 {
                        edges[i as usize - 1].clone()
                    } else {
                        edges[(-i) as usize - 1].inverse()
                    }
                })
                .collect();
            if mirrored {
                wire.invert();
                if (1..=3).contains(&i) {
                    surface.invert();
                }
            }
            Face::try_new(vec![wire], surface).ok()
        })
        .collect::<Option<Vec<_>>>()
        .map(|faces| (faces.into(), canal_ledger))
}
