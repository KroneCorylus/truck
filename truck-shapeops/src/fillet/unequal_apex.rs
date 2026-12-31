//! The patch closing a convex corner where four rounds of different radii meet.
//!
//! Whatever the radii, the outward normals of the patch fill the spherical quadrilateral
//! between the four face normals. The patch is the envelope of its tangent planes
//! `n · x = h(n)` over that quadrilateral. Between two face normals `h` belongs to the round
//! joining those faces, so the seam lies on the round and the patch is tangent to it there.
//!
//! Inside, `h` is free. It minimizes a convex energy asking both principal radii of curvature
//! to match the smallest round. A radius cannot reach zero, so the patch has no dents and
//! stays inside every round, and equal radii give the exact sphere. Such a patch exists unless
//! a round reaches past a contact on the faces it does not touch.

use super::*;
use std::array;
use std::f64::consts::PI;

/// Tried in order: the degree of the free part of `h` in each parameter, how many intervals to
/// divide the parameter into for measuring the energy, how far to raise the middle of the patch
/// parameters, and how often to settle with stations added where a radius dips between the
/// others. The second is for narrow corners with very different radii, whose curvature varies
/// too fast for the first.
const ATTEMPTS: [(usize, usize, f64, usize); 2] = [(6, 20, 0.0, 1), (10, 42, 0.5, 3)];
/// How many times closer than the stations to look for dips.
const DENSITY: usize = 4;
/// How far the energy reaches past the seams. A patch that folds right behind a seam is fine by
/// itself, but searching the parameters of a point on the seam can end behind the fold.
const MARGIN: f64 = 0.005;
const MAX_STEPS: usize = 200;
/// Smaller steps toward the radii mean that this degree cannot reach them.
const MIN_GROWTH: f64 = 1e-3;
const SPLINE_DEGREE: usize = 8;
/// The narrowest span of the fitted spline.
const MIN_SPAN: f64 = 1.0 / 64.0;

/// A function of `(u, v)` with its derivatives `[f, f_u, f_v, f_uu, f_uv, f_vv]`.
type Jet = [f64; 6];
/// The symmetric matrix `[a, b; b, c]` whose eigenvalues are the principal radii.
type Radii = [f64; 3];

/// The corner patch over the unit square, whose corners touch the faces in cyclic order.
pub(super) struct Patch {
    vertex: Point3,
    /// Indices and outward unit normals.
    faces: [(usize, Vector3); 4],
    pub surface: BSplineSurface<Point3>,
}

impl Patch {
    /// `faces` are the indices and outward unit normals of the faces around `vertex`,
    /// counterclockwise seen from outside. Round `i` joins faces `i` and `i + 1`.
    ///
    /// Fails with [`Code::OutsideNeighbour`] when a round reaches past a contact on the opposite
    /// side of the corner, and with [`Code::BlendConstructionFailed`] when no patch is found.
    pub(super) fn new(
        vertex: Point3,
        faces: [(usize, Vector3); 4],
        radii: [f64; 4],
    ) -> Result<Self, Code> {
        let unit = radii.into_iter().fold(f64::INFINITY, f64::min);
        let normals = faces.map(|(_, normal)| normal);
        let radii = radii.map(|r| r / unit);
        let corner = |raise| Corner::new(normals, radii, raise);
        let contacts_fit = corner(0.0).and_then(|corner| corner.contacts_fit());
        if !contacts_fit.ok_or(Code::BlendConstructionFailed)? {
            return Err(Code::OutsideNeighbour);
        }
        let tolerance = 0.2 * TOLERANCE / unit.max(1.0);
        let mut surface = ATTEMPTS
            .into_iter()
            .find_map(|(degree, count, raise, rounds)| {
                let corner = corner(raise)?;
                let mut dips = Vec::new();
                for _ in 0..rounds {
                    let settled = corner.settle(degree, count, &dips)?;
                    let found = corner.dips(degree, count, &settled)?;
                    if found.is_empty() {
                        return corner.fit(degree, &settled, tolerance);
                    }
                    dips.extend(found);
                }
                None
            })
            .ok_or(Code::BlendConstructionFailed)?;
        surface.transform_control_points(|p| *p = vertex + p.to_vec() * unit);
        Ok(Self {
            vertex,
            faces,
            surface,
        })
    }

    /// Where the rounds on both sides of `face` touch it.
    pub(super) fn contact(&self, face: usize) -> Option<Point3> {
        let (u, v) = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)][self.index(face)?];
        Some(self.surface.subs(u, v))
    }

    /// The seam on the round joining two faces, from one contact to the other. Its spans are
    /// split where control points leave the corner although the seam does not.
    pub(super) fn seam(&self, from: usize, to: usize) -> Option<BSplineCurve<Point3>> {
        let (i, j) = (self.index(from)?, self.index(to)?);
        let forward = j == (i + 1) % 4;
        let mut seam = self.surface.splitted_boundary()[if forward { i } else { j }].clone();
        if !forward {
            seam.invert();
        }
        let outside = |p: &Point3| {
            let offset = p - self.vertex;
            (self.faces.iter()).any(|(_, normal)| offset.dot(*normal) > TOLERANCE)
        };
        loop {
            let (cuts, _) = seam.knot_vec().to_single_multi();
            let spans = seam.control_points().windows(SPLINE_DEGREE + 1);
            let middles: Vec<_> = (cuts.windows(2).zip(spans.step_by(SPLINE_DEGREE)))
                .filter(|(cut, span)| cut[1] - cut[0] > MIN_SPAN && span.iter().any(outside))
                .map(|(cut, _)| (cut[0] + cut[1]) / 2.0)
                .collect();
            if middles.is_empty() {
                break Some(seam);
            }
            for t in middles {
                for _ in 0..SPLINE_DEGREE {
                    seam.add_knot(t);
                }
            }
        }
    }

    fn index(&self, face: usize) -> Option<usize> {
        self.faces.iter().position(|&(f, _)| f == face)
    }
}

/// The corner with its vertex at the origin and the smallest radius as unit. Patch parameters
/// weigh the face normals bilinearly.
struct Corner {
    normals: [Vector3; 4],
    radii: [f64; 4],
    /// Center of the unit ball touching the faces. `h` is measured from this ball's.
    center: Vector3,
    /// Added to the blended normals between the seams.
    lift: Vector3,
}

/// The free part of `h` that minimizes the energy.
struct Settled {
    free: Vec<f64>,
    /// The least principal radius at the stations.
    least: f64,
}

/// Turns derivatives of `h` at one normal into a point and principal radii.
struct Frame {
    normal: Vector3,
    weight: f64,
    dual: Matrix3,
    /// Second derivatives of the blended normal by `uu`, `uv` and `vv`.
    bend: [Vector3; 3],
    axes: [f64; 3],
}

/// The principal radii at one station: `ball + share * round + sum(free[i] * unknown[i])`.
struct Station {
    round: Radii,
    free: Vec<Radii>,
}

const BALL: Radii = [1.0, 0.0, 1.0];

impl Corner {
    /// `raise` goes from 0, the plain blend of the normals, to 1, a unit normal in the middle.
    /// A plain blend passes close to zero under a needle, so that the normals turn too fast
    /// there. Raising it all the way leaves too few stations along the seams instead.
    fn new(normals: [Vector3; 4], radii: [f64; 4], raise: f64) -> Option<Self> {
        let (mut matrix, mut sum) = (Matrix3::zero(), Vector3::zero());
        for n in normals {
            matrix += Matrix3::from_cols(n * n.x, n * n.y, n * n.z);
            sum += n;
        }
        Some(Self {
            normals,
            radii,
            center: -(matrix.invert()? * sum),
            lift: sum * (4.0 * ((4.0 / sum.magnitude()).powf(raise) - 1.0)),
        })
    }

    /// Whether every contact stays inside the two rounds that do not touch its face.
    fn contacts_fit(&self) -> Option<bool> {
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        corners
            .into_iter()
            .enumerate()
            .try_fold(true, |fit, (face, (u, v))| {
                let contact = self.frame(u, v)?.point(self.rounds(u, v)) + self.center;
                let inside = [(face + 1) % 4, (face + 2) % 4].into_iter().all(|i| {
                    let (n, m) = (self.normals[i], self.normals[(i + 1) % 4]);
                    let ridge = n.cross(m);
                    let offset = contact + (n + m) * (self.radii[i] / (1.0 + n.dot(m)));
                    let offset = offset - ridge * (offset.dot(ridge) / ridge.magnitude2());
                    let beside =
                        n.cross(offset).dot(ridge) <= 0.0 || offset.cross(m).dot(ridge) <= 0.0;
                    beside || offset.magnitude() < self.radii[i]
                });
                Some(fit && inside)
            })
    }

    /// `h` along round `i` and its first two derivatives.
    fn round(&self, i: usize, t: f64) -> [f64; 3] {
        let (n, m) = (self.normals[i], self.normals[(i + 1) % 4]);
        let step = m - n;
        let normal = n + step * t;
        let weight = normal.magnitude();
        let slope = normal.dot(step) / weight;
        let axis = -(n + m) * (self.radii[i] / (1.0 + n.dot(m))) - self.center;
        let excess = self.radii[i] - 1.0;
        [
            normal.dot(axis) + excess * weight,
            step.dot(axis) + excess * slope,
            excess * (step.magnitude2() - slope * slope) / weight,
        ]
    }

    /// Blends the four rounds linearly across the patch.
    fn rounds(&self, u: f64, v: f64) -> Jet {
        let back = |[f, d, dd]: [f64; 3]| [f, -d, dd];
        let (a, b) = (self.round(0, u), self.round(1, v));
        let (c, d) = (back(self.round(2, 1.0 - u)), back(self.round(3, 1.0 - v)));
        let [p, q, r, s] = self.normals.map(|n| -n.dot(self.center) - 1.0);
        let (x, y) = (1.0 - u, 1.0 - v);
        [
            y * a[0] + v * c[0] + x * d[0] + u * b[0] - x * (y * p + v * s) - u * (y * q + v * r),
            y * a[1] + v * c[1] - d[0] + b[0] - y * (q - p) - v * (r - s),
            -a[0] + c[0] + x * d[1] + u * b[1] - x * (s - p) - u * (r - q),
            y * a[2] + v * c[2],
            -a[1] + c[1] - d[1] + b[1] - p + q - r + s,
            x * d[2] + u * b[2],
        ]
    }

    fn frame(&self, u: f64, v: f64) -> Option<Frame> {
        let [n, m, k, l] = self.normals;
        let (x, y) = (1.0 - u, 1.0 - v);
        let (p, q, lift) = (u * x, v * y, self.lift);
        let normal = (n * y + l * v) * x + (m * y + k * v) * u + lift * (p * q);
        let du = (m - n) * y + (k - l) * v + lift * ((x - u) * q);
        let dv = (l - n) * x + (k - m) * u + lift * (p * (y - v));
        let weight = normal.magnitude();
        let normal_unit = normal / weight;
        let [tu, tv] = [du, dv].map(|d| d - normal_unit * normal_unit.dot(d));
        let length = tu.magnitude();
        let across = normal_unit.cross(tu / length).dot(tv);
        Some(Frame {
            normal: normal_unit,
            weight,
            dual: Matrix3::from_cols(normal, du, dv).transpose().invert()?,
            bend: [
                lift * (-2.0 * q),
                n - m + k - l + lift * ((x - u) * (y - v)),
                lift * (-2.0 * p),
            ],
            axes: [
                1.0 / length,
                -tu.dot(tv) / (length * length * across),
                1.0 / across,
            ],
        })
    }

    /// Finds the free part of `h` by Newton's method, growing the rounds from the unit ball.
    /// The energy is measured on a grid and at the `dips`. `None` if no patch of this degree
    /// without dents reaches these radii.
    fn settle(&self, degree: usize, count: usize, dips: &[(f64, f64)]) -> Option<Settled> {
        let rows = grid(degree, count);
        let with_row = |t: f64| (t, row(degree, t));
        let dips: Vec<_> = (dips.iter())
            .map(|&(u, v)| (with_row(u), with_row(v)))
            .collect();
        let grid = rows.iter().cartesian_product(&rows);
        let mut stations = Vec::with_capacity(rows.len() * rows.len() + dips.len());
        for ((u, a), (v, b)) in grid.chain(dips.iter().map(|(u, v)| (u, v))) {
            let (u, v) = (*u, *v);
            let frame = self.frame(u, v)?;
            stations.push(Station {
                round: frame.radii(self.rounds(u, v)),
                free: products(a, b).map(|jet| frame.radii(jet)).collect(),
            });
        }
        let settled = |free: Vec<f64>| {
            let least = stations.iter().try_fold(f64::INFINITY, |least, station| {
                Some(principal(radii_at(station, 1.0, &free))?[0].min(least))
            })?;
            Some(Settled { free, least })
        };
        let (mut share, mut free) = (0.0, vec![0.0; (degree - 1) * (degree - 1)]);
        for _ in 0..MAX_STEPS {
            let Slope {
                energy,
                gradient,
                drift,
                matrix,
            } = slope(&stations, share, &free)?;
            let [step, predictor] = solve(matrix, [&gradient, &drift])?;
            let gain: f64 = gradient.iter().zip(&step).map(|(g, s)| g * s).sum();
            let moved = |share: f64, scale: f64, by: &[f64]| {
                let free: Vec<_> = free.iter().zip(by).map(|(f, s)| f - scale * s).collect();
                energy_of(&stations, share, &free).map(|energy| (energy, free))
            };
            if share < 1.0 && gain < 0.01 * energy.max(1e-6) {
                // Dentless well beyond the step taken, so no radius there is close to zero.
                let mut growth = 1.0 - share;
                while moved(share + 1.5 * growth, 1.5 * growth, &predictor).is_none() {
                    growth /= 2.0;
                    if growth < MIN_GROWTH {
                        return None;
                    }
                }
                free = moved(share + growth, growth, &predictor)?.1;
                share = if growth == 1.0 - share {
                    1.0
                } else {
                    share + growth
                };
                continue;
            }
            if gain <= 1e-18 + 1e-14 * energy {
                return settled(free);
            }
            let mut scale = 1.0;
            free = loop {
                match moved(share, scale, &step) {
                    Some((lower, free)) if lower <= energy - 0.1 * scale * gain => break free,
                    _ if scale < 1e-9 => return settled(free).filter(|_| share == 1.0),
                    _ => scale /= 2.0,
                }
            };
        }
        None
    }

    /// The point of the patch and its smaller principal radius.
    fn at(&self, settled: &Settled, u: &(f64, Row), v: &(f64, Row)) -> Option<(Point3, f64)> {
        let frame = self.frame(u.0, v.0)?;
        let mut jet = self.rounds(u.0, v.0);
        for (value, other) in settled.free.iter().zip(products(&u.1, &v.1)) {
            jet.iter_mut().zip(other).for_each(|(j, o)| *j += value * o);
        }
        let radii = frame.radii(jet);
        let [least, _] = eigenvalues(array::from_fn(|i| BALL[i] + radii[i]));
        Some((Point3::from_vec(self.center + frame.point(jet)), least))
    }

    /// Where a radius drops below half of the least at the stations. The energy does not notice
    /// a dent between them.
    fn dips(&self, degree: usize, count: usize, settled: &Settled) -> Option<Vec<(f64, f64)>> {
        let count = DENSITY * count;
        let rows = grid(degree, count);
        let grid = (rows.iter())
            .map(|u| {
                let least = |v| Some(self.at(settled, u, v)?.1);
                rows.iter().map(least).collect()
            })
            .collect::<Option<Vec<Vec<_>>>>()?;
        let around = |i: usize| i.saturating_sub(1)..=(i + 1).min(count);
        let dips = (0..=count).cartesian_product(0..=count).filter(|&(i, j)| {
            let mut near = around(i).cartesian_product(around(j));
            grid[i][j] <= settled.least / 2.0 && near.all(|(k, l)| grid[i][j] <= grid[k][l])
        });
        Some(dips.map(|(i, j)| (rows[i].0, rows[j].0)).collect())
    }

    /// Interpolates the patch by a spline within `tolerance`. `None` if that takes too narrow
    /// spans or the stations are too sparse to rule out dents.
    fn fit(
        &self,
        degree: usize,
        settled: &Settled,
        tolerance: f64,
    ) -> Option<BSplineSurface<Point3>> {
        let with_row = |t: f64| (t, row(degree, t));
        let point = |u: &(f64, Row), v: &(f64, Row)| {
            let (point, least) = self.at(settled, u, v)?;
            (least > settled.least / 2.0).then_some(point)
        };
        // Compares the spline along lines across the other parameter. Narrow spans there show
        // where the curvature changes fast, so each parameter is checked along the other's cuts.
        let with_rows = |ts: &[f64]| ts.iter().copied().map(with_row).collect::<Vec<_>>();
        let along_u = |lines: &[f64]| {
            let lines = with_rows(lines);
            cuts(tolerance, |t| {
                let t = with_row(t);
                lines.iter().map(|line| point(&t, line)).collect()
            })
        };
        let along_v = |lines: &[f64]| {
            let lines = with_rows(lines);
            cuts(tolerance, |t| {
                let t = with_row(t);
                lines.iter().map(|line| point(line, &t)).collect()
            })
        };
        let vcuts = along_v(&along_u(&[0.0, 0.25, 0.5, 0.75, 1.0])?)?;
        let ucuts = along_u(&vcuts)?;
        let [us, vs] = [&ucuts, &vcuts].map(|cuts| -> Vec<_> {
            let spans = cuts.windows(2).flat_map(|cut| {
                (0..SPLINE_DEGREE).map(|i| cut[0] + (cut[1] - cut[0]) * node(i, SPLINE_DEGREE))
            });
            spans.chain([1.0]).map(with_row).collect()
        });
        let mut points = us
            .iter()
            .map(|u| vs.iter().map(|v| point(u, v)).collect())
            .collect::<Option<Vec<Vec<_>>>>()?;
        points.iter_mut().for_each(|row| interpolate(row));
        for j in 0..vs.len() {
            let mut column: Vec<_> = points.iter().map(|row| row[j]).collect();
            interpolate(&mut column);
            points
                .iter_mut()
                .zip(column)
                .for_each(|(row, p)| row[j] = p);
        }
        let knots = [ucuts, vcuts].map(|cuts| {
            let inner = cuts.iter().flat_map(|&t| [t; SPLINE_DEGREE]);
            KnotVec::from(
                [0.0]
                    .into_iter()
                    .chain(inner)
                    .chain([1.0])
                    .collect::<Vec<_>>(),
            )
        });
        Some(BSplineSurface::new(knots.into(), points))
    }
}

/// Bisects the unit interval into spans where interpolation keeps every curve through `points`
/// within `tolerance`. `None` if a point is missing or a span gets too narrow.
fn cuts(tolerance: f64, points: impl Fn(f64) -> Option<Vec<Point3>>) -> Option<Vec<f64>> {
    let (mut cuts, mut ends) = (vec![0.0], vec![1.0]);
    while let Some(&end) = ends.last() {
        let start = cuts[cuts.len() - 1];
        let at = |t: f64| start + (end - start) * t;
        let samples = (0..=SPLINE_DEGREE)
            .map(|i| points(at(node(i, SPLINE_DEGREE))))
            .collect::<Option<Vec<_>>>()?;
        let curves: Vec<_> = (0..samples[0].len())
            .map(|k| {
                let mut span: Vec<_> = samples.iter().map(|points| points[k]).collect();
                interpolate(&mut span);
                BSplineCurve::new(KnotVec::bezier_knot(SPLINE_DEGREE), span)
            })
            .collect();
        let mut close = true;
        for i in 0..SPLINE_DEGREE {
            let t = (node(i, SPLINE_DEGREE) + node(i + 1, SPLINE_DEGREE)) / 2.0;
            let exact = points(at(t))?;
            close &= (curves.iter().zip(exact)).all(|(c, p)| c.subs(t).distance(p) <= tolerance);
        }
        if close {
            cuts.push(end);
            ends.pop();
        } else if end - start <= MIN_SPAN {
            return None;
        } else {
            ends.push((start + end) / 2.0);
        }
    }
    Some(cuts)
}

impl Frame {
    /// The point of the patch with this normal, from the center of the unit ball.
    fn point(&self, jet: Jet) -> Vector3 { self.normal + self.gradient(jet) }

    fn gradient(&self, [h, du, dv, ..]: Jet) -> Vector3 { self.dual * Vector3::new(h, du, dv) }

    fn radii(&self, jet: Jet) -> Radii {
        let [p, q, r] = self.axes;
        let gradient = self.gradient(jet);
        let [a, b, c] = array::from_fn(|i| jet[i + 3] - self.bend[i].dot(gradient));
        [
            p * p * a,
            p * (q * a + r * b),
            q * q * a + 2.0 * q * r * b + r * r * c,
        ]
        .map(|x| x * self.weight)
    }
}

/// Chebyshev point `i` of `0..=n` in the unit interval, dense near both ends.
fn node(i: usize, n: usize) -> f64 {
    if 2 * i > n {
        1.0 - node(n - i, n)
    } else {
        (1.0 - (PI * i as f64 / n as f64).cos()) / 2.0
    }
}

/// A polynomial of one parameter with two derivatives, for each one vanishing at both ends.
type Row = Vec<[f64; 3]>;

/// The inner Bernstein polynomials at `t`.
fn row(degree: usize, t: f64) -> Row {
    // Index `i` holds polynomial `i - 2`, so that both neighbours always exist.
    let bernstein = |n: usize| {
        let mut values = vec![0.0; degree + 5];
        let mut choose = 1.0;
        for i in 0..=n {
            values[i + 2] = choose * t.powi(i as i32) * (1.0 - t).powi((n - i) as i32);
            choose *= (n - i) as f64 / (i + 1) as f64;
        }
        values
    };
    let n = degree as f64;
    let [f, d, dd] = [degree, degree - 1, degree - 2].map(bernstein);
    (3..degree + 2)
        .map(|i| {
            [
                f[i],
                n * (d[i - 1] - d[i]),
                n * (n - 1.0) * (dd[i - 2] - 2.0 * dd[i - 1] + dd[i]),
            ]
        })
        .collect()
}

/// Parameters from just before to just behind the unit interval, dense near both ends.
fn grid(degree: usize, count: usize) -> Vec<(f64, Row)> {
    let at = |i| (1.0 + 2.0 * MARGIN) * node(i, count) - MARGIN;
    (0..=count).map(|i| (at(i), row(degree, at(i)))).collect()
}

/// The free functions, products of one polynomial of each parameter.
fn products<'a>(u: &'a Row, v: &'a Row) -> impl Iterator<Item = Jet> + 'a {
    u.iter()
        .cartesian_product(v)
        .map(|([a, da, dda], [b, db, ddb])| [a * b, da * b, a * db, dda * b, da * db, a * ddb])
}

/// Replaces samples at the Chebyshev points of each span by its Bézier control points.
fn interpolate(points: &mut [Point3]) {
    for start in (0..points.len() - 1).step_by(SPLINE_DEGREE) {
        let span = &mut points[start..=start + SPLINE_DEGREE];
        let samples: Vec<_> = span
            .iter()
            .enumerate()
            .map(|(i, &p)| (node(i, SPLINE_DEGREE), p))
            .collect();
        let curve = BSplineCurve::interpole(KnotVec::bezier_knot(SPLINE_DEGREE), samples);
        // Both ends are samples; keeping them makes neighbouring spans agree exactly.
        span[1..SPLINE_DEGREE].copy_from_slice(&curve.control_points()[1..SPLINE_DEGREE]);
    }
}

/// Smaller and larger principal radius.
fn eigenvalues([a, b, c]: Radii) -> [f64; 2] {
    let (middle, spread) = ((a + c) / 2.0, ((a - c) / 2.0).hypot(b));
    [middle - spread, middle + spread]
}

/// Both principal radii, unless the smaller is not positive.
fn principal(radii: Radii) -> Option<[f64; 2]> {
    Some(eigenvalues(radii)).filter(|[least, _]| *least > 0.0)
}

/// Zero at the smallest round's radius, steep below it and gentle above it.
fn penalty(radius: f64) -> f64 { radius.powi(-4) + 4.0 * radius - 5.0 }

fn radii_at(station: &Station, share: f64, free: &[f64]) -> Radii {
    let mut radii = array::from_fn(|i| BALL[i] + share * station.round[i]);
    for (value, part) in free.iter().zip(&station.free) {
        radii
            .iter_mut()
            .zip(part)
            .for_each(|(r, p)| *r += value * p);
    }
    radii
}

fn energy_of(stations: &[Station], share: f64, free: &[f64]) -> Option<f64> {
    stations
        .iter()
        .map(|station| {
            Some(
                principal(radii_at(station, share, free))?
                    .map(penalty)
                    .iter()
                    .sum::<f64>(),
            )
        })
        .sum()
}

/// The energy with its derivatives by the unknowns, and of its gradient by the share.
struct Slope {
    energy: f64,
    gradient: Vec<f64>,
    drift: Vec<f64>,
    matrix: Vec<Vec<f64>>,
}

fn slope(stations: &[Station], share: f64, free: &[f64]) -> Option<Slope> {
    let count = free.len();
    let mut result = Slope {
        energy: 0.0,
        gradient: vec![0.0; count],
        drift: vec![0.0; count],
        matrix: vec![vec![0.0; count]; count],
    };
    let mut parts = vec![[0.0; 3]; count];
    for station in stations {
        let radii = radii_at(station, share, free);
        let [least, most] = principal(radii)?;
        result.energy += penalty(least) + penalty(most);
        let first = |r: f64| 4.0 - 4.0 * r.powi(-5);
        let second = |r: f64| 20.0 * r.powi(-6);
        let mixed = if most - least > 1e-7 {
            (first(most) - first(least)) / (most - least)
        } else {
            second((least + most) / 2.0)
        };
        // The energy depends on the eigenvalues only: along both principal directions, and by
        // turning them.
        let (sin, cos) = (0.5 * (2.0 * radii[1]).atan2(radii[0] - radii[2])).sin_cos();
        let directions = [
            [sin * sin, -2.0 * cos * sin, cos * cos],
            [cos * cos, 2.0 * cos * sin, sin * sin],
            [-cos * sin, cos * cos - sin * sin, cos * sin],
        ];
        let along =
            |r: &Radii| directions.map(|d| d.iter().zip(r).map(|(d, r)| d * r).sum::<f64>());
        let first = [first(least), first(most), 0.0];
        let second = [second(least), second(most), 2.0 * mixed];
        parts
            .iter_mut()
            .zip(&station.free)
            .for_each(|(part, r)| *part = along(r));
        let round = along(&station.round);
        for (i, part) in parts.iter().enumerate() {
            let [a, b, c]: [f64; 3] = array::from_fn(|k| second[k] * part[k]);
            result.gradient[i] += (0..3).map(|k| first[k] * part[k]).sum::<f64>();
            result.drift[i] += a * round[0] + b * round[1] + c * round[2];
            let line = result.matrix[i][..=i].iter_mut();
            line.zip(&parts)
                .for_each(|(m, [p, q, r])| *m += a * p + b * q + c * r);
        }
    }
    Some(result)
}

/// Solves a symmetric positive definite system, given by its lower half, by Cholesky's method.
fn solve(mut matrix: Vec<Vec<f64>>, sides: [&[f64]; 2]) -> Option<[Vec<f64>; 2]> {
    let dot = |a: &[f64], b: &[f64]| -> f64 { a.iter().zip(b).map(|(a, b)| a * b).sum() };
    let count = matrix.len();
    for i in 0..count {
        for j in 0..=i {
            let rest = matrix[i][j] - dot(&matrix[i][..j], &matrix[j][..j]);
            matrix[i][j] = if i > j {
                rest / matrix[j][j]
            } else if rest > 0.0 {
                rest.sqrt()
            } else {
                return None;
            };
        }
    }
    Some(sides.map(|side| {
        let mut x = side.to_vec();
        for i in 0..count {
            x[i] = (x[i] - dot(&matrix[i][..i], &x[..i])) / matrix[i][i];
        }
        for i in (0..count).rev() {
            let rest: f64 = (i + 1..count).map(|j| matrix[j][i] * x[j]).sum();
            x[i] = (x[i] - rest) / matrix[i][i];
        }
        x
    }))
}
