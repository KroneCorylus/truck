//! Parameter curves for ellipse arcs on cylinders in default builds.
//!
//! A reader that finds none has to project the ellipse itself. OpenCASCADE interpolates 23
//! projected points, and between them its curve misses the ellipse by far more than the edge
//! tolerance it declares.
//!
//! Every fit is checked over its whole domain against [`SUPPORT_AGREEMENT`], from the decimals
//! in the file and in ordinary `f64` arithmetic. Arcs that miss it keep the plain `ELLIPSE`.
//! This is independent of the interval ledger behind `ellipse-reviewed-glibc`: it neither runs
//! that code nor bounds how a reader evaluates the file.

use super::geometry::{ellipse_axes, fmt_pcurve, placement, PCURVE_ENTITIES};
use super::modeling::SUPPORT_AGREEMENT;
use super::{Result, *};
use crate::common::{trim_error, TRIM_AGREEMENT};
use std::f64::consts::{FRAC_PI_2, TAU};
use truck_geometry::prelude::*;
use truck_modeling::{Curve, Elementary, Surface};
use truck_topology::compress::CompressedShell;

type Conic = Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>;

/// The number a reader parses back.
fn written(x: f64) -> f64 { FloatDisplay(x).to_string().parse().unwrap_or(f64::NAN) }

/// Orthonormal axes that a reader derives from the written `z` and reference directions.
fn frame(z: Vector3, x: Vector3) -> [Vector3; 3] {
    let z = z.map(written).normalize();
    let y = z.cross(x.map(written)).normalize();
    [y.cross(z), y, z]
}

/// Rounding allowance for evaluating positions built from coordinates of size `scale`.
fn rounding(scale: f64) -> f64 { 64.0 * f64::EPSILON * scale }

/// Bounds `|f(t)|` for all `t`, for `f(t) = c + a cos(t) + b sin(t)`. Three equispaced samples
/// determine such an `f`, and 5/3 is the Lebesgue constant of that interpolation.
fn harmonic_bound(f: impl Fn(f64) -> f64) -> f64 {
    let samples = [0.0, TAU / 3.0, -TAU / 3.0].map(f);
    // Sum instead of taking a maximum, which would drop a NaN.
    match samples.iter().sum::<f64>().is_finite() {
        true => samples.into_iter().fold(0.0, f64::max) * 5.0 / 3.0,
        false => f64::INFINITY,
    }
}

/// A written ellipse arc, in the parameter of the reader.
#[derive(Clone, Debug)]
struct Arc {
    /// Trims in the parameter of the written `ELLIPSE`.
    trims: (f64, f64),
    range: (f64, f64),
    center: Point3,
    a: Vector3,
    b: Vector3,
}

impl Arc {
    fn new(conic: &Conic, ends: [Point3; 2]) -> Option<Self> {
        let transform = conic.transform();
        let (a, b, axis, phase) = ellipse_axes(transform);
        let (ra, rb) = (a.magnitude(), b.magnitude());
        if ra.near(&rb) {
            return None; // Written as a `CIRCLE`, whose parameter curve is a line.
        }
        let [x, y, _] = frame(axis.0, a / ra);
        let (a, b) = (x * written(ra), y * written(rb));
        // OpenCASCADE puts the major axis first, which shifts the parameter by a quarter turn.
        let (a, b, shift) = match written(rb) > written(ra) {
            true => (-b, a, FRAC_PI_2),
            false => (a, b, 0.0),
        };
        let (lo, hi) = conic.entity().range_tuple();
        // Start in [0, TAU), and within the reader's parameter confusion of 0 exactly there.
        let start = lo - phase + shift;
        let turn = ((start + 1e-9) / TAU).floor() * TAU;
        let first = if (start - turn).abs() < 1e-9 {
            -shift
        } else {
            lo - phase - turn
        };
        let trims = (written(first), written(hi - phase - turn));
        let arc = Self {
            trims,
            range: (shift + trims.0, shift + trims.1),
            center: transform[3].to_point().map(written),
            a,
            b,
        };
        let offset = shift - phase - turn;
        let source = |t: f64| {
            let (sin, cos) = t.sin_cos();
            transform[3].to_point() + transform[0].truncate() * cos + transform[1].truncate() * sin
        };
        let ends = ends.map(|p| p.map(written));
        let error = harmonic_bound(|t| source(t).distance(arc.point(t + offset)))
            .max(arc.point(arc.range.0).distance(ends[0]))
            .max(arc.point(arc.range.1).distance(ends[1]))
            + rounding(arc.scale());
        let span = arc.range.1 - arc.range.0;
        // The importer rejects trims whose rounding moves the arc too far.
        let radius = arc.a.magnitude();
        let trim_error = trim_error(radius + rounding(radius), arc.trims);
        // Ends closer than the reader's precision would make the edge closed or degenerate.
        (span > 0.0
            && span < TAU
            && error <= SUPPORT_AGREEMENT
            && trim_error <= TRIM_AGREEMENT
            && ends[0].distance(ends[1]) > 4.0 * SUPPORT_AGREEMENT)
            .then_some(arc)
    }

    fn point(&self, t: f64) -> Point3 {
        let (sin, cos) = t.sin_cos();
        self.center + self.a * cos + self.b * sin
    }

    fn scale(&self) -> f64 {
        self.center.to_vec().magnitude() + self.a.magnitude() + self.b.magnitude()
    }

    /// Fits `u = phase ± t` and `v = v0 + va cos(t) + vb sin(t)`. The first is linear and thus
    /// exact. The second is interpolated up to second derivatives by a C2 quintic spline, whose
    /// error is at most `h^6 / 46080` times the sixth derivative on spans of length `h`.
    fn on_cylinder(&self, origin: Point3, axis: Vector3, radius: f64) -> Option<Pcurve> {
        let position = placement(origin, axis).0;
        let [x, y, z] = frame(position[2].truncate(), position[0].truncate());
        let (origin, radius) = (position[3].to_point().map(written), written(radius));
        let Self { a, b, .. } = *self;
        let (lo, hi) = self.range;

        let sign = a.cross(b).dot(z).signum();
        let phase = a.dot(y).atan2(a.dot(x));
        // Centre the arc in the chart of the reader.
        let phase = phase - ((phase + sign * (lo + hi) / 2.0) / TAU).floor() * TAU;
        let (v0, va, vb) = ((self.center - origin).dot(z), a.dot(z), b.dot(z));
        let uv = |t: f64| {
            let (sin, cos) = t.sin_cos();
            Point2::new(phase + sign * t, v0 + va * cos + vb * sin)
        };
        let support = |p: Point2| {
            let (sin, cos) = p.x.sin_cos();
            origin + (x * cos + y * sin) * radius + z * p.y
        };
        let scale = self.scale() + origin.to_vec().magnitude() + radius + v0.abs();
        let error = harmonic_bound(|t| self.point(t).distance(support(uv(t)))) + rounding(scale);
        let budget = SUPPORT_AGREEMENT / 4.0;
        let amplitude = va.hypot(vb);
        if !(error <= SUPPORT_AGREEMENT && amplitude <= scale) {
            return None;
        }
        let step = (46080.0 * budget / amplitude).powf(1.0 / 6.0);
        let count = ((hi - lo) / step).ceil().max(1.0) as usize;

        let breaks: Vec<_> = (0..=count)
            .map(|i| match i == count {
                true => written(hi),
                false => written(lo + (hi - lo) * i as f64 / count as f64),
            })
            .collect();
        // Poles of a quintic with triple knots `p, t, n` are its blossoms at `(t, t, t, p, p)`,
        // `(t, t, t, p, n)` and `(t, t, t, n, n)`.
        let mut knots = vec![breaks[0]; 3];
        let mut poles = Vec::new();
        for (i, &t) in breaks.iter().enumerate() {
            let (sin, cos) = t.sin_cos();
            let first = Vector2::new(sign, vb * cos - va * sin);
            let second = Vector2::new(0.0, -va * cos - vb * sin);
            let previous = breaks[i.saturating_sub(1)] - t;
            let next = breaks[(i + 1).min(count)] - t;
            for [r, s] in [[previous, previous], [previous, next], [next, next]] {
                poles.push(uv(t) + first * ((r + s) / 5.0) + second * (r * s / 20.0));
            }
            knots.extend([t; 3]);
        }
        knots.extend([breaks[count]; 3]);

        let h = breaks.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
        let stored = |i: usize| {
            let shift = |p: &Point2| (written(p[i]) - p[i]).abs();
            poles.iter().map(shift).fold(0.0, f64::max)
        };
        let error = error + amplitude * h.powi(6) / 46080.0 + radius * stored(0) + stored(1);
        (error <= SUPPORT_AGREEMENT && breaks.windows(2).all(|w| w[0] < w[1]))
            .then(|| BSplineCurve::new(KnotVec::from(knots), poles))
    }
}

type Pcurve = BSplineCurve<Point2>;

/// An ellipse arc with its parameter curves on the surfaces `#surface` of the shell.
#[derive(Clone, Debug)]
pub(super) struct SurfaceCurve {
    pub(super) start: usize,
    trims: (f64, f64),
    pcurves: Vec<(usize, Pcurve)>,
}

/// Fits the ellipses of a shell on their cylinders. New entities are numbered from `start`.
pub(super) fn surface_curves(
    shell: &CompressedShell<Point3, Curve, Surface>,
    surface_indices: &[usize],
    mut start: usize,
) -> Vec<Option<SurfaceCurve>> {
    let mut faces = vec![Vec::new(); shell.edges.len()];
    for (i, face) in shell.faces.iter().enumerate() {
        for edge in face.boundaries.iter().flatten() {
            if let Some(faces) = faces.get_mut(edge.index) {
                faces.push(i);
            }
        }
    }
    let fit = |edge: usize| {
        let Curve::Conic(conic) = &shell.edges[edge].curve else {
            return None;
        };
        // One face on both sides would need a seam curve.
        if faces[edge].len() > 2 || matches!(faces[edge][..], [a, b] if a == b) {
            return None;
        }
        let (front, back) = shell.edges[edge].vertices;
        let mut ends = [*shell.vertices.get(front)?, *shell.vertices.get(back)?];
        if !conic.orientation() {
            ends.reverse();
        }
        let arc = Arc::new(conic, ends)?;
        let mut pcurves = Vec::new();
        for &face in &faces[edge] {
            if let Some((
                Elementary::Cylinder {
                    origin,
                    axis,
                    radius,
                },
                _,
            )) = shell.faces[face].surface.elementary()
            {
                let pcurve = arc.on_cylinder(origin, axis, radius)?;
                pcurves.push((surface_indices[face], pcurve));
            }
        }
        (!pcurves.is_empty()).then_some((arc.trims, pcurves))
    };
    (0..shell.edges.len())
        .map(|edge| {
            let (trims, pcurves) = fit(edge)?;
            let curve = SurfaceCurve {
                start,
                trims,
                pcurves,
            };
            start += curve.step_length();
            Some(curve)
        })
        .collect()
}

impl StepLength for SurfaceCurve {
    fn step_length(&self) -> usize {
        let length = |(_, pcurve): &(usize, Pcurve)| PCURVE_ENTITIES + pcurve.step_length();
        2 + self.pcurves.iter().map(length).sum::<usize>()
    }
}

impl SurfaceCurve {
    /// Writes the entities, with every index moved by `offset`. `ellipse` is the final index of
    /// the untrimmed curve.
    pub(super) fn fmt(&self, offset: usize, ellipse: usize, f: &mut Formatter<'_>) -> Result {
        let idx = offset + self.start;
        let mut cursor = idx + 2;
        let indices: Vec<_> = self
            .pcurves
            .iter()
            .map(|(_, pcurve)| {
                let idx = cursor;
                cursor += PCURVE_ENTITIES + pcurve.step_length();
                idx
            })
            .collect();
        f.write_fmt(format_args!(
            "#{idx} = SURFACE_CURVE('', #{trimmed}, {pcurves}, .CURVE_3D.);
#{trimmed} = TRIMMED_CURVE('', #{ellipse}, (PARAMETER_VALUE({lo})), (PARAMETER_VALUE({hi})), .T., .PARAMETER.);\n",
            trimmed = idx + 1,
            pcurves = IndexSliceDisplay(indices.iter().copied()),
            lo = FloatDisplay(self.trims.0),
            hi = FloatDisplay(self.trims.1),
        ))?;
        self.pcurves
            .iter()
            .zip(indices)
            .try_for_each(|((surface, pcurve), idx)| fmt_pcurve(pcurve, idx, offset + surface, f))
    }
}
