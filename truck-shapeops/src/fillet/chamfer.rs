use super::chain_guide::{ChainGuide, GuideEnd};
use super::open_shell::{ends_on_boundary, free_end_edge};
use super::*;
use std::result::Result;
use truck_base::cgmath64::control_point::ControlPoint;
use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic};

/// Number of samples along the edge is at least this, so a cubic interpolation is always possible.
const MIN_SAMPLES: usize = 4;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum DistanceMode {
    TangentProjection,
    NormalSection,
    NormalSectionAngle { reference_side: bool, radians: f64 },
}

/// `origin` holds the parameters of `point`.
pub(super) fn contact_parameter<S>(
    surface: &S,
    origin: (f64, f64),
    (point, tangent): (Point3, Vector3),
    distance: f64,
    sign: f64,
    mode: DistanceMode,
) -> Option<(f64, f64)>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let normal = surface.normal(origin.0, origin.1);
    let inward = normal.cross(tangent) * sign;
    let target = point + inward * distance;
    let mut uv = surface.search_nearest_parameter(target, Some(origin), 100)?;
    if mode == DistanceMode::TangentProjection {
        // The edge is already this close, so anything farther is not the nearest point.
        let nearest = surface.subs(uv.0, uv.1).distance(target) <= distance + TOLERANCE;
        return nearest.then_some(uv);
    }
    // Intersect the support with the edge's normal plane and the requested distance sphere.
    let residual = |uv: (f64, f64)| {
        let delta = surface.subs(uv.0, uv.1) - point;
        Vector2::new(
            delta.dot(tangent),
            (delta.magnitude2() - distance * distance) / (2. * distance),
        )
    };
    let tolerance = (distance * 1e-10).max(1e-12);
    for _ in 0..32 {
        let delta = surface.subs(uv.0, uv.1) - point;
        let value = residual(uv);
        if !value.x.is_finite() || !value.y.is_finite() || delta.dot(inward) <= 0. {
            return None;
        }
        if value.magnitude2() <= tolerance * tolerance {
            return (surface.normal(uv.0, uv.1).dot(normal) > 0.).then_some(uv);
        }
        let du = surface.uder(uv.0, uv.1);
        let dv = surface.vder(uv.0, uv.1);
        let a = Vector2::new(du.dot(tangent), du.dot(delta) / distance);
        let b = Vector2::new(dv.dot(tangent), dv.dot(delta) / distance);
        let det = a.x * b.y - b.x * a.y;
        if !det.is_finite() || det.abs() <= 1e-12 * a.magnitude() * b.magnitude() {
            return None;
        }
        let step = Vector2::new(
            (b.y * value.x - b.x * value.y) / det,
            (a.x * value.y - a.y * value.x) / det,
        );
        uv = (0..8).find_map(|i| {
            let step = step / 2_f64.powi(i);
            let next = (uv.0 - step.x, uv.1 - step.y);
            (next.0.is_finite()
                && next.1.is_finite()
                && residual(next).magnitude2() < value.magnitude2())
            .then_some(next)
        })?;
    }
    None
}

/// The direction in which a bevel leaves its contact on the reference support, in the section normal
/// to `tangent`. The normals are those of the other support at the guide and of the reference.
pub(super) fn bevel_direction(
    [normal, reference_normal]: [Vector3; 2],
    tangent: Vector3,
    reference_sign: f64,
    angle: f64,
) -> Vector3 {
    let inward = normal.cross(tangent) * -reference_sign;
    let section = reference_normal.cross(tangent).normalize() * reference_sign;
    // The bevel turns to the side of the reference on which the other support leaves the edge.
    let side = reference_sign * inward.dot(reference_normal).signum();
    -section * angle.cos() + tangent.cross(section) * (side * angle.sin())
}

/// `origin` holds the parameters of `guide`.
fn angle_contact_parameter<S>(
    surface: &S,
    origin: (f64, f64),
    (guide, tangent): (Point3, Vector3),
    (reference, reference_normal): (Point3, Vector3),
    reference_sign: f64,
    angle: f64,
) -> Option<(f64, f64)>
where
    S: ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>,
{
    let normal = surface.normal(origin.0, origin.1);
    let inward = normal.cross(tangent) * -reference_sign;
    let direction = bevel_direction([normal, reference_normal], tangent, reference_sign, angle);
    let perpendicular = tangent.cross(direction);
    let length = (guide - reference).dot(normal) / direction.dot(normal);
    if !length.is_finite() || length <= 0. {
        return None;
    }
    let mut uv =
        surface.search_nearest_parameter(reference + direction * length, Some(origin), 100)?;
    // The bevel ray is the intersection of two planes through the reference contact.
    let residual = |uv: (f64, f64)| {
        let delta = surface.subs(uv.0, uv.1) - reference;
        Vector2::new(delta.dot(tangent), delta.dot(perpendicular))
    };
    let tolerance = (guide.distance(reference) * 1e-10).max(1e-12);
    for _ in 0..32 {
        let point = surface.subs(uv.0, uv.1);
        let value = residual(uv);
        if !value.x.is_finite() || !value.y.is_finite() || (point - guide).dot(inward) <= 0. {
            return None;
        }
        if value.magnitude2() <= tolerance * tolerance {
            return ((point - reference).dot(direction) > 0.
                && surface.normal(uv.0, uv.1).dot(normal) > 0.)
                .then_some(uv);
        }
        let du = surface.uder(uv.0, uv.1);
        let dv = surface.vder(uv.0, uv.1);
        let a = Vector2::new(du.dot(tangent), du.dot(perpendicular));
        let b = Vector2::new(dv.dot(tangent), dv.dot(perpendicular));
        let det = a.x * b.y - b.x * a.y;
        if !det.is_finite() || det.abs() <= 1e-12 * a.magnitude() * b.magnitude() {
            return None;
        }
        let step = Vector2::new(
            (b.y * value.x - b.x * value.y) / det,
            (a.x * value.y - a.y * value.x) / det,
        );
        uv = (0..8).find_map(|i| {
            let step = step / 2_f64.powi(i);
            let next = (uv.0 - step.x, uv.1 - step.y);
            (next.0.is_finite()
                && next.1.is_finite()
                && residual(next).magnitude2() < value.magnitude2())
            .then_some(next)
        })?;
    }
    None
}

fn unwrap_contact<S: ParametricSurface3D>(
    surface: &S,
    uv: &mut (f64, f64),
    hint: Option<(f64, f64)>,
) {
    if let Some((u, v)) = hint {
        if let Some(period) = surface.u_period() {
            uv.0 += ((u - uv.0) / period).round() * period;
        }
        if let Some(period) = surface.v_period() {
            uv.1 += ((v - uv.1) / period).round() * period;
        }
    }
}

fn contact_pair<S>(
    surfaces: [&S; 2],
    section @ (point, _): (Point3, Vector3),
    (d0, d1): (f64, f64),
    hints: &mut [Option<(f64, f64)>; 2],
    extent: ContactExtent<'_>,
    mode: DistanceMode,
) -> Option<[(Point2, Point3); 2]>
where
    S: ParametricSurface3D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>,
{
    let locate = |side: usize| {
        let (surface, hint) = (surfaces[side], hints[side]);
        let found = surface.search_parameter(point, hint, 100);
        match extent {
            // The guide leaves curved supports past the ends of its edge.
            ContactExtent::Chain(..) => {
                found.or_else(|| surface.search_nearest_parameter(point, hint, 100))
            }
            _ => found,
        }
    };
    let origin = |side: usize| {
        hints[side]
            .filter(|&(u, v)| surfaces[side].subs(u, v).near(&point))
            .or_else(|| locate(side))
    };
    let mut parameters = if let DistanceMode::NormalSectionAngle {
        reference_side,
        radians,
    } = mode
    {
        let side = usize::from(reference_side);
        let sign = if reference_side { -1. } else { 1. };
        let reference = surfaces[side];
        let uv = contact_parameter(reference, origin(side)?, section, d0, sign, mode)?;
        let other = angle_contact_parameter(
            surfaces[1 - side],
            locate(1 - side)?,
            section,
            (reference.subs(uv.0, uv.1), reference.normal(uv.0, uv.1)),
            sign,
            radians,
        )?;
        if reference_side {
            [other, uv]
        } else {
            [uv, other]
        }
    } else {
        [
            contact_parameter(surfaces[0], origin(0)?, section, d0, 1., mode)?,
            contact_parameter(surfaces[1], origin(1)?, section, d1, -1., mode)?,
        ]
    };
    for side in 0..2 {
        unwrap_contact(surfaces[side], &mut parameters[side], hints[side]);
        hints[side] = Some(parameters[side]);
    }
    Some(std::array::from_fn(|side| {
        let uv = parameters[side];
        (Point2::from(uv), surfaces[side].subs(uv.0, uv.1))
    }))
}

/// Knots where the edge, and each support in either direction, is at most C1.
#[derive(PartialEq)]
pub(super) struct Joints {
    pub(super) edge: Vec<f64>,
    pub(super) supports: [[Vec<f64>; 2]; 2],
}

#[derive(Clone, Copy)]
pub(super) enum ContactExtent<'a> {
    Bounded,
    Cap,
    Supports(&'a [f64]),
    /// Follows both supports for a known length past each end of the edge.
    Corners {
        knots: &'a [f64],
        /// If given, the contacts are fitted separately between the joints instead of as one
        /// smooth curve.
        joints: Option<&'a Joints>,
        reach: [f64; 2],
    },
    /// Follows the guide of a chain on an open shell, for the edge with this index.
    Chain(&'a ChainGuide, usize),
}

impl ContactExtent<'_> {
    pub(super) fn follows_supports(self) -> bool {
        matches!(self, Self::Supports(_) | Self::Corners { .. })
    }
}

/// Outside a trimmed spline, intersect both supports with a plane normal to
/// the endpoint tangent. The tangent line only locates the plane. Between corners `seeds`
/// returns the station's support parameters, which start the search at the next one.
fn station<C, S>(
    edge: &C,
    [s0, s1]: [&S; 2],
    t: f64,
    extent: ContactExtent<'_>,
    seeds: &mut [Option<(f64, f64)>; 2],
) -> Option<(Point3, Vector3)>
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>,
{
    if let ContactExtent::Chain(guide, index) = extent {
        return guide.station(index, t);
    }
    if !extent.follows_supports() {
        return Some((edge.subs(t), edge.der(t).normalize()));
    }
    let (a, b) = edge.range_tuple();
    let end = t.clamp(a, b);
    let p = edge.subs(end);
    let d = edge.der(end);
    if !d.magnitude2().is_finite() || d.magnitude2() == 0. {
        return None;
    }
    let direction = d.normalize();
    let target = p + d * (t - end);
    let section = IntersectionCurve::new(s0, s1, Line(target, target + direction));
    let locate = |surface: &S, seed: Option<(f64, f64)>| {
        seed.and_then(|_| surface.search_nearest_parameter(p, seed, 100))
            .filter(|&(u, v)| surface.subs(u, v).near(&p))
            .or_else(|| surface.search_parameter(p, None, 100))
    };
    let (point, uv0, uv1) = section.search_triple_with_hints(
        0.,
        Some(locate(s0, seeds[0])?),
        Some(locate(s1, seeds[1])?),
        100,
    )?;
    if matches!(extent, ContactExtent::Corners { .. }) {
        *seeds = [Some(uv0.into()), Some(uv1.into())];
    }
    let tangent = s0.normal(uv0.x, uv0.y).cross(s1.normal(uv1.x, uv1.y));
    let alignment = direction.dot(tangent);
    if !alignment.is_finite()
        || alignment.abs() < 1e-8
        || !point.near(&s0.subs(uv0.x, uv0.y))
        || !point.near(&s1.subs(uv1.x, uv1.y))
        || (point - target).dot(direction).abs() > TOLERANCE
        || point.distance(target) > p.distance(target) + TOLERANCE
    {
        return None;
    }
    Some((point, tangent.normalize() * alignment.signum()))
}

pub(super) fn interpolate<P>(
    degree: usize,
    params: &[f64],
    points: impl Iterator<Item = P>,
) -> Option<BSplineCurve<P>>
where
    P: ControlPoint<f64> + Copy,
{
    let (t0, t1) = (params[0], params[params.len() - 1]);
    let mut knots = vec![t0; degree + 1];
    knots.extend(params[1..params.len() - 1].windows(degree).map(|p| {
        p[1..]
            .iter()
            .fold(p[0], |knot, t| knot + (t - p[0]) / degree as f64)
    }));
    knots.extend(vec![t1; degree + 1]);
    let parameter_points: Vec<_> = params.iter().copied().zip(points).collect();
    BSplineCurve::try_interpole(knots.into(), parameter_points).ok()
}

/// Parameters between `params` where the edge or a contact crosses a joint of a support.
/// `locate` returns the parameters of both contacts, then those of the edge on both supports.
fn crossings(
    params: &[f64],
    support_joints: &[[Vec<f64>; 2]; 2],
    locate: impl Fn(f64, &mut [Option<(f64, f64)>; 2]) -> Option<[Point2; 4]>,
) -> Option<Vec<f64>> {
    let mut seeds = [None; 2];
    let samples = params
        .iter()
        .map(|&t| locate(t, &mut seeds).map(|uvs| (t, uvs, seeds)))
        .collect::<Option<Vec<_>>>()?;
    let mut found = Vec::new();
    for (i, axis) in (0..4).flat_map(|i| [(i, 0), (i, 1)]) {
        for &joint in &support_joints[i % 2][axis] {
            // Running along the joint does not cross it.
            let clear: Vec<_> = samples
                .iter()
                .filter(|(_, uvs, _)| (uvs[i][axis] - joint).abs() > TOLERANCE * 1e-3)
                .collect();
            for pair in clear.windows(2) {
                let (mut lo, mut hi, mut seeds) = (pair[0].0, pair[1].0, pair[0].2);
                let below = pair[0].1[i][axis] < joint;
                if below == (pair[1].1[i][axis] < joint) {
                    continue;
                }
                for _ in 0..40 {
                    let middle = lo + (hi - lo) / 2.;
                    if (locate(middle, &mut seeds)?[i][axis] < joint) == below {
                        lo = middle;
                    } else {
                        hi = middle;
                    }
                }
                found.push(lo);
            }
        }
    }
    Some(found)
}

/// Interpolates the stretches between consecutive `joints` one by one. The joints are in `params`.
/// A stretch with few samples is a single segment of lower degree, raised to `degree`.
fn interpolate_stretches<P>(
    degree: usize,
    joints: &[f64],
    params: &[f64],
    points: &[P],
) -> Option<BSplineCurve<P>>
where
    P: ControlPoint<f64> + Tolerance,
{
    let mut ends: Vec<_> = joints
        .iter()
        .map(|joint| params.partition_point(|t| t < joint))
        .collect();
    ends.push(params.len() - 1);
    let mut start = 0;
    let mut stretches = ends.into_iter().map(|end| {
        let range = std::mem::replace(&mut start, end)..=end;
        let points = points[range.clone()].iter().copied();
        let mut curve = interpolate(
            degree.min(range.end() - range.start()),
            &params[range],
            points,
        )?;
        while curve.degree() < degree {
            curve.elevate_degree();
        }
        Some(curve)
    });
    let first = stretches.next()??;
    stretches.try_fold(first, |curve, next| {
        let mut next = next?;
        // Rounding in the ends would otherwise leave two poles at the joint.
        *next.control_point_mut(0) = *curve.control_points().last()?;
        curve.try_concat(&next).ok()
    })
}

#[allow(clippy::type_complexity)]
pub(super) fn fit_contact_curves<C, S>(
    edge: &C,
    [surface0, surface1]: [&S; 2],
    distances: (f64, f64),
    tol: f64,
    extent: ContactExtent<'_>,
    mode: DistanceMode,
) -> Option<(
    Vec<f64>,
    [PCurve<BSplineCurve<Point2>, S>; 2],
    [BSplineCurve<Point3>; 2],
)>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
{
    let contact = |t, hints: &mut [Option<(f64, f64)>; 2], seeds: &mut _| {
        let section = station(edge, [surface0, surface1], t, extent, seeds)?;
        if extent.follows_supports() {
            *hints = *seeds;
        }
        contact_pair(
            [surface0, surface1],
            section,
            distances,
            hints,
            extent,
            mode,
        )
    };
    let (a, b) = edge.range_tuple();
    let limit = |end: f64, sign: f64| {
        if matches!(extent, ContactExtent::Bounded) {
            return Some(end);
        }
        let speed = edge.der(end).magnitude();
        let distance = match mode {
            DistanceMode::NormalSectionAngle { radians, .. } if extent.follows_supports() => {
                distances.0 * radians.tan().max(1.)
            }
            _ => distances.0.max(distances.1),
        };
        if !speed.is_finite() || speed <= 0. {
            return None;
        }
        let length = match extent {
            ContactExtent::Corners { reach, .. } => reach[usize::from(sign > 0.)],
            ContactExtent::Chain(guide, index) => {
                match guide.edges[index].ends[usize::from(sign > 0.)] {
                    GuideEnd::Open(reach) => reach,
                    GuideEnd::Joint(t) => return Some(t),
                }
            }
            _ => 2. * distance,
        };
        let delta = sign * length / speed;
        if !delta.is_finite() || !(end + delta).is_finite() {
            return None;
        }
        if matches!(extent, ContactExtent::Cap) {
            return Some(end + delta);
        }
        let mut last = end;
        let mut seeds = [None; 2];
        for i in 1..=32 {
            let t = end + delta * i as f64 / 32.;
            if contact(t, &mut [None; 2], &mut seeds).is_none() {
                break;
            }
            last = t;
        }
        Some(last)
    };
    let (t0, t1) = (limit(a, -1.)?, limit(b, 1.)?);
    if t0 >= t1 {
        return None;
    }
    // Sample both extensions before fitting, leaving room for local refinement.
    let count = if extent.follows_supports() {
        65
    } else {
        if matches!(extent, ContactExtent::Cap) {
            // An intersection curve may have no points on its extensions.
            algo::curve::try_parameter_division(edge, (t0, t1), tol)?;
        }
        let (a, b) = match extent {
            ContactExtent::Chain(..) => (a, b),
            _ => (t0, t1),
        };
        let spans = edge
            .parameter_division((a, b), tol)
            .0
            .len()
            .max(MIN_SAMPLES)
            - 1;
        (spans as f64 * ((t1 - t0) / (b - a))).ceil() as usize + 1
    };
    let budget = count.max(257);
    let fit_tolerance2 = tol.min(TOLERANCE * 0.1).powi(2);
    // A contact passes on to the next edge in a curve that a single segment does not follow.
    let least = match extent {
        ContactExtent::Chain(..) => MIN_SAMPLES - 1,
        _ => 1,
    };
    let spread = |joints: &[f64], count: usize| {
        if joints.is_empty() {
            let at = |i: usize| t0 + (t1 - t0) * i as f64 / (count - 1) as f64;
            return (0..count).map(at).collect();
        }
        let mut params = vec![t0];
        let mut start = t0;
        for &end in joints.iter().chain([&t1]) {
            let share = (end - start) / (t1 - t0);
            let n = (((count - 1) as f64 * share).ceil() as usize).max(least);
            params.extend((1..n).map(|i| start + (end - start) * i as f64 / n as f64));
            params.push(end);
            start = end;
        }
        params
    };
    let mut joints = Vec::new();
    if let ContactExtent::Chain(guide, index) = extent {
        // The guide can change its curvature where it passes on to the next edge.
        let ends = [a, b].into_iter().zip(guide.edges[index].ends);
        let inner = ends.filter(|&(t, end)| matches!(end, GuideEnd::Joint(_)) && t0 < t && t < t1);
        joints.extend(inner.map(|(t, _)| t));
    }
    let mut params = spread(&joints, count);
    let mut degree = 3;
    if let ContactExtent::Corners {
        knots,
        joints: Some(at_most_c1),
        ..
    } = extent
    {
        // A contact turns or changes pace abruptly at the ends of the edge and at the joints,
        // which no smooth curve can follow closely on a large part.
        let inside = |t: &&f64| t0 < **t && **t < t1;
        joints.extend([a, b].iter().chain(&at_most_c1.edge).filter(inside));
        joints.sort_by(f64::total_cmp);
        joints.dedup();
        params.extend_from_slice(&joints);
        params.sort_by(f64::total_cmp);
        let speed = |t: f64| edge.der(t.clamp(a, b)).magnitude();
        for t in crossings(&params, &at_most_c1.supports, |t, seeds| {
            let [(uv0, _), (uv1, _)] = contact(t, &mut [None; 2], seeds)?;
            Some([uv0, uv1, seeds[0]?.into(), seeds[1]?.into()])
        })? {
            let distinct = |s: &f64| (s - t).abs() * speed(t) > fit_tolerance2.sqrt();
            if [t0, t1].iter().chain(&joints).all(distinct) {
                joints.push(t);
            }
        }
        joints.sort_by(f64::total_cmp);
        // Between the joints a high order keeps large parts within the budget.
        degree = 5;
        params = spread(&joints, count);
        *params.last_mut()? = t1;
        // Anchor each change of span so a short span cannot escape validation.
        params.extend(knots.iter().filter(inside));
        params.sort_by(f64::total_cmp);
        params.dedup();
        if params.len() > budget {
            return None;
        }
    } else if let ContactExtent::Supports(knots) | ContactExtent::Corners { knots, .. } = extent {
        *params.last_mut()? = t1;
        // Anchor each change of span so a short span cannot escape validation.
        if knots.len() > 2 {
            params.extend_from_slice(knots);
            params.sort_by(f64::total_cmp);
            params.dedup();
            if params.len() > budget {
                return None;
            }
        }
    }
    let mut local_refinements = 0;
    loop {
        let mut hints = [None; 2];
        let mut seeds = [None; 2];
        let samples = params
            .iter()
            .map(|&t| contact(t, &mut hints, &mut seeds))
            .collect::<Option<Vec<_>>>()?;
        let fit = |i: usize, surface: &S| {
            let (uvs, points): (Vec<_>, Vec<_>) = samples.iter().map(|s| s[i]).unzip();
            let uv = interpolate_stretches(degree, &joints, &params, &uvs)?;
            let rail = interpolate_stretches(degree, &joints, &params, &points)?;
            Some((PCurve::new(uv, surface.clone()), rail))
        };
        let (pc0, c0) = fit(0, surface0)?;
        let (pc1, c1) = fit(1, surface1)?;
        let pcurves = [pc0, pc1];
        let curves = [c0, c1];
        // The ruled surface must contain its support pcurves at kernel consistency tolerance.
        let fits = |pair: &[f64]| {
            (0..=4).all(|i| {
                let t = pair[0] + (pair[1] - pair[0]) * i as f64 / 4.;
                (0..2).all(|side| {
                    let point = pcurves[side].subs(t);
                    point.distance2(curves[side].subs(t)) <= fit_tolerance2
                        || curves[side]
                            .search_nearest_parameter(point, Some(t), 100)
                            .filter(|u| u.is_finite())
                            .is_some_and(|u| {
                                point.distance2(curves[side].subs(u.clamp(t0, t1)))
                                    <= fit_tolerance2
                            })
                })
            })
        };
        if params.windows(2).all(fits) {
            return Some((params, pcurves, curves));
        }
        let count = params.len().checked_mul(2)?.checked_sub(1)?;
        if count <= budget && !extent.follows_supports() {
            params = spread(&joints, count);
        } else {
            if local_refinements == 8 {
                return None;
            }
            local_refinements += 1;
            let refinement: Option<Vec<_>> = params
                .windows(2)
                .filter(|pair| !fits(pair))
                .map(|pair| {
                    let midpoint = pair[0] + (pair[1] - pair[0]) / 2.;
                    (pair[0] < midpoint && midpoint < pair[1]).then_some(midpoint)
                })
                .collect();
            let refinement = refinement?;
            if refinement.is_empty() || params.len() + refinement.len() > budget {
                return None;
            }
            params.extend(refinement);
            params.sort_by(f64::total_cmp);
        }
    }
}

/// Rejects collapsed or reversed offsets and fits that separate a contact edge from either
/// its supporting face or the ruled chamfer by more than the fitting tolerance.
/// Returns `None` when a station has no contact.
pub(super) fn contacts_match<C, S>(
    edge: &C,
    [surface0, surface1]: [&S; 2],
    distances: (f64, f64),
    tol: f64,
    extent: ContactExtent<'_>,
    mode: DistanceMode,
    (params, contacts, rails): (&[f64], &[C; 2], &[BSplineCurve<Point3>; 2]),
) -> Option<bool>
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>,
{
    let mut seeds = [None; 2];
    for pair in params.windows(2) {
        for i in 0..=4 {
            let t = pair[0] + (pair[1] - pair[0]) * i as f64 / 4.0;
            let section = station(edge, [surface0, surface1], t, extent, &mut seeds)?;
            let expected = contact_pair(
                [surface0, surface1],
                section,
                distances,
                &mut seeds.clone(),
                extent,
                mode,
            )?;
            for side in 0..2 {
                let q = contacts[side].subs(t);
                let advance = contacts[side].der(t).dot(section.1);
                if !advance.is_finite()
                    || advance <= 0.0
                    || q.distance(expected[side].1) > tol
                    || q.distance(rails[side].subs(t)) > tol
                {
                    return Some(false);
                }
            }
        }
    }
    Some(true)
}

/// The outward ruled surface between two contact rails, with the ruling parameter of each side.
pub(super) fn ruled_bevel<C, S>(
    edge: &C,
    surfaces: [&S; 2],
    [c0, c1]: [BSplineCurve<Point3>; 2],
) -> Option<(BSplineSurface<Point3>, (f64, f64))>
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
{
    let (a, b) = c0.range_tuple();
    let (start, end) = edge.range_tuple();
    let p = edge.subs(((a + b) / 2.).clamp(start, end));
    let normal = |surface: &S| {
        let (u, v) = surface.search_parameter(p, None, 100)?;
        Some(surface.normal(u, v))
    };
    let outward = normal(surfaces[0])? + normal(surfaces[1])?;
    let surface = BSplineSurface::homotopy(c0.clone(), c1.clone());
    let ((u0, u1), (v0, v1)) = surface.range_tuple();
    if surface.normal((u0 + u1) / 2., (v0 + v1) / 2.).dot(outward) < 0.0 {
        Some((BSplineSurface::homotopy(c1, c0), (1.0, 0.0)))
    } else {
        Some((surface, (0.0, 1.0)))
    }
}

fn constrain_contact<C, S>(
    source: &PCurve<BSplineCurve<Point2>, S>,
    edge: &Edge<Point3, C>,
    tol: f64,
) -> Option<C>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
{
    let old = edge.oriented_curve();
    let (a, b) = old.range_tuple();
    if old.subs(a).near(&edge.front().point()) && old.subs(b).near(&edge.back().point()) {
        return Some(old);
    }
    // Inversion followed by trimming can shift the parameter interval.
    let original_curve: C = source.to_same_geometry();
    let a = original_curve.search_nearest_parameter(old.subs(a), None, 100)?;
    let b = original_curve.search_nearest_parameter(old.subs(b), None, 100)?;
    if !a.is_finite() || !b.is_finite() || a >= b {
        return None;
    }
    let (mut curve, surface) = source.clone().decompose();
    curve = curve.cut(a);
    curve.cut(b);
    let original = PCurve::new(curve.clone(), surface.clone());
    let endpoints = [(a, edge.front().point()), (b, edge.back().point())];
    let mut shifts = Vec::new();
    for (t, p) in endpoints {
        if original.subs(t).distance(p) > tol {
            return None;
        }
        let hint = curve.subs(t);
        let (mut u, mut v) = surface.search_parameter(p, Some((hint.x, hint.y)), 100)?;
        if let Some(period) = surface.u_period() {
            u += ((hint.x - u) / period).round() * period;
        }
        if let Some(period) = surface.v_period() {
            v += ((hint.y - v) / period).round() * period;
        }
        shifts.push(Point2::new(u, v) - hint);
    }
    // Constrain the endpoint and its tangent on the original support, within caller tolerance.
    let count = curve.control_points().len();
    for (i, p) in curve.control_points_mut().enumerate() {
        if i < 2 {
            *p += shifts[0];
        }
        if i + 2 >= count {
            *p += shifts[1];
        }
    }
    let corrected = PCurve::new(curve, surface);
    if (0..=32).any(|i| {
        let t = a + (b - a) * i as f64 / 32.;
        corrected.subs(t).distance(original.subs(t)) > tol
            || corrected.der(t).dot(original.der(t)) <= 0.
    }) {
        return None;
    }
    Some(corrected.to_same_geometry())
}

fn fit_trimmed_contacts<C: ParametricCurve3D + BoundedCurve>(
    curves: &[C; 2],
    tol: f64,
) -> Option<[BSplineCurve<Point3>; 2]> {
    let ranges = curves.each_ref().map(|c| c.range_tuple());
    let point = |side: usize, t: f64| {
        let (a, b) = ranges[side];
        curves[side].subs(a + (b - a) * t)
    };
    let uniform = |count: usize| {
        (0..count)
            .map(|i| i as f64 / (count - 1) as f64)
            .collect::<Vec<_>>()
    };
    let mut params = uniform(5);
    let mut local = false;
    let mut refinements = 0;
    loop {
        let fit = |side| interpolate(3, &params, params.iter().map(|&t| point(side, t)));
        let fit = [fit(0)?, fit(1)?];
        let good = |w: &[f64]| {
            (0..=4).all(|i| {
                let t = w[0] + (w[1] - w[0]) * i as f64 / 4.;
                (0..2).all(|side| {
                    point(side, t).distance(fit[side].subs(t)) <= tol.min(TOLERANCE * 0.1)
                })
            })
        };
        if params.windows(2).all(good) {
            return Some(fit);
        }
        if !local {
            let count = 2 * params.len() - 1;
            if count <= 257 {
                params = uniform(count);
            } else {
                // Endpoint constraints may need local refinement within the same sample budget.
                local = true;
                params = uniform(5);
            }
        } else {
            let bad: Vec<_> = params
                .windows(2)
                .filter(|w| !good(w))
                .map(|w| w[0] + (w[1] - w[0]) / 2.)
                .collect();
            if refinements == 16 || params.len() + bad.len() > 257 {
                return None;
            }
            refinements += 1;
            params.extend(bad);
            params.sort_by(f64::total_cmp);
        }
    }
}

fn ruling_edge<C, S>(
    (v0, uv0): (&Vertex<Point3>, Point2),
    (v1, uv1): (&Vertex<Point3>, Point2),
    surface: S,
) -> Edge<Point3, C>
where
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
{
    let bsp = BSplineCurve::new(KnotVec::bezier_knot(1), vec![uv0, uv1]);
    Edge::new(v0, v1, PCurve::new(bsp, surface).to_same_geometry())
}

/// What remains of the free boundary edges, side 0 first, if the chain ends there with `edge`.
fn free_end<C, S>(
    shell: &Shell<Point3, C, S>,
    edge: &Edge<Point3, C>,
    vertex: &Vertex<Point3>,
    cuts: &along_wire::Cuts<C>,
) -> Option<[Edge<Point3, C>; 2]>
where
    C: Clone,
    S: Clone,
{
    let mut sides = [None, None];
    for (i, face) in shell.iter().enumerate() {
        for found in face.edge_iter().filter(|e| e.id() == edge.id()) {
            let side = usize::from(found.front() != edge.front());
            let (before, after) = find_adjacent_edge(face, edge.id())?;
            let leaving = if found.front() == vertex {
                before
            } else {
                after
            };
            if sides[side].replace((i, leaving)).is_some() {
                return None;
            }
        }
    }
    let [Some((i0, e0)), Some((i1, e1))] = sides else {
        return None;
    };
    if !ends_on_boundary(shell, [i0, i1], vertex, [&e0, &e1]) {
        return None;
    }
    Some([cuts.piece(&e0)??, cuts.piece(&e1)??])
}

/// Creates a chamfer along the edge `chamfered_edge_id` shared by `face0` and `face1`.
///
/// The chamfer surface is the ruled surface between the contact curve on `face0`, at distance
/// `d0` from the edge, and the contact curve on `face1`, at distance `d1`. Distances are measured
/// along the surface tangent perpendicular to the edge and projected back onto the surface, which
/// is exact for planar faces.
///
/// The returned faces have the same layout as [`simple_fillet`].
pub fn simple_chamfer<C, S>(
    face0: &Face<Point3, C, S>,
    face1: &Face<Point3, C, S>,
    chamfered_edge_id: EdgeID<C>,
    d0: f64,
    d1: f64,
    tol: f64,
) -> Option<SimpleFillet<C, S>>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    BSplineSurface<Point3>: ToSameGeometry<S>,
{
    let chamfered_edge = face0
        .edge_iter()
        .find(|edge| edge.id() == chamfered_edge_id)?;
    let surface0 = face0.oriented_surface();
    let surface1 = face1.oriented_surface();
    let edge_curve = chamfered_edge.oriented_curve();

    let (params, [pcurve0, pcurve1], [curve0, curve1]) = fit_contact_curves(
        &edge_curve,
        [&surface0, &surface1],
        (d0, d1),
        tol,
        ContactExtent::Bounded,
        DistanceMode::TangentProjection,
    )?;

    let (new_face0, chamfer_edge0, _) =
        cut_face_by_curve(face0, pcurve0.to_same_geometry(), chamfered_edge_id)?;
    let (new_face1, chamfer_edge1, _) = cut_face_by_curve(
        face1,
        pcurve1.to_same_geometry().inverse(),
        chamfered_edge_id,
    )?;

    // Orient the ruled surface outward: its normal must agree with the sum of the face normals.
    let outward = {
        let t = (params[0] + params[params.len() - 1]) / 2.0;
        let p = edge_curve.subs(t);
        let normal = |surface: &S| {
            let (u, v) = surface.search_parameter(p, None, 100)?;
            Some(surface.normal(u, v))
        };
        normal(&surface0)? + normal(&surface1)?
    };
    let mut chamfer_surface = BSplineSurface::homotopy(curve0.clone(), curve1.clone());
    let ((u0, u1), (v0, v1)) = chamfer_surface.range_tuple();
    let mid_normal = chamfer_surface.normal((u0 + u1) / 2.0, (v0 + v1) / 2.0);
    let (v_side0, v_side1) = if mid_normal.dot(outward) >= 0.0 {
        (v0, v1)
    } else {
        chamfer_surface = BSplineSurface::homotopy(curve1, curve0);
        (v1, v0)
    };
    let surface = chamfer_surface.to_same_geometry();
    let ((vertex0, vertex1), (vertex2, vertex3)) = (chamfer_edge0.ends(), chamfer_edge1.ends());
    let edge0 = ruling_edge(
        (vertex0, Point2::new(u0, v_side0)),
        (vertex3, Point2::new(u0, v_side1)),
        surface.clone(),
    );
    let edge1 = ruling_edge(
        (vertex2, Point2::new(u1, v_side1)),
        (vertex1, Point2::new(u1, v_side0)),
        surface.clone(),
    );
    let boundary = [
        chamfer_edge0.inverse(),
        edge0,
        chamfer_edge1.inverse(),
        edge1,
    ];
    let chamfer = Face::new(vec![boundary.into()], surface);

    Some(SimpleFillet {
        face0: new_face0,
        face1: new_face1,
        fillet: chamfer,
    })
}

/// Creates a chamfer and trims the faces at its two ends. See [`fillet_with_side`].
#[allow(clippy::too_many_arguments)]
pub fn chamfer_with_side<C, S>(
    face0: &Face<Point3, C, S>,
    face1: &Face<Point3, C, S>,
    chamfered_edge_id: EdgeID<C>,
    side0: Option<&Face<Point3, C, S>>,
    side1: Option<&Face<Point3, C, S>>,
    d0: f64,
    d1: f64,
    tol: f64,
) -> Option<FilletWithSide<C, S>>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
    BSplineSurface<Point3>: ToSameGeometry<S>,
{
    let simple = simple_chamfer(face0, face1, chamfered_edge_id, d0, d1, tol)?;
    attach_sides(face0, chamfered_edge_id, side0, side1, simple)
}

/// Chamfers a tangent-continuous wire, with distances on the faces oriented along
/// (`d0`) and against (`d1`) the wire. Each junction must have matching contact points;
/// seams between consecutive supporting faces must meet those points without extending the
/// contact curves. This includes the rim of a prism with filleted vertical edges.
///
/// Open ends may share a terminal face. When a terminal neighbor is consumed, its surviving
/// adjacent faces are trimmed together. Clipped contacts keep their support geometry, with
/// intersection curves closing the chamfer against terminal faces. The chamfer must fit
/// inside its supporting faces and avoid distant faces. Branching selections and non-tangent
/// corners are unsupported. Original faces retain their
/// order, followed by one ruled chamfer face per wire edge. Returns `None` on failed construction.
pub fn chamfer_along_wire<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    d0: f64,
    d1: f64,
    tol: f64,
) -> Option<Shell<Point3, C, S>>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    BSplineSurface<Point3>: ToSameGeometry<S>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
{
    try_chamfer_along_wire(shell, wire, d0, d1, tol).ok()
}

/// Tangent-chain chamfers with validation, contact and trimming diagnostics.
pub fn try_chamfer_along_wire<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    d0: f64,
    d1: f64,
    tol: f64,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    BSplineSurface<Point3>: ToSameGeometry<S>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
{
    try_chamfer_along_wire_with_trim(
        shell,
        wire,
        (d0, d1),
        tol,
        along_wire::trim_contact_edge,
        (ContactExtent::Bounded, |_, _| None, None),
        DistanceMode::TangentProjection,
    )
}

pub(super) struct ContactContinuation<C, S> {
    pub guide: C,
    pub supports: [S; 2],
    pub chart: QuadraticContactChart,
}

pub(super) struct QuadraticContactChart {
    pub origin: Point3,
    pub axes: [Vector3; 2],
    pub curvature: f64,
    pub cap_side: usize,
    pub remote_planes: Vec<(Point3, Vector3)>,
    pub terminal_directions: Vec<Vector3>,
    pub terminal_planes: Vec<(Point3, Vector3)>,
    pub interior_parameter: f64,
    pub cap_normal: Vector3,
}

impl QuadraticContactChart {
    fn accepts(&self, curves: [&BSplineCurve<Point3>; 2]) -> bool {
        let curves = [curves[1 - self.cap_side], curves[self.cap_side]];
        if curves.iter().any(|curve| {
            let point = curve.subs(self.interior_parameter);
            self.terminal_planes
                .iter()
                .any(|(origin, normal)| (point - origin).dot(*normal) >= -TOLERANCE)
        }) {
            return false;
        }
        let [wall, cap] = curves.map(|curve| curve.clone().bezier_decomposition());
        if wall.len() != cap.len() {
            return false;
        }
        let choose =
            |n: usize, k: usize| (0..k).fold(1., |v, i| v * (n - i) as f64 / (i + 1) as f64);
        let [x, y] = self.axes;
        for (wall, cap) in wall.iter().zip(&cap) {
            if wall.degree() != 3 || cap.degree() != 3 || wall.range_tuple() != cap.range_tuple() {
                return false;
            }
            let rows = [wall.control_points(), cap.control_points()];
            if rows.iter().flat_map(|row| row.iter()).any(|p| {
                (*p - self.origin).dot(self.cap_normal) > TOLERANCE * 0.1
                    || self
                        .remote_planes
                        .iter()
                        .any(|(origin, normal)| (*p - origin).dot(*normal) >= -TOLERANCE)
            }) {
                return false;
            }
            let across: Vec<_> = (0..4).map(|i| rows[1][i] - rows[0][i]).collect();
            if across.iter().any(|v| v.dot(y) <= TOLERANCE2) {
                return false;
            }
            for row in rows {
                let along: Vec<_> = row.windows(2).map(|p| p[1] - p[0]).collect();
                if along.iter().any(|v| {
                    v.dot(x) <= TOLERANCE2
                        || self
                            .terminal_directions
                            .iter()
                            .any(|n| v.dot(*n) <= TOLERANCE2)
                }) {
                    return false;
                }
                // Bernstein products bound the projected Jacobian over the entire span
                // and both ruling endpoints. Positive diagonal minors give global
                // injectivity of this chart on its parameter rectangle.
                for k in 0..=5_usize {
                    let determinant = (k.saturating_sub(3)..=k.min(2))
                        .map(|i| {
                            let j = k - i;
                            along[i].cross(across[j]).dot(x.cross(y)) * choose(2, i) * choose(3, j)
                                / choose(5, k)
                        })
                        .sum::<f64>();
                    if !determinant.is_finite() || determinant <= TOLERANCE2 {
                        return false;
                    }
                }
            }
            // Bound y-k*x²/2 for the fitted ruled patch, allowing only the unchanged
            // contact fitter's geometric error budget at the original wall.
            for v in 0..=2_usize {
                for k in 0..=6_usize {
                    let mut margin = 0.;
                    for side in v.saturating_sub(1)..=v.min(1) {
                        for i in k.saturating_sub(3)..=k.min(3) {
                            let j = k - i;
                            let p = rows[side][i] - self.origin;
                            let q = rows[v - side][j] - self.origin;
                            margin += (0.5 * (p.dot(y) + q.dot(y))
                                - 0.5 * self.curvature * p.dot(x) * q.dot(x))
                                * choose(3, i)
                                * choose(3, j)
                                / choose(6, k)
                                / choose(2, v);
                        }
                    }
                    if !margin.is_finite() || margin < -TOLERANCE * 0.1 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

pub(super) fn try_chamfer_along_wire_with_trim<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    (d0, d1): (f64, f64),
    tol: f64,
    trim: impl Fn(&mut C, &Edge<Point3, C>, bool) -> Option<along_wire::TrimmedContact<C>>,
    (extent, intersect_exit, continuation): (
        ContactExtent<'_>,
        impl Fn(&C, &S) -> Option<Option<Point3>>,
        Option<&ContactContinuation<C, S>>,
    ),
    mode: DistanceMode,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S> + ParameterDivision1D<Point = Point3>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    BSplineSurface<Point3>: ToSameGeometry<S>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
{
    let continue_contacts = matches!(extent, ContactExtent::Cap);
    let operation = "chamfer_along_wire";
    validate_tolerance(tol, operation)?;
    let failed = || Diagnostic::new(Code::BlendConstructionFailed, operation, "construct_blend");
    for (name, value) in [("d0", d0), ("d1", d1)] {
        if !value.is_finite() || value <= 0.0 {
            return Err(
                Diagnostic::new(Code::InvalidParameter, operation, "validate_input")
                    .parameter(name, value),
            );
        }
    }
    if wire.is_empty() {
        return Err(Diagnostic::new(
            Code::EmptySelection,
            operation,
            "validate_input",
        ));
    }
    if !wire.is_continuous() || !wire.is_simple() {
        return Err(Diagnostic::new(
            Code::UnsupportedTopology,
            operation,
            "validate_wire",
        ));
    }
    let closed = wire.is_cyclic();
    // The sections of a chain already join its edges.
    if !matches!(extent, ContactExtent::Chain(..))
        && !along_wire::is_tangent_continuous(wire, closed)
    {
        let mut error = Diagnostic::new(Code::UnsupportedGeometry, operation, "validate_wire");
        error.message = "The selected wire is not tangent continuous.".into();
        return Err(error);
    }
    let mut contacts = Vec::new();
    let mut support_contacts = Vec::new();
    let mut cap_sides = Vec::new();
    let mut surfaces = Vec::new();
    let mut sides = Vec::new();
    for (index, edge) in wire.iter().enumerate() {
        let mut adjacent = [None, None];
        let mut cap_side = None;
        for face in shell {
            if let Some(found) = face.edge_iter().find(|e| e.id() == edge.id()) {
                let side = usize::from(found.front() != edge.front());
                if continue_contacts
                    && wire
                        .iter()
                        .all(|e| face.edge_iter().any(|q| q.id() == e.id()))
                {
                    cap_side = Some(side);
                }
                if adjacent[side].replace(face.oriented_surface()).is_some() {
                    return Err(Diagnostic::new(
                        Code::UnsupportedTopology,
                        operation,
                        "validate_wire",
                    )
                    .selection(index));
                }
            }
        }
        let [Some(mut s0), Some(mut s1)] = adjacent else {
            return Err(
                Diagnostic::new(Code::UnsupportedTopology, operation, "validate_wire")
                    .selection(index),
            );
        };
        let mut curve = edge.oriented_curve();
        if let Some(prepared) = continuation {
            curve = prepared.guide.clone();
            [s0, s1] = prepared.supports.clone();
        }
        let extent = match extent {
            ContactExtent::Chain(guide, _) => ContactExtent::Chain(guide, index),
            _ => extent,
        };
        let (a, b) = curve.range_tuple();
        let (params, pcurves, [c0, c1]) =
            fit_contact_curves(&curve, [&s0, &s1], (d0, d1), tol, extent, mode)
                .ok_or_else(|| failed().stage("find_contact").selection(index))?;
        if continuation.is_some_and(|prepared| !prepared.chart.accepts([&c0, &c1])) {
            return Err(failed().stage("validate_continuation").selection(index));
        }
        let mut contact: [C; 2] = pcurves.each_ref().map(|curve| curve.to_same_geometry());
        let rails = [c0, c1];
        if !contacts_match(
            &curve,
            [&s0, &s1],
            (d0, d1),
            tol,
            extent,
            mode,
            (&params, &contact, &rails),
        )
        .ok_or_else(failed)?
        {
            return Err(failed().stage("validate_contact").selection(index));
        }
        if continue_contacts {
            let side = cap_side.ok_or_else(failed)?;
            // Preserve shared seam stations, but let open ends reach their terminal boundary.
            if closed || index > 0 {
                contact[side] = contact[side].cut(a);
            }
            if closed || index + 1 < wire.len() {
                contact[side].cut(b);
            }
        }
        if continue_contacts {
            support_contacts.push(pcurves);
            cap_sides.push(cap_side.ok_or_else(failed)?);
        }
        contacts.push(contact);
        let (surface, side) = ruled_bevel(&curve, [&s0, &s1], rails).ok_or_else(failed)?;
        sides.push(side);
        surfaces.push(surface);
    }
    if continue_contacts && matches!(mode, DistanceMode::NormalSectionAngle { .. }) {
        // Continuation requires a shared planar cap, so the midpoint stays on that support.
        let n = wire.len();
        let mut ends: Vec<_> = contacts
            .iter()
            .zip(&cap_sides)
            .map(|(pair, &side)| {
                let curve = &pair[side];
                let (a, b) = curve.range_tuple();
                [curve.subs(a), curve.subs(b)]
            })
            .collect();
        for k in 0..if closed { n } else { n - 1 } {
            let j = (k + 1) % n;
            if ends[k][1].distance(ends[j][0]) > tol {
                return Err(failed().stage("join_contacts").selection(k));
            }
            let point = ends[k][1].midpoint(ends[j][0]);
            ends[k][1] = point;
            ends[j][0] = point;
        }
        for k in 0..n {
            let side = cap_sides[k];
            let edge = Edge::new(
                &Vertex::new(ends[k][0]),
                &Vertex::new(ends[k][1]),
                contacts[k][side].clone(),
            );
            contacts[k][side] = constrain_contact(&support_contacts[k][side], &edge, tol)
                .ok_or_else(|| failed().stage("join_contacts").selection(k))?;
        }
    }
    let mut trimmed = along_wire::trim_closed_chain(shell, wire, &contacts, trim)
        .ok_or_else(|| failed().stage("trim_faces"))?;
    if continue_contacts {
        for k in 0..wire.len() {
            for (source, edge) in support_contacts[k].iter().zip(&trimmed.contacts[k]) {
                let curve = constrain_contact(source, edge, tol)
                    .ok_or_else(|| failed().stage("constrain_contact").selection(k))?;
                edge.set_curve(if edge.orientation() {
                    curve
                } else {
                    curve.inverse()
                });
            }
            contacts[k] = std::array::from_fn(|side| trimmed.contacts[k][side].oriented_curve());
            let [c0, c1] = fit_trimmed_contacts(&contacts[k], tol)
                .ok_or_else(|| failed().stage("fit_trimmed_contacts"))?;
            surfaces[k] = if sides[k].0 == 0. {
                BSplineSurface::homotopy(c0, c1)
            } else {
                BSplineSurface::homotopy(c1, c0)
            };
        }
    }
    if !continue_contacts {
        for (contact, edges) in contacts.iter_mut().zip(&trimmed.contacts) {
            *contact = edges.each_ref().map(Edge::oriented_curve);
        }
    }
    let n = wire.len();
    let nv = if closed { n } else { n + 1 };
    let cross_parameters = |k: usize, j: usize, at_end: bool| -> Option<[f64; 2]> {
        let (a, b) = surfaces[k].range_tuple().0;
        let hint = if at_end { b } else { a };
        let mut parameters = [hint; 2];
        for (side, parameter) in parameters.iter_mut().enumerate() {
            let column = if side == 0 { sides[k].0 } else { sides[k].1 };
            let point = trimmed.vertices[j][side].point();
            if !surfaces[k].subs(hint, column).near(&point) {
                let curve = surfaces[k].row_curve(column as usize);
                *parameter = curve
                    .search_nearest_parameter(point, Some(hint), 100)?
                    .clamp(a, b);
                if !curve.subs(*parameter).near(&point) {
                    return None;
                }
            }
        }
        Some(parameters)
    };
    let mut terminal_cross = None;
    let mut cross = Vec::new();
    for k in 0..n {
        for (side, curve) in contacts[k].iter().enumerate() {
            let (t0, t1) = curve.range_tuple();
            if !curve.subs(t0).near(&trimmed.vertices[k][side].point())
                || !curve
                    .subs(t1)
                    .near(&trimmed.vertices[(k + 1) % nv][side].point())
            {
                return Err(failed().stage("trim_faces").selection(k));
            }
        }
        let parameters =
            cross_parameters(k, k, false).ok_or_else(|| failed().stage("trim_faces"))?;
        cross.push(ruling_edge(
            (
                &trimmed.vertices[k][0],
                Point2::new(parameters[0], sides[k].0),
            ),
            (
                &trimmed.vertices[k][1],
                Point2::new(parameters[1], sides[k].1),
            ),
            surfaces[k].to_same_geometry(),
        ));
    }
    if !closed {
        let k = n - 1;
        let parameters =
            cross_parameters(k, n, true).ok_or_else(|| failed().stage("trim_faces"))?;
        cross.push(ruling_edge(
            (
                &trimmed.vertices[n][0],
                Point2::new(parameters[0], sides[k].0),
            ),
            (
                &trimmed.vertices[n][1],
                Point2::new(parameters[1], sides[k].1),
            ),
            surfaces[k].to_same_geometry(),
        ));
        if along_wire::has_consumed_edges(&trimmed) {
            terminal_cross = Some(
                along_wire::trim_consumed_chamfer_ends(
                    shell,
                    wire,
                    &mut trimmed,
                    &surfaces
                        .iter()
                        .map(ToSameGeometry::to_same_geometry)
                        .collect::<Vec<S>>(),
                    &intersect_exit,
                )
                .ok_or_else(|| failed().stage("trim_end_faces"))?,
            );
        } else {
            let mut ends: Vec<(usize, Vec<usize>)> = Vec::new();
            for j in [0, n] {
                let vertex = if j == 0 {
                    wire.front_vertex().unwrap()
                } else {
                    wire.back_vertex().unwrap()
                };
                let candidates: Vec<_> = shell
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| {
                        f.vertex_iter().any(|v| v.id() == vertex.id())
                            && !f.edge_iter().any(|e| wire.iter().any(|w| w.id() == e.id()))
                    })
                    .collect();
                let [(index, _)] = candidates.as_slice() else {
                    let k = if j == 0 { 0 } else { n - 1 };
                    let blend = surfaces[k].to_same_geometry();
                    let end = free_end(shell, &wire[k], vertex, &trimmed.cuts)
                        .and_then(|[e0, e1]| {
                            let uv = cross_parameters(k, j, j != 0)?;
                            let [v0, v1] = &trimmed.vertices[j];
                            let end0 = (v0, (uv[0], sides[k].0), &e0);
                            free_end_edge(&blend, [end0, (v1, (uv[1], sides[k].1), &e1)])
                        })
                        .ok_or_else(|| failed().stage("trim_end_faces"))?;
                    cross[j] = end;
                    continue;
                };
                let surface = shell[*index].oriented_surface();
                let guide = cross[j].curve();
                let (a, b) = guide.range_tuple();
                if (0..=16).any(|i| {
                    let point = guide.subs(a + (b - a) * i as f64 / 16.);
                    surface.search_parameter(point, None, 100).is_none()
                }) {
                    let k = if j == 0 { 0 } else { n - 1 };
                    let intersection =
                        IntersectionCurve::new(surface, surfaces[k].to_same_geometry(), guide);
                    for i in 0..=32 {
                        let t = a + (b - a) * i as f64 / 32.;
                        let (point, uv0, uv1) = intersection
                            .search_triple(t, 100)
                            .ok_or_else(|| failed().stage("trim_end_faces"))?;
                        let normal0 = intersection.surface0().normal(uv0.x, uv0.y);
                        let normal1 = intersection.surface1().normal(uv1.x, uv1.y);
                        let transverse = normal0.cross(normal1).magnitude2();
                        if !transverse.is_finite()
                            || transverse <= TOLERANCE2
                            || (i == 0 && !point.near(&cross[j].front().point()))
                            || (i == 32 && !point.near(&cross[j].back().point()))
                        {
                            return Err(failed().stage("trim_end_faces"));
                        }
                    }
                    cross[j].set_curve(intersection.to_same_geometry());
                }
                if let Some((_, junctions)) = ends.iter_mut().find(|(i, _)| i == index) {
                    junctions.push(j);
                } else {
                    ends.push((*index, vec![j]));
                }
            }
            // Apply both end bridges together when they trim the same terminal face.
            for (index, junctions) in ends {
                let face = &shell[index];
                let mut used = vec![false; junctions.len()];
                let mut loops = Vec::new();
                for boundary in face.boundaries() {
                    let mut pieces = Vec::new();
                    for edge in boundary {
                        pieces.extend(trimmed.cuts.piece(&edge).unwrap_or(Some(edge)));
                    }
                    let mut boundary = Wire::new();
                    for i in 0..pieces.len() {
                        boundary.push_back(pieces[i].clone());
                        let (a, b) = (pieces[i].back(), pieces[(i + 1) % pieces.len()].front());
                        if a != b {
                            let (bridge, edge) = junctions
                                .iter()
                                .enumerate()
                                .find_map(|(i, &j)| {
                                    if used[i] {
                                        None
                                    } else if cross[j].front() == a && cross[j].back() == b {
                                        Some((i, cross[j].clone()))
                                    } else if cross[j].back() == a && cross[j].front() == b {
                                        Some((i, cross[j].inverse()))
                                    } else {
                                        None
                                    }
                                })
                                .ok_or_else(|| failed().stage("trim_end_faces"))?;
                            boundary.push_back(edge);
                            used[bridge] = true;
                        }
                    }
                    loops.push(boundary);
                }
                if used.iter().any(|used| !used) {
                    return Err(failed().stage("trim_end_faces"));
                }
                trimmed.faces[index] = Face::try_new(loops, face.oriented_surface())
                    .map_err(|_| failed().stage("trim_end_faces"))?;
            }
        }
    }
    let mut faces = trimmed.faces;
    for k in 0..n {
        let start = if k == 0 {
            terminal_cross.as_ref().map(|ends| ends[0].clone())
        } else {
            None
        }
        .unwrap_or_else(|| vec![cross[k].clone()]);
        let end = if k + 1 == n {
            terminal_cross.as_ref().map(|ends| ends[1].clone())
        } else {
            None
        }
        .unwrap_or_else(|| vec![cross[(k + 1) % nv].clone()]);
        let boundary: Vec<_> = std::iter::once(trimmed.contacts[k][0].inverse())
            .chain(start)
            .chain(std::iter::once(trimmed.contacts[k][1].clone()))
            .chain(end.iter().rev().map(Edge::inverse))
            .collect();
        faces.push(
            Face::try_new(vec![boundary.into()], surfaces[k].to_same_geometry()).map_err(|e| {
                Diagnostic::new(Code::InvalidOutputTopology, operation, "validate_output")
                    .selection(k)
                    .with_coded_source(e)
            })?,
        );
    }
    Ok(faces.into())
}

#[cfg(test)]
mod contact_interpolation_tests {
    use super::*;

    #[cfg(feature = "step-test")]
    fn check_curved_cap_contacts(step: &str, task: &str) {
        use crate::SplitClosedEdgesAndFaces;
        use std::collections::HashSet;
        use truck_modeling as model;
        use truck_stepio::r#in::Table;

        let table = Table::from_step(step).unwrap();
        assert_eq!(table.manifold_solid_brep.len(), 1);
        let entity = table.manifold_solid_brep.values().next().unwrap();
        let (mut compressed, skipped) = table.to_compressed_solid(entity).unwrap();
        assert!(skipped.is_empty());
        compressed.split_closed_edges_and_faces(1e-5);
        let compressed = compressed
            .try_mapped(
                |p| Some(*p),
                |c| model::Curve::try_from(c).ok(),
                |s| model::Surface::try_from(s).ok(),
            )
            .unwrap();
        let solid = model::Solid::extract(compressed).unwrap();
        assert!(solid.is_geometric_consistent());
        let before = serde_json::to_string(&solid.compress()).unwrap();
        let task: serde_json::Value = serde_json::from_str(task).unwrap();
        let points = task["selection"][0]["points"].as_array().unwrap();
        let point = |p: &serde_json::Value| {
            Point3::new(
                p[0].as_f64().unwrap(),
                p[1].as_f64().unwrap(),
                p[2].as_f64().unwrap(),
            )
        };
        let (a, b) = (point(&points[0]), point(points.last().unwrap()));
        let mut seen = HashSet::new();
        let selected: Vec<_> = solid
            .edge_iter()
            .filter(|e| seen.insert(e.id()))
            .filter_map(|e| {
                if e.front().point().near(&a) && e.back().point().near(&b) {
                    Some(e.clone())
                } else if e.front().point().near(&b) && e.back().point().near(&a) {
                    Some(e.inverse())
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(selected.len(), 1);
        for edge in [selected[0].clone(), selected[0].inverse()] {
            let mut supports = [None, None];
            for face in solid.face_iter() {
                if let Some(found) = face.edge_iter().find(|e| e.id() == edge.id()) {
                    let side = usize::from(found.front() != edge.front());
                    assert!(supports[side].replace(face.oriented_surface()).is_none());
                }
            }
            let [surface0, surface1] = supports.map(Option::unwrap);
            let curve = edge.oriented_curve();
            let range = curve.range_tuple();
            let budget = curve.parameter_division(range, 0.001).0.len().max(257);
            for distances in [(0.01, 0.01), (0.01, 0.006), (0.006, 0.01)] {
                let (params, contacts, fits) = fit_contact_curves(
                    &curve,
                    [&surface0, &surface1],
                    distances,
                    0.001,
                    ContactExtent::Bounded,
                    DistanceMode::TangentProjection,
                )
                .expect("localized contact error fits within the existing sample budget");
                assert!(params.len() <= budget);
                assert_eq!((params[0], *params.last().unwrap()), range);
                assert!(params.windows(2).all(|w| w[0] < w[1]));
                for i in 0..=4096 {
                    let t = range.0 + (range.1 - range.0) * i as f64 / 4096.;
                    for side in 0..2 {
                        let point = contacts[side].subs(t);
                        let u = fits[side]
                            .search_nearest_parameter(point, Some(t), 100)
                            .unwrap()
                            .clamp(range.0, range.1);
                        assert!(point.distance(fits[side].subs(u)) < TOLERANCE);
                        assert!(contacts[side].der(t).dot(curve.der(t)) > 0.);
                    }
                }
                assert_eq!(before, serde_json::to_string(&solid.compress()).unwrap());
            }
        }
    }

    #[cfg(feature = "step-test")]
    #[test]
    fn curved_cap_contacts_fit_within_the_existing_sample_budget() {
        check_curved_cap_contacts(
            include_str!("../../tests/fixtures/adaptive-chamfer-contacts/001.input.step"),
            include_str!("../../tests/fixtures/adaptive-chamfer-contacts/001.input.json"),
        );
    }

    #[cfg(feature = "step-test")]
    #[test]
    fn previously_trimmed_cap_contacts_fit_within_the_existing_sample_budget() {
        check_curved_cap_contacts(
            include_str!("../../tests/fixtures/adaptive-chamfer-contacts/003.input.step"),
            include_str!("../../tests/fixtures/adaptive-chamfer-contacts/003.input.json"),
        );
    }

    #[test]
    fn dense_affine_contact_samples_preserve_points_and_derivatives() {
        for (a, b) in [(0., 1.), (2., 5.)] {
            for count in [4, 17, 129, 257] {
                let params: Vec<_> = (0..count)
                    .map(|i| a + (b - a) * i as f64 / (count - 1) as f64)
                    .collect();
                let point = |t: f64| Point3::new(1. + 2. * t, -3. + 0.5 * t, 5. - 4. * t);
                let curve = interpolate(3, &params, params.iter().map(|&t| point(t))).unwrap();
                assert_eq!(curve.range_tuple(), (a, b));
                for i in 0..=1024 {
                    let t = a + (b - a) * i as f64 / 1024.;
                    assert!(
                        curve.subs(t).distance(point(t)) < 1e-9,
                        "{count} samples, t={t}"
                    );
                    assert!(curve.der(t).distance(Vector3::new(2., 0.5, -4.)) < 1e-7);
                    assert!(curve.der2(t).magnitude() < 1e-6);
                }
            }
        }
    }
}

#[cfg(test)]
mod continuation_certificate_tests {
    use super::*;

    fn chart() -> QuadraticContactChart {
        QuadraticContactChart {
            origin: Point3::new(0., 0., 0.),
            axes: [Vector3::unit_x(), Vector3::unit_y()],
            curvature: 0.2,
            cap_side: 1,
            remote_planes: vec![],
            terminal_directions: vec![],
            terminal_planes: vec![],
            interior_parameter: 0.5,
            cap_normal: Vector3::unit_z(),
        }
    }

    fn curve(y: f64, slope: f64, shift: f64, z: f64) -> BSplineCurve<Point3> {
        BSplineCurve::new(
            KnotVec::bezier_knot(3),
            (0..4)
                .map(|i| {
                    let t = i as f64 / 3.;
                    Point3::new(t + shift, y + slope * t, z)
                })
                .collect(),
        )
    }

    #[test]
    fn continuation_certificate_material_bounds() {
        let mut chart = chart();
        let wall = curve(1., 0., 0., -1.);
        let cap = curve(2., 0., 0., 0.);
        assert!(chart.accepts([&wall, &cap]));
        chart.curvature = 3.;
        assert!(!chart.accepts([&wall, &cap]));
        chart.curvature = 0.2;
        let above_cap = curve(2., 0., 0., TOLERANCE);
        assert!(!chart.accepts([&wall, &above_cap]));
    }

    #[test]
    fn continuation_certificate_jacobian() {
        let chart = chart();
        let wall = curve(2., 2., 0., -1.);
        let cap = curve(3., 2., 0., 0.);
        assert!(chart.accepts([&wall, &cap]));
        // Both diagonal derivatives stay positive; the cross term folds the chart.
        let folded = curve(3., 2., 1., 0.);
        assert!(!chart.accepts([&wall, &folded]));
    }

    #[test]
    fn continuation_certificate_terminal_and_remote_exclusion() {
        let wall = curve(1., 0., 0., -1.);
        let cap = curve(2., 0., 0., 0.);
        let mut chart = chart();
        chart.terminal_directions.push(Vector3::unit_x());
        chart
            .terminal_planes
            .push((Point3::new(2., 0., 0.), Vector3::unit_x()));
        chart
            .remote_planes
            .push((Point3::new(0., 3., 0.), Vector3::unit_y()));
        assert!(chart.accepts([&wall, &cap]));
        chart.terminal_directions[0] = -Vector3::unit_x();
        assert!(!chart.accepts([&wall, &cap]));
        chart.terminal_directions[0] = Vector3::unit_x();
        chart.terminal_planes[0].0.x = 0.25;
        assert!(!chart.accepts([&wall, &cap]));
        chart.terminal_planes[0].0.x = 2.;
        chart.remote_planes[0].0.y = 1.5;
        assert!(!chart.accepts([&wall, &cap]));
    }
}
