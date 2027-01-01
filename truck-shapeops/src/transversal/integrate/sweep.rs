use super::*;
use rustc_hash::FxHashSet as HashSet;
use truck_modeling::{
    builder, Curve, Face as MFace, Shell as MShell, Solid as MSolid, Surface, Wire,
};

fn error(corner: usize, stage: &'static str) -> Diagnostic {
    let mut diagnostic =
        Diagnostic::new(Code::IntersectionFailed, "sweep", stage).selection(corner);
    diagnostic.message = format!("sweep corner {corner}: cannot construct a valid miter ({stage})");
    diagnostic
}

// Select the intersection branch nearest the tangent bisector, then flood each
// divided run from its extension cap without crossing that seam, discarding that arm.
fn trim_sweep_corner(
    shells: [&MShell; 2],
    discard_caps: [truck_modeling::FaceID; 2],
    origin: Point3,
    incoming: Vector3,
    outgoing: Vector3,
    tol: f64,
) -> Result<
    (
        [MShell; 2],
        HashMap<truck_modeling::FaceID, truck_modeling::FaceID>,
    ),
    Diagnostic,
> {
    let bisector = (incoming + outgoing).normalize();
    let other = (incoming - outgoing).normalize();
    let [poly0, poly1] = shells.map(|s| try_triangulation(s, tol));
    let (poly0, poly1) = (poly0?, poly1?);
    let DividedBoundaries {
        classes,
        sources,
        original,
    } = divide_boundaries(shells, [&poly0, &poly1], tol, true)?;
    let parts: Vec<_> = classes
        .iter()
        .map(|c| {
            c.trimmed_shells()
                .into_iter()
                .flatten()
                .collect::<AltCurveShell<Curve, Surface>>()
        })
        .collect();
    let common: HashSet<_> = parts[0].edge_iter().map(|e| e.id()).collect();
    let barriers: HashSet<_> = parts[1]
        .edge_iter()
        .filter(|e| common.contains(&e.id()))
        .filter(|e| {
            let c = e.curve();
            let (a, b) = c.range_tuple();
            let score: f64 = [0.2, 0.5, 0.8]
                .into_iter()
                .map(|t| {
                    let p = c.subs(a + (b - a) * t) - origin;
                    p.dot(bisector).abs() - p.dot(other).abs()
                })
                .sum();
            score < 0.
        })
        .map(|e| e.id())
        .collect();
    if barriers.is_empty() {
        return Err(error(0, "find_corner_seam"));
    }
    let selected: Vec<_> = parts
        .iter()
        .zip(discard_caps)
        .map(|(part, cap)| {
            let mut discard: HashSet<_> = part
                .iter()
                .filter(|f| sources[&f.id()] == cap)
                .map(|f| f.id())
                .collect();
            if discard.is_empty() {
                return Err(error(0, "find_extension_cap"));
            }
            loop {
                let edges: HashSet<_> = part
                    .iter()
                    .filter(|f| discard.contains(&f.id()))
                    .flat_map(|f| f.edge_iter())
                    .filter(|e| !barriers.contains(&e.id()))
                    .map(|e| e.id())
                    .collect();
                let n = discard.len();
                for f in part.iter() {
                    if f.edge_iter()
                        .any(|e| !barriers.contains(&e.id()) && edges.contains(&e.id()))
                    {
                        discard.insert(f.id());
                    }
                }
                if discard.len() == n {
                    break;
                }
            }
            Ok(part
                .iter()
                .filter(|f| !discard.contains(&f.id()))
                .cloned()
                .collect::<AltCurveShell<Curve, Surface>>())
        })
        .collect::<Result<_, _>>()?;
    let joined: AltCurveShell<Curve, Surface> = selected.iter().flatten().cloned().collect();
    let converted = convert_shell(&joined, original, &sources, tol)?;
    let ancestry = joined
        .iter()
        .zip(&converted)
        .map(|(a, b)| (b.id(), sources[&a.id()]))
        .collect();
    let a = converted.iter().take(selected[0].len()).cloned().collect();
    let b = converted.iter().skip(selected[0].len()).cloned().collect();
    Ok(([a, b], ancestry))
}

/// The generating inputs of a sweep face. Indices use the input path and flattened profile loops.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SweepFace {
    /// The initial profile cap.
    Start,
    /// The final profile cap.
    End,
    /// A side on a path segment, including its corner extension.
    Side {
        /// Index in the flattened input profile boundaries.
        profile: usize,
        /// Index in the input path.
        path: usize,
    },
}

/// A sweep solid with one generating input per face, in solid face order.
#[derive(Clone, Debug)]
pub struct SweepResult {
    /// The trimmed, closed solid.
    pub solid: truck_modeling::Solid,
    /// Stable generating inputs, including split faces.
    pub faces: Vec<SweepFace>,
}

fn model_error(e: truck_modeling::errors::Error, corner: usize) -> Diagnostic {
    let corner = match e {
        truck_modeling::errors::Error::PathTooTight(k)
        | truck_modeling::errors::Error::PathNotSmooth(k) => corner + k,
        _ => corner,
    };
    error(corner, "sweep_run").with_coded_source(e)
}

fn tangent(edge: &truck_modeling::Edge, end: bool) -> Vector3 {
    let c = edge.oriented_curve();
    let (a, b) = c.range_tuple();
    c.der(if end { b } else { a }).normalize()
}

fn corner(path: &Wire, k: usize) -> bool {
    let a = tangent(&path[(k + path.len() - 1) % path.len()], true);
    let b = tangent(&path[k % path.len()], false);
    !a.cross(b).so_small() || a.dot(b) <= 0.
}

fn turn(profile: &MFace, p: Point3, a: Vector3, b: Vector3) -> MFace {
    let cross = a.cross(b);
    if cross.so_small() {
        return profile.clone();
    }
    builder::rotated(
        profile,
        p,
        cross.normalize(),
        Rad(a.dot(b).clamp(-1., 1.).acos()),
    )
}

fn cap(solid: &MSolid) -> MFace { solid.face_iter().last().unwrap().clone() }

// Exact polynomial continuation of the end Bezier span, in homogeneous coordinates.
fn continuation(curve: &Curve, end: bool, length: f64) -> Option<Curve> {
    let nurbs = curve.try_lift_up()?;
    let spans = nurbs.bezier_decomposition();
    let span = if end { spans.last()? } else { spans.first()? };
    let (a, b) = span.range_tuple();
    let speed = curve
        .der(if end {
            curve.range_tuple().1
        } else {
            curve.range_tuple().0
        })
        .magnitude();
    let d = length / (speed * (b - a));
    let (from, to) = if end { (1., 1. + d) } else { (-d, 0.) };
    let n = span.degree();
    let controls: Vec<_> = (0..=n)
        .map(|i| {
            let mut p = span.control_points().to_vec();
            for j in 0..n {
                let t = if j < n - i { from } else { to };
                for k in 0..n - j {
                    p[k] = p[k] * (1. - t) + p[k + 1] * t;
                }
            }
            p[0]
        })
        .collect();
    if controls.iter().any(|p| p.w <= 0.) {
        return None;
    }
    let mut knots = KnotVec::bezier_knot(n);
    let (a, b) = curve.range_tuple();
    knots.transform(length / speed, if end { b } else { a - length / speed });
    Some(NurbsCurve::new(BSplineCurve::new(knots, controls)).into())
}

fn extension(edge: &truck_modeling::Edge, end: bool, length: f64) -> Option<truck_modeling::Edge> {
    let curve = edge.oriented_curve();
    let (a, b) = curve.range_tuple();
    let point = curve.subs(if end { b } else { a });
    let c = match &curve {
        Curve::Line(_) => {
            let d = tangent(edge, end) * length;
            Curve::Line(Line(
                if end { point } else { point - d },
                if end { point + d } else { point },
            ))
        }
        Curve::Conic(c) => {
            if let Some((origin, radius, _)) = truck_modeling::geometry::round_circle(c) {
                let axis = (point - origin)
                    .cross(curve.der(if end { b } else { a }))
                    .normalize();
                let angle = length / radius;
                if angle >= std::f64::consts::PI {
                    return None;
                }
                let rotate = |angle| {
                    builder::rotated(&builder::vertex(point), origin, axis, Rad(angle)).point()
                };
                let v = builder::vertex(if end { rotate(angle) } else { rotate(-angle) });
                return Some(if end {
                    builder::circle_arc(edge.back(), &v, rotate(angle / 2.))
                } else {
                    builder::circle_arc(&v, edge.front(), rotate(-angle / 2.))
                });
            }
            continuation(&curve, end, length)?
        }
        _ => continuation(&curve, end, length)?,
    };
    let v = builder::vertex(c.subs(if end {
        c.range_tuple().1
    } else {
        c.range_tuple().0
    }));
    Some(if end {
        truck_modeling::Edge::new(edge.back(), &v, c)
    } else {
        truck_modeling::Edge::new(&v, edge.front(), c)
    })
}

fn add_extension(
    wire: &mut Wire,
    ext: truck_modeling::Edge,
    end: bool,
    merge: bool,
) -> Option<bool> {
    if !merge {
        if end {
            wire.push_back(ext)
        } else {
            wire.push_front(ext)
        };
        return Some(true);
    }
    let edge = if end {
        wire.pop_back()?
    } else {
        wire.pop_front()?
    };
    let (a, b) = if end { (edge, ext) } else { (ext, edge) };
    let ca = a.oriented_curve();
    let cb = b.oriented_curve();
    let joined = match (&ca, &cb) {
        (Curve::Line(_), Curve::Line(_)) => builder::line(a.front(), b.back()),
        (Curve::Conic(conic), Curve::Conic(_)) => {
            let (origin, radius, _) = truck_modeling::geometry::round_circle(conic)?;
            let (x, y) = ca.range_tuple();
            let (u, v) = cb.range_tuple();
            let angle =
                ((y - x) * ca.der(x).magnitude() + (v - u) * cb.der(u).magnitude()) / radius;
            if angle >= 2. * std::f64::consts::PI {
                return None;
            }
            let axis = (a.front().point() - origin).cross(ca.der(x)).normalize();
            let mid = builder::rotated(a.front(), origin, axis, Rad(angle / 2.)).point();
            builder::circle_arc(a.front(), b.back(), mid)
        }
        _ => {
            let curve = NurbsCurve::new(ca.try_lift_up()?.try_concat(&cb.try_lift_up()?).ok()?);
            truck_modeling::Edge::new(a.front(), b.back(), curve.into())
        }
    };
    if end {
        wire.push_back(joined)
    } else {
        wire.push_front(joined)
    };
    Some(false)
}

fn equal_sections(path: &Wire, k: usize) -> bool {
    let a = path[(k + path.len() - 1) % path.len()].oriented_curve();
    let b = path[k % path.len()].oriented_curve();
    match (&a, &b) {
        (Curve::Line(_), Curve::Line(_)) => true,
        (Curve::Conic(a), Curve::Conic(b)) => {
            let (Some((a, ra, _)), Some((b, rb, _))) = (
                truck_modeling::geometry::round_circle(a),
                truck_modeling::geometry::round_circle(b),
            ) else {
                return false;
            };
            let p = path[k % path.len()].front().point();
            let normal = (tangent(&path[(k + path.len() - 1) % path.len()], true)
                + tangent(&path[k % path.len()], false))
            .normalize();
            ra.near(&rb) && (a - normal * (2. * (a - p).dot(normal))).near(&b)
        }
        _ => false,
    }
}

fn planar_corner(
    shells: [&MShell; 2],
    origin: Point3,
    normal: Vector3,
    tol: f64,
    extent: f64,
) -> Result<
    (
        [MShell; 2],
        HashMap<truck_modeling::FaceID, truck_modeling::FaceID>,
    ),
    Diagnostic,
> {
    let helper = if normal.x.abs() < 0.9 {
        Vector3::unit_x()
    } else {
        Vector3::unit_y()
    };
    let u = normal.cross(helper).normalize();
    let plane = Plane::new(origin, origin + u, origin + normal.cross(u));
    let v = normal.cross(u);
    let points = [
        origin - u * extent - v * extent,
        origin + u * extent - v * extent,
        origin + u * extent + v * extent,
        origin - u * extent + v * extent,
    ]
    .map(builder::vertex);
    let wire: Wire = (0..4)
        .map(|i| builder::line(&points[i], &points[(i + 1) % 4]))
        .collect();
    let cutter: MShell = vec![MFace::new(vec![wire], plane.into())].into();
    let mut ancestry = HashMap::default();
    let mut sides = Vec::new();
    for (i, shell) in shells.into_iter().enumerate() {
        let partition = try_split_shell(shell, &cutter, tol)?;
        let components = if i == 0 {
            partition.negative
        } else {
            partition.positive
        };
        let faces = components
            .into_iter()
            .flatten()
            .filter(|f| match partition.ancestry[&f.id()] {
                FaceOrigin::Shell(old) => {
                    ancestry.insert(f.id(), old);
                    true
                }
                _ => false,
            })
            .collect();
        sides.push(faces);
    }
    Ok(([sides.remove(0), sides.remove(0)], ancestry))
}

fn refined(profile: &MFace, axis: Vector3) -> Option<(MFace, Vec<usize>)> {
    let mut index = 0;
    let mut origins = Vec::new();
    let boundaries: Vec<Wire> = profile
        .boundaries()
        .iter()
        .map(|w| {
            let edges = w
                .iter()
                .map(|e| {
                    let mut curve = e.oriented_curve();
                    let slope = |t| curve.try_subs(t).map(|_| curve.der(t).dot(axis));
                    let (a, b) = curve.range_tuple();
                    let mut cuts = Vec::new();
                    for i in 0..64 {
                        let (mut l, mut r) = (
                            a + (b - a) * i as f64 / 64.,
                            a + (b - a) * (i + 1) as f64 / 64.,
                        );
                        let d = slope(l)?;
                        if d * slope(r)? < 0. {
                            for _ in 0..40 {
                                let m = (l + r) / 2.;
                                if d * slope(m)? > 0. {
                                    l = m;
                                } else {
                                    r = m;
                                }
                            }
                            let t = (l + r) / 2.;
                            if t - a > TOLERANCE && b - t > TOLERANCE {
                                cuts.push(t);
                            }
                        }
                    }
                    let mut front = e.front().clone();
                    let mut pieces = Vec::new();
                    for t in cuts {
                        let tail = curve.cut(t);
                        let v = builder::vertex(tail.try_subs(tail.range_tuple().0)?);
                        pieces.push(truck_modeling::Edge::new(&front, &v, curve));
                        curve = tail;
                        front = v;
                    }
                    pieces.push(truck_modeling::Edge::new(&front, e.back(), curve));
                    origins.extend(vec![index; pieces.len()]);
                    index += 1;
                    Some(pieces)
                })
                .collect::<Option<Vec<_>>>()?;
            Some(edges.into_iter().flatten().collect())
        })
        .collect::<Option<_>>()?;
    Some((
        MFace::try_new(boundaries, profile.oriented_surface()).ok()?,
        origins,
    ))
}

/// Sweeps smooth runs unchanged and trims extended runs at non-tangent corners.
/// Line-only paths use the exact bisector construction in `truck-modeling`.
/// Curved corners retain their swept surfaces and share a generally nonplanar intersection.
/// Extensions that fold, intersections that do not separate the runs, and invalid trims
/// return a diagnostic whose selection index is the input corner vertex.
pub fn try_sweep_along_wire(
    profile: &MFace,
    path: &Wire,
    tol: f64,
) -> Result<SweepResult, Diagnostic> {
    truck_base::diagnostics::validate_tolerance(tol, "sweep")?;
    if path.is_empty() {
        return Err(error(0, "empty_path"));
    }
    let closed = path.is_closed();
    let n = path.len();
    let joints = if closed { n } else { n - 1 };
    for k in 1..=joints {
        let k = k % n;
        let a = tangent(&path[(k + n - 1) % n], true);
        let b = tangent(&path[k], false);
        if path[(k + n - 1) % n].back() != path[k].front() || a.dot(b) <= -1. + TOLERANCE {
            return Err(error(k, "gap_or_reversal"));
        }
    }
    let all_lines = path.iter().all(|e| matches!(e.curve(), Curve::Line(_)));
    let sharp: Vec<_> = (1..=joints)
        .map(|k| k % n)
        .filter(|&k| corner(path, k))
        .collect();
    if all_lines || sharp.is_empty() {
        let solid = builder::sweep_along_wire(profile, path, tol).map_err(|e| model_error(e, 0))?;
        let mut faces = Vec::new();
        let mut offset = 0;
        for w in profile.boundaries() {
            for path in 0..n {
                for profile in offset..offset + w.len() {
                    faces.push(SweepFace::Side { profile, path });
                }
            }
            offset += w.len();
        }
        if !closed {
            faces.extend([SweepFace::Start, SweepFace::End]);
        }
        return Ok(SweepResult { solid, faces });
    }
    let first_corner = sharp[0];
    let axis = tangent(&path[(first_corner + n - 1) % n], true)
        .cross(tangent(&path[first_corner], false))
        .normalize();
    let (profile, profile_origins) =
        refined(profile, axis).ok_or_else(|| error(first_corner, "refine_profile"))?;
    let reach = profile
        .vertex_iter()
        .map(|v| v.point().distance(path.front_vertex().unwrap().point()))
        .fold(0., f64::max);
    let mut breaks = vec![0];
    breaks.extend(sharp.iter().copied().filter(|&k| k > 0));
    if closed && breaks.len() == 1 && n > 1 {
        breaks.push(n / 2);
    }
    breaks.push(n);
    breaks.sort_unstable();
    breaks.dedup();
    let mut sources = HashMap::default();
    let mut runs = Vec::new();
    let mut caps = Vec::new();
    let mut source = profile.clone();
    for pair in breaks.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let original: Wire = path.iter().skip(a).take(b - a).cloned().collect();
        let swept =
            builder::sweep_along_wire(&source, &original, tol).map_err(|e| model_error(e, a))?;
        let far = cap(&swept);
        let mut extended = original.clone();
        let mut segment_ids: Vec<_> = (a..b).collect();
        let mut start_profile = source.clone();
        let amount = |k| {
            let dot = tangent(&path[(k + n - 1) % n], true).dot(tangent(&path[k % n], false));
            2. * reach * ((1. - dot) / (1. + dot)).sqrt() + reach
        };
        if (a > 0 || closed) && corner(path, a) {
            let ext = extension(&path[a], false, amount(a))
                .ok_or_else(|| error(a, "extend_incoming_run"))?;
            let reverse: Wire = vec![ext.inverse()].into();
            start_profile = cap(&builder::sweep_along_wire(&source, &reverse, tol)
                .map_err(|e| model_error(e, a))?);
            let merge = equal_sections(path, a) || matches!(ext.curve(), Curve::NurbsCurve(_));
            if add_extension(&mut extended, ext, false, merge)
                .ok_or_else(|| error(a, "extend_spline"))?
            {
                segment_ids.insert(0, a);
            }
        }
        if (b < n || closed) && corner(path, b % n) {
            let ext = extension(&path[b - 1], true, amount(b % n))
                .ok_or_else(|| error(b % n, "extend_outgoing_run"))?;
            let merge = equal_sections(path, b % n) || matches!(ext.curve(), Curve::NurbsCurve(_));
            if add_extension(&mut extended, ext, true, merge)
                .ok_or_else(|| error(b % n, "extend_spline"))?
            {
                segment_ids.push(b - 1);
            }
        }
        let solid = builder::sweep_along_wire(&start_profile, &extended, tol)
            .map_err(|e| model_error(e, a))?;
        let mut side_origins = Vec::new();
        let mut offset = 0;
        for w in start_profile.boundaries() {
            for &path in &segment_ids {
                for &profile in &profile_origins[offset..offset + w.len()] {
                    side_origins.push(SweepFace::Side { profile, path });
                }
            }
            offset += w.len();
        }
        side_origins.extend([SweepFace::Start, SweepFace::End]);
        for (f, origin) in solid.face_iter().zip(side_origins) {
            sources.insert(f.id(), origin);
        }
        let shell = solid.boundaries()[0].clone();
        caps.push([shell[shell.len() - 2].id(), shell[shell.len() - 1].id()]);
        runs.push(shell);
        source = if b < n || closed {
            turn(
                &far,
                path[b - 1].back().point(),
                tangent(&path[b - 1], true),
                tangent(&path[b % n], false),
            )
        } else {
            far
        };
    }
    if closed
        && !source
            .vertex_iter()
            .zip(profile.vertex_iter())
            .all(|(a, b)| a.point().near(&b.point()))
    {
        return Err(error(0, "closed_frame_does_not_return"));
    }
    let count = runs.len();
    let mut last_corner = first_corner;
    for i in 0..if closed { count } else { count - 1 } {
        let j = (i + 1) % count;
        let k = breaks[i + 1] % n;
        if !corner(path, k) {
            continue;
        }
        last_corner = k;
        let origin = path[k].front().point();
        let incoming = tangent(&path[(k + n - 1) % n], true);
        let outgoing = tangent(&path[k], false);
        let trimmed = if equal_sections(path, k) {
            planar_corner(
                [&runs[i], &runs[j]],
                origin,
                (incoming + outgoing).normalize(),
                tol,
                4. * reach / (0.5 * (1. + incoming.dot(outgoing))).sqrt(),
            )
        } else {
            trim_sweep_corner(
                [&runs[i], &runs[j]],
                [caps[i][1], caps[j][0]],
                origin,
                incoming,
                outgoing,
                tol,
            )
        };
        let ([left, right], ancestry) = trimmed.map_err(|mut e| {
            e.operation = "sweep";
            e.context.selection_index = Some(k);
            e.message = format!("sweep corner {k}: {}", e.message);
            e
        })?;
        for (new, old) in &ancestry {
            let origin = sources[old];
            sources.insert(*new, origin);
        }
        if left.iter().any(|f| sources[&f.id()] == SweepFace::End)
            || right.iter().any(|f| sources[&f.id()] == SweepFace::Start)
        {
            return Err(error(k, "extension_did_not_separate"));
        }
        for run in [i, j] {
            for cap in &mut caps[run] {
                if let Some((&new, _)) = ancestry.iter().find(|(_, old)| *old == cap) {
                    *cap = new;
                }
            }
        }
        runs[i] = left;
        runs[j] = right;
    }
    let mut shell: MShell = runs.into_iter().flatten().collect();
    if closed {
        shell.retain(|f| !matches!(sources[&f.id()], SweepFace::Start | SweepFace::End));
    }
    let faces = shell.iter().map(|f| sources[&f.id()]).collect();
    let compressed = crate::sew_shell(&shell.compress(), TOLERANCE)
        .ok_or_else(|| error(last_corner, "sew_corner_seams"))?;
    let shell =
        MShell::extract(compressed).map_err(|_| error(last_corner, "extract_corner_seams"))?;
    let solid = MSolid::try_new(vec![shell])
        .map_err(|e| error(last_corner, "invalid_corner_trim").with_coded_source(e))?;
    let meshed = solid.triangulation(tol);
    if meshed.face_iter().any(|f| f.surface().is_none()) {
        return Err(error(last_corner, "tessellate_trim"));
    }
    let mut mesh = meshed.to_polygon();
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    if mesh.shell_condition() != ShellCondition::Closed || mesh.volume() <= TOLERANCE.powi(3) {
        return Err(error(last_corner, "invalid_trim_mesh"));
    }
    Ok(SweepResult { solid, faces })
}
