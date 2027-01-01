use super::open_shell::{ends_on_boundary, free_end_edge};
use super::*;
use std::collections::HashMap;
use std::result::Result;
use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic};

/// Continues a closed rim through neighboring edges with matching parameter speed.
#[derive(Clone)]
struct ExtendedSpine<C> {
    current: C,
    neighbors: Option<[(C, f64); 2]>,
}

impl<C: ParametricCurve3D + BoundedCurve> ExtendedSpine<C> {
    fn station(&self, t: f64) -> (&C, f64, f64) {
        let (a, b) = self.current.range_tuple();
        if let Some([(previous, before), (next, after)]) = &self.neighbors {
            if t < a {
                return (
                    previous,
                    previous.range_tuple().1 + (t - a) * before,
                    *before,
                );
            }
            if t > b {
                return (next, next.range_tuple().0 + (t - b) * after, *after);
            }
        }
        (&self.current, t, 1.0)
    }
}

impl<C: ParametricCurve3D + BoundedCurve> ParametricCurve for ExtendedSpine<C> {
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, t: f64) -> Point3 {
        let (curve, t, _) = self.station(t);
        curve.subs(t)
    }
    fn is_resolved(&self, t: f64) -> bool {
        let (curve, t, _) = self.station(t);
        curve.is_resolved(t)
    }
    fn try_subs(&self, t: f64) -> Option<Point3> {
        let (curve, t, _) = self.station(t);
        curve.try_subs(t)
    }
    fn der(&self, t: f64) -> Vector3 { self.der_n(1, t) }
    fn der2(&self, t: f64) -> Vector3 { self.der_n(2, t) }
    fn der_n(&self, n: usize, t: f64) -> Vector3 {
        let (curve, t, scale) = self.station(t);
        curve.der_n(n, t) * scale.powi(n as i32)
    }
    fn parameter_range(&self) -> ParameterRange { self.current.parameter_range() }
}
impl<C: ParametricCurve3D + BoundedCurve> BoundedCurve for ExtendedSpine<C> {}
impl<C> SearchNearestParameter<D1> for ExtendedSpine<C>
where C: ParametricCurve3D + BoundedCurve + SearchNearestParameter<D1, Point = Point3>
{
    type Point = Point3;
    fn search_nearest_parameter<H: Into<SPHint1D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<f64> {
        let hint = self.current.search_nearest_parameter(point, hint, trials)?;
        algo::curve::search_nearest_parameter(self, point, hint, trials)
    }
}

/// Edges of a boundary loop after trimming: one entry per original edge, `None` to keep it.
type LoopReplacement<C> = Vec<Option<Vec<Edge<Point3, C>>>>;

/// The radius function of the wire restricted to chain edge `k`: `t ↦ R(k + (t − t0) · scale)`.
#[derive(Clone, Debug)]
pub(super) struct EdgeRadius<R> {
    pub(super) radius: R,
    pub(super) k: f64,
    pub(super) t0: f64,
    pub(super) scale: f64,
}

impl<R: ScalarFunctionD1> ScalarFunctionD1 for EdgeRadius<R> {
    fn der_n(&self, n: usize, t: f64) -> f64 {
        let t = self.k + (t - self.t0) * self.scale;
        self.radius.der_n(n, t) * self.scale.powi(n as i32)
    }
}

#[derive(Clone)]
struct ContinuedRadius<R> {
    current: EdgeRadius<R>,
    range: (f64, f64),
    neighbors: Option<[EdgeRadius<R>; 2]>,
}

impl<R: ScalarFunctionD1> ScalarFunctionD1 for ContinuedRadius<R> {
    fn der_n(&self, n: usize, t: f64) -> f64 {
        let law = match &self.neighbors {
            Some([previous, _]) if t < self.range.0 => previous,
            Some([_, next]) if t > self.range.1 => next,
            _ => &self.current,
        };
        law.der_n(n, t)
    }
}

/// A maximal sequence of chain edges met consecutively in one boundary loop of one face.
struct Run {
    face: usize,
    boundary: usize,
    /// index in the loop of the first chain edge
    start: usize,
    /// how many edges of the loop the contacts replace
    edges: usize,
    /// chain indices of the contacts in loop order
    chain: Vec<usize>,
    /// whether the loop edges run along the chain (side 0) or against it (side 1)
    side: usize,
}

impl Run {
    fn whole(&self, len: usize) -> bool { self.edges == len }
    /// Chain vertex index at the loop start and end of this run.
    fn ends(&self, nv: usize) -> (usize, usize) {
        let (first, last) = (self.chain[0], self.chain[self.chain.len() - 1]);
        match self.side {
            0 => (first, (last + 1) % nv),
            _ => ((first + 1) % nv, last),
        }
    }
}

fn find_runs<C: Clone, S>(
    face_idx: usize,
    face: &Face<Point3, C, S>,
    wire: &Wire<Point3, C>,
    chain_index: &HashMap<EdgeID<C>, usize>,
) -> Option<Vec<Run>> {
    let mut runs = Vec::new();
    for (boundary_idx, boundary) in face.boundaries().into_iter().enumerate() {
        let flags: Vec<Option<(usize, usize)>> = boundary
            .iter()
            .map(|edge| {
                let k = *chain_index.get(&edge.id())?;
                let side = if edge.front() == wire[k].front() {
                    0
                } else {
                    1
                };
                Some((k, side))
            })
            .collect();
        let len = flags.len();
        let start = (0..len)
            .find(|&i| flags[i].is_some() && flags[(i + len - 1) % len].is_none())
            .or(flags[0].map(|_| 0));
        let Some(start) = start else { continue };
        let mut current: Option<Run> = None;
        for i in 0..len {
            let idx = (start + i) % len;
            match (flags[idx], &mut current) {
                (Some((k, side)), Some(run)) => {
                    let expected = match run.side {
                        0 => (run.chain[run.chain.len() - 1] + 1) % wire.len(),
                        _ => (run.chain[run.chain.len() - 1] + wire.len() - 1) % wire.len(),
                    };
                    if side != run.side || k != expected {
                        return None;
                    }
                    run.chain.push(k);
                    run.edges += 1;
                }
                (Some((k, side)), None) => {
                    current = Some(Run {
                        face: face_idx,
                        boundary: boundary_idx,
                        start: idx,
                        edges: 1,
                        chain: vec![k],
                        side,
                    });
                }
                (None, Some(_)) => runs.push(current.take().unwrap()),
                (None, None) => {}
            }
        }
        runs.extend(current);
    }
    Some(runs)
}

/// The boundary of `face`, from the edge after `id`. Where `id` is the seam of a closed surface,
/// that edge leads to the side the face is on.
pub(super) fn edges_from<C, S>(
    face: &Face<Point3, C, S>,
    id: EdgeID<C>,
) -> impl Iterator<Item = Edge<Point3, C>> {
    let mut boundaries = face.boundaries();
    let found = boundaries
        .iter()
        .enumerate()
        .find_map(|(i, wire)| Some((i, wire.iter().position(|edge| edge.id() == id)?)));
    if let Some((boundary, position)) = found {
        boundaries.swap(0, boundary);
        boundaries[0].rotate_left(position + 1);
    }
    boundaries.into_iter().flatten()
}

fn is_tangent_joint<C: ParametricCurve3D + BoundedCurve + Invertible>(
    before: &Edge<Point3, C>,
    after: &Edge<Point3, C>,
) -> bool {
    let (before, after) = (before.oriented_curve(), after.oriented_curve());
    let tangent = before.der(before.range_tuple().1).normalize();
    tangent.near(&after.der(after.range_tuple().0).normalize())
}

pub(super) fn is_tangent_continuous<C: ParametricCurve3D + BoundedCurve + Invertible>(
    wire: &Wire<Point3, C>,
    closed: bool,
) -> bool {
    let pairs = wire
        .iter()
        .tuple_windows()
        .map(|(e0, e1)| (e0.clone(), e1.clone()));
    let wrap = closed.then(|| {
        (
            wire.back_edge().unwrap().clone(),
            wire.front_edge().unwrap().clone(),
        )
    });
    pairs.chain(wrap).all(|(e0, e1)| is_tangent_joint(&e0, &e1))
}

pub(super) fn trim_contact_parameter<C: BoundedCurve + Cut>(
    curve: &mut C,
    t: f64,
    at_start: bool,
) -> Option<()> {
    let (a, b) = curve.range_tuple();
    // A contact must retain an interval; cutting at its opposite endpoint empties a spline.
    if ![a, b, t].iter().all(|x| x.is_finite())
        || a >= b
        || t < a
        || t > b
        || (at_start && t == b)
        || (!at_start && t == a)
    {
        return None;
    }
    let hint = if at_start { a } else { b };
    if !t.near(&hint) {
        if at_start {
            *curve = curve.cut(t);
        } else {
            curve.cut(t);
        }
    }
    Some(())
}

fn trim_to_point<C: FilletedCurve<S>, S>(
    curve: &mut C,
    point: Point3,
    at_start: bool,
) -> Option<()> {
    let (t0, t1) = curve.range_tuple();
    let hint = if at_start { t0 } else { t1 };
    let valid = |t: &f64| t.is_finite() && *t >= t0 && *t <= t1;
    let other = if at_start { t1 } else { t0 };
    let t = if curve.subs(hint).near(&point) {
        hint
    } else if curve.subs(other).near(&point) {
        other
    } else {
        // A continued circular contact can put the endpoint seed on the wrong Newton branch.
        let local = curve
            .search_nearest_parameter(point, Some(hint), 100)
            .filter(valid);
        local.filter(|t| curve.subs(*t).near(&point)).or_else(|| {
            let global = curve
                .search_nearest_parameter(point, (t0, t1), 100)
                .filter(valid);
            local.into_iter().chain(global).min_by(|a, b| {
                curve
                    .subs(*a)
                    .distance2(point)
                    .total_cmp(&curve.subs(*b).distance2(point))
            })
        })?
    };
    trim_contact_parameter(curve, t, at_start)?;
    Some(())
}

/// The edges leaving the chain that get cut, and the resulting vertices, per chain vertex and
/// side. Cuts are shared between the two faces of a cut edge.
pub(super) struct Cuts<C> {
    vertices: Vec<[Option<Vertex<Point3>>; 2]>,
    /// the kept piece of each cut edge, oriented like the underlying edge
    pieces: HashMap<EdgeID<C>, Option<Edge<Point3, C>>>,
}

impl<C: Clone> Cuts<C> {
    /// The kept piece of `edge`, oriented like `edge`.
    pub(super) fn piece(&self, edge: &Edge<Point3, C>) -> Option<Option<Edge<Point3, C>>> {
        let piece = self.pieces.get(&edge.id())?;
        Some(piece.as_ref().map(|piece| match edge.orientation() {
            true => piece.clone(),
            false => piece.inverse(),
        }))
    }
    fn insert(&mut self, edge: &Edge<Point3, C>, piece: Option<Edge<Point3, C>>) -> Option<()> {
        let absolute = match edge.orientation() {
            true => piece,
            false => piece.map(|piece| piece.inverse()),
        };
        match self.pieces.insert(edge.id(), absolute) {
            None => Some(()),
            Some(_) => None,
        }
    }
}

/// Rounds a tangent-continuous wire as [`super::try_fillet_shell_along_wire`] describes, without
/// checking the result against holes and other faces.
///
/// The supports may have an `exact` construction. It runs at most once: before fitting a folded
/// contact or one too short to search accurately, or after a failed construction.
pub(super) fn try_fillet_along_wire_or<C, S, R>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    radius: R,
    tol: f64,
    exact: impl FnOnce() -> Option<Shell<Point3, C, S>>,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S> + TryInto<Line<Point3>>,
    S: FilletedSurface<C>,
    R: ScalarFunctionD1,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
    ApproxFilletSurface<S, S>: ToSameGeometry<S>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    let mut exact = Some(exact);
    let mut exact = || exact.take().and_then(|build| build());
    fillet_along_wire_impl(shell, wire, radius.clone(), tol, false, None, &mut exact)
        .or_else(|error| {
            let displaced = ["trim_faces", "approximate_surface"].contains(&error.stage);
            if displaced && !wire.is_cyclic() && wire.len() > 1 {
                fillet_along_wire_impl(shell, wire, radius, tol, true, None, &mut exact)
                    .or(Err(error))
            } else {
                Err(error)
            }
        })
        .or_else(|error| {
            if error.code == Code::BlendConstructionFailed {
                exact().ok_or(error)
            } else {
                Err(error)
            }
        })
}

/// How the rounds of a chain may meet at its corners.
pub(super) struct Corners<'a, S> {
    /// The chain edges left by a round that ended at a corner. The ball stands still along them.
    pub(super) still: &'a [usize],
    /// The sphere of a center and a radius, regular around a direction, with outward normals.
    pub(super) sphere: &'a dyn Fn(Point3, f64, Vector3) -> S,
}

/// [`try_fillet_along_wire_or`] for a chain with corners. Where its edges are not tangent, the
/// rounds meet in a crease that runs from the common support to the edge leaving the chain.
pub(super) fn fillet_with_corners<C, S, R>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    radius: R,
    tol: f64,
    corners: &Corners<'_, S>,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S> + TryInto<Line<Point3>>,
    S: FilletedSurface<C>,
    R: ScalarFunctionD1,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
    ApproxFilletSurface<S, S>: ToSameGeometry<S>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    fillet_along_wire_impl(shell, wire, radius, tol, true, Some(corners), &mut || None)
}

/// The rolling contacts of `rbf`. With a seed, they are followed from it in steps no longer than
/// `step`, which keeps one parameter branch through guide poles and displaced closed seams.
fn follow_contacts<C, S, R>(
    rbf: &RbfSurface<C, S, S, R>,
    seed: Option<ContactCircle>,
    step: f64,
) -> impl FnMut(f64) -> Option<ContactCircle> + Clone + '_
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
    R: ScalarFunctionD1,
{
    let mut contacts = Vec::from_iter(seed);
    move |t: f64| {
        let nearest = contacts.iter().min_by(|x, y| {
            (x.curve_parameter() - t)
                .abs()
                .total_cmp(&(y.curve_parameter() - t).abs())
        });
        let Some(&(mut previous)) = nearest else {
            return rbf.contact_circle(t);
        };
        let start = previous.curve_parameter();
        if start == t {
            return Some(previous);
        }
        let steps = ((t - start).abs() / step).ceil().max(1.0) as usize;
        for i in 1..=steps {
            let v = start + (t - start) * i as f64 / steps as f64;
            let [cp0, cp1] = [previous.contact_point0(), previous.contact_point1()];
            let sign = (previous.center() - cp0.point)
                .dot(rbf.surface0().normal(cp0.uv.x, cp0.uv.y))
                .signum();
            previous = ContactCircle::try_from_contacts(
                (rbf.edge_curve().subs(v), rbf.edge_curve().der(v)),
                v,
                rbf.surface0(),
                rbf.surface1(),
                sign * rbf.radius().subs(v),
                [cp0.uv, cp1.uv],
            )?;
        }
        contacts.push(previous);
        Some(previous)
    }
}

/// Whether the ball ended up on the far side of a support at its guide. A search that crosses a
/// parameter pole reverses the normal it follows.
fn is_mirrored<C, S, R>(rbf: &RbfSurface<C, S, S, R>, circle: &ContactCircle) -> bool
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
    R: ScalarFunctionD1, {
    let t = circle.curve_parameter();
    let guide = rbf.edge_curve().subs(t);
    let normal = |surface: &S| {
        let (u, v) = surface.search_parameter(guide, None, 100)?;
        Some(surface.normal(u, v))
    };
    let Some((n0, n1)) = normal(rbf.surface0()).zip(normal(rbf.surface1())) else {
        return false;
    };
    let inward = n0.cross(n1).dot(rbf.edge_curve().der(t));
    let offset = circle.center() - guide;
    [n0, n1].iter().any(|n| offset.dot(*n) * inward > 0.0)
}

/// Whether a contact over `range` cannot be fitted. One runs against the `guide`, where the ball
/// is larger than the bend of a support. Another is too short for its coordinates: a search along
/// it cannot settle below the rounding of its points, and that exceeds the search accuracy.
fn has_unfit_contact(
    guide: &impl ParametricCurve3D,
    mut contact: impl FnMut(f64) -> Option<ContactCircle>,
    (v0, v1): (f64, f64),
) -> bool {
    let stations = [v0, (v0 + v1) / 2.0, v1];
    let [Some(c0), Some(c1), Some(c2)] = stations.map(&mut contact) else {
        return false;
    };
    let guide = stations.map(|t| guide.subs(t));
    let sides: [fn(&ContactCircle) -> Point3; 2] =
        [|c| c.contact_point0().point, |c| c.contact_point1().point];
    sides.into_iter().any(|side| {
        let points = [&c0, &c1, &c2].map(side);
        let size = points
            .iter()
            .flat_map(|p| [p.x, p.y, p.z])
            .fold(0.0, |size: f64, x| size.max(x.abs()));
        let length = points[0].distance(points[1]) + points[1].distance(points[2]);
        let folded =
            |i: usize| (points[i + 1] - points[i]).dot(guide[i + 1] - guide[i]) < -TOLERANCE2;
        folded(0) || folded(1) || f64::EPSILON * size * (v1 - v0) > TOLERANCE2 * length
    })
}

fn fillet_along_wire_impl<C, S, R>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    radius: R,
    tol: f64,
    continue_open: bool,
    corners: Option<&Corners<'_, S>>,
    exact: &mut dyn FnMut() -> Option<Shell<Point3, C, S>>,
) -> Result<Shell<Point3, C, S>, Diagnostic>
where
    C: FilletedCurve<S> + TryInto<Line<Point3>>,
    S: FilletedSurface<C>,
    R: ScalarFunctionD1,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
    ApproxFilletSurface<S, S>: ToSameGeometry<S>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    let operation = "fillet_along_wire";
    validate_tolerance(tol, operation)?;
    let failed = || Diagnostic::new(Code::BlendConstructionFailed, operation, "construct_blend");
    let n = wire.len();
    if n == 0 {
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
    for i in 0..=n * 32 {
        let t = i as f64 / 32.0;
        for (name, value, positive) in [
            ("radius", radius.subs(t), true),
            ("radius_derivative", radius.der_n(1, t), false),
            ("radius_second_derivative", radius.der_n(2, t), false),
        ] {
            if !value.is_finite() || (positive && value <= 0.0) {
                let mut error =
                    Diagnostic::new(Code::InvalidParameter, operation, "validate_input")
                        .parameter(name, value);
                error.context.station = Some(t);
                return Err(error);
            }
        }
    }
    let closed = wire.is_cyclic();
    if corners.is_none() && !is_tangent_continuous(wire, closed) {
        let mut error = Diagnostic::new(Code::UnsupportedGeometry, operation, "validate_wire");
        error.message = "The selected wire is not tangent continuous.".into();
        return Err(error);
    }
    let nv = if closed { n } else { n + 1 };
    let is_still = |k: usize| corners.is_some_and(|corners| corners.still.contains(&k));
    let is_crease = |j: usize| {
        corners.is_some()
            && (closed || (0 < j && j < n))
            && !is_tangent_joint(&wire[(j + n - 1) % n], &wire[j])
    };
    let chain_index: HashMap<EdgeID<C>, usize> = wire
        .iter()
        .enumerate()
        .map(|(k, edge)| (edge.id(), k))
        .collect();

    let runs: Vec<Run> = shell
        .iter()
        .enumerate()
        .map(|(idx, face)| {
            find_runs(idx, face, wire, &chain_index).ok_or_else(|| {
                Diagnostic::new(Code::UnsupportedTopology, operation, "validate_wire").face(idx)
            })
        })
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .flatten()
        .collect();
    let mut sides = vec![[None; 2]; n];
    for run in &runs {
        for &k in &run.chain {
            if sides[k][run.side].replace(run.face).is_some() {
                return Err(
                    Diagnostic::new(Code::UnsupportedTopology, operation, "validate_wire")
                        .selection(k)
                        .face(run.face),
                );
            }
        }
    }
    let sides: Vec<[usize; 2]> = sides
        .into_iter()
        .map(|[s0, s1]| Some([s0?, s1?]))
        .collect::<Option<_>>()
        .ok_or_else(|| Diagnostic::new(Code::UnsupportedTopology, operation, "validate_wire"))?;

    let boundaries: Vec<Vec<Wire<Point3, C>>> =
        shell.iter().map(|face| face.boundaries()).collect();
    // The loop edge next to the run at the chain vertex `j` on side `side`, if the run ends there.
    let adjacent_edge = |j: usize, side: usize| -> Option<Edge<Point3, C>> {
        runs.iter().find_map(|run| {
            let len = boundaries[run.face][run.boundary].len();
            if run.side != side || run.whole(len) {
                return None;
            }
            let (start, end) = run.ends(nv);
            let boundary = &boundaries[run.face][run.boundary];
            let m = run.chain.len();
            if start == j {
                Some(boundary[(run.start + len - 1) % len].clone())
            } else if end == j {
                Some(boundary[(run.start + m) % len].clone())
            } else {
                None
            }
        })
    };

    let rbfs: Vec<_> = (0..n)
        .map(|k| {
            let curve = wire[k].oriented_curve();
            let (t0, t1) = curve.range_tuple();
            if !t0.is_finite() || !t1.is_finite() || t0 >= t1 {
                return Err(failed().stage("validate_wire").selection(k));
            }
            // Past a corner, the spine of a neighbor leads away from the round.
            let neighbors = if closed && corners.is_none() {
                let previous = wire[(k + n - 1) % n].oriented_curve();
                let next = wire[(k + 1) % n].oriented_curve();
                let before =
                    curve.der(t0).magnitude() / previous.der(previous.range_tuple().1).magnitude();
                let after = curve.der(t1).magnitude() / next.der(next.range_tuple().0).magnitude();
                if [before, after].iter().any(|s| !s.is_finite() || *s <= 0.0) {
                    return Err(failed().stage("validate_wire").selection(k));
                }
                Some([(previous, before), (next, after)])
            } else {
                None
            };
            let neighbor_radii = neighbors
                .as_ref()
                .map(|[(previous, before), (next, after)]| {
                    let (p0, p1) = previous.range_tuple();
                    let (n0, n1) = next.range_tuple();
                    [
                        EdgeRadius {
                            radius: radius.clone(),
                            k: ((k + n - 1) % n) as f64,
                            t0: t0 - (p1 - p0) / before,
                            scale: before / (p1 - p0),
                        },
                        EdgeRadius {
                            radius: radius.clone(),
                            k: ((k + 1) % n) as f64,
                            t0: t1,
                            scale: after / (n1 - n0),
                        },
                    ]
                });
            let supports = sides[k].map(|i| shell[i].oriented_surface());
            let point = curve.subs((t0 + t1) / 2.);
            let mut hints = [None; 2];
            for side in 0..2 {
                let face = sides[k][side];
                let unresolved = std::cell::Cell::new(false);
                let mut points = std::iter::once(point).chain(
                    edges_from(&shell[face], wire[k].id()).flat_map(|edge| {
                        let curve = edge.oriented_curve();
                        let range = curve.range_tuple();
                        match algo::curve::try_parameter_division(&curve, range, tol) {
                            Some((_, points)) => points,
                            None => {
                                unresolved.set(true);
                                Vec::new()
                            }
                        }
                    }),
                );
                hints[side] =
                    algo::surface::boundary_search_hint(&supports[side], &mut points, |s, p, h| {
                        s.search_parameter(p, h, 100)
                    });
                if hints[side].is_some() {
                    // Report an unresolved edge wherever it comes in the boundary.
                    points.for_each(drop);
                }
                if unresolved.get() {
                    return Err(Diagnostic::new(
                        Code::ProjectionFailed,
                        operation,
                        "sample_boundary",
                    )
                    .selection(k)
                    .face(face));
                }
            }
            let support_hints = if hints.iter().any(Option::is_some) {
                Some([
                    supports[0]
                        .search_parameter(point, hints[0], 100)
                        .ok_or_else(failed)?,
                    supports[1]
                        .search_parameter(point, hints[1], 100)
                        .ok_or_else(failed)?,
                ])
            } else {
                None
            };
            let [surface0, surface1] = supports;
            let rbf = RbfSurface::new(
                ExtendedSpine {
                    current: curve,
                    neighbors,
                },
                surface0,
                surface1,
                ContinuedRadius {
                    current: EdgeRadius {
                        radius: radius.clone(),
                        k: k as f64,
                        t0,
                        scale: 1.0 / (t1 - t0),
                    },
                    range: (t0, t1),
                    neighbors: neighbor_radii,
                },
            );
            match support_hints {
                Some(hints) => rbf.try_with_support_hints(hints).ok_or_else(failed),
                None => Ok(rbf),
            }
        })
        .collect::<Result<_, _>>()?;
    let mut ranges: Vec<(f64, f64)> = rbfs
        .iter()
        .map(|rbf| rbf.edge_curve().range_tuple())
        .collect();
    // For an open chain, walk around each end vertex and extend the parameter range of the end
    // fillet to where the contact curves and the fillet meet the edges leaving the chain.
    let mut ends: [Option<EndWalk<C>>; 2] = [None, None];
    if !closed {
        for (which, j, k) in [(0, 0, 0), (1, n, n - 1)] {
            let vertex = if j == 0 {
                wire.front_vertex().ok_or_else(failed)?
            } else {
                wire.back_vertex().ok_or_else(failed)?
            };
            let mut walk = walk_around_vertex(
                shell,
                sides[k],
                vertex,
                adjacent_edge(j, 0).ok_or_else(failed)?,
                &adjacent_edge(j, 1).ok_or_else(failed)?,
            )
            .ok_or_else(failed)?;
            let rbf = &rbfs[k];
            let t = if j == 0 { ranges[k].0 } else { ranges[k].1 };
            let (curve0, hint0) = adjacent_hint(&walk.edges[0], vertex);
            let (curve1, hint1) = adjacent_hint(walk.edges.last().ok_or_else(failed)?, vertex);
            let end_face = |i: usize| Some(shell[*walk.faces.get(i)?].oriented_surface());
            let v0 = rbf
                .search_contact_curve0_cross_point_with_adjacent_edge(t, &curve0, hint0, 100)
                .map(|(_, _, v, _)| v)
                .or_else(|| intersect_contact(rbf, 0., &end_face(0)?, vertex.point()))
                .ok_or_else(|| failed().stage("find_contact").selection(k))?;
            let v1 = rbf
                .search_contact_curve1_cross_point_with_adjacent_edge(t, &curve1, hint1, 100)
                .map(|(_, _, v, _)| v)
                .or_else(|| {
                    let last = walk.faces.len().checked_sub(1)?;
                    intersect_contact(rbf, 1., &end_face(last)?, vertex.point())
                })
                .ok_or_else(|| failed().stage("find_contact").selection(k))?;
            let mut vs = vec![v0, v1];
            let between = walk.edges.len() - 1;
            for edge in walk.edges[..between].iter().skip(1) {
                let curve = edge.curve();
                let (s0, s1) = curve.range_tuple();
                let hint = if curve.subs(s0).near(&vertex.point()) {
                    s0
                } else {
                    s1
                };
                let ((u, v), s) =
                    intersect_rolling_fillet(rbf, (0.5, t), &curve, hint).ok_or_else(failed)?;
                walk.crossings.push((Vertex::new(curve.subs(s)), s, (u, v)));
                vs.push(v);
            }
            if j == 0 {
                ranges[k].0 = vs.into_iter().fold(f64::INFINITY, f64::min);
            } else {
                ranges[k].1 = vs.into_iter().fold(f64::NEG_INFINITY, f64::max);
            }
            ends[which] = Some(walk);
        }
    }
    if closed || continue_open {
        for k in (0..n).filter(|&k| !is_still(k)) {
            for (at_start, j) in [(true, k), (false, (k + 1) % nv)] {
                if !closed && (j == 0 || j == n) {
                    continue;
                }
                let edges = [adjacent_edge(j, 0), adjacent_edge(j, 1)];
                let (side, edge) = match &edges {
                    [Some(edge), None] => (0, edge),
                    [None, Some(edge)] => (1, edge),
                    _ => continue,
                };
                let vertex = if at_start {
                    wire[k].front()
                } else {
                    wire[k].back()
                };
                let (curve, hint) = adjacent_hint(edge, vertex);
                let t = if at_start { ranges[k].0 } else { ranges[k].1 };
                let crossing = if side == 0 {
                    rbfs[k]
                        .search_contact_curve0_cross_point_with_adjacent_edge(t, &curve, hint, 100)
                } else {
                    rbfs[k]
                        .search_contact_curve1_cross_point_with_adjacent_edge(t, &curve, hint, 100)
                };
                if let Some((_, _, parameter, _)) = crossing {
                    let spine = rbfs[k].edge_curve();
                    if !spine.subs(parameter).near2(&spine.subs(t)) {
                        if at_start {
                            ranges[k].0 = parameter;
                        } else {
                            ranges[k].1 = parameter;
                        }
                    }
                }
            }
        }
    }
    // At a reflex corner, the contacts on the common support cross beyond both guides.
    for j in (0..nv).filter(|&j| is_crease(j)) {
        let (previous, next) = ((j + n - 1) % n, j);
        let shared = (0..2).find(|&side| adjacent_edge(j, side).is_none());
        let side = shared.ok_or_else(|| failed().stage("find_contact").selection(next))? as f64;
        let ((a, b), (c, d)) = (ranges[previous], ranges[next]);
        let point = |k: usize, t: f64| Some(rbfs[k].contact_circle(t)?.subs(side));
        let tangent = |k: usize, t: f64| Some(rbfs[k].vder(side, t));
        let crossing = intersect_samples(
            ((a + b) / 2., 2. * b - a),
            (2. * c - d, (c + d) / 2.),
            (b, c),
            |t| point(previous, t),
            |s| point(next, s),
            |t| tangent(previous, t),
            |s| tangent(next, s),
        );
        if let Some((t, s)) = crossing {
            ranges[previous].1 = b.max(t);
            ranges[next].0 = c.min(s);
        }
    }
    // Pieces of a chain nearly share the ball at their joint. Its contacts seed a piece whose own
    // guide does not, such as one with a parameter pole between the guide and a contact.
    let joint_contact = |k: usize| {
        let (rbf, (a, b)) = (&rbfs[k], ranges[k]);
        let previous = (closed || k > 0).then(|| (k + n - 1) % n);
        let next = (closed || k + 1 < n).then(|| (k + 1) % n);
        let joints = [
            previous.map(|j| (a, &rbfs[j], ranges[j].1)),
            next.map(|j| (b, &rbfs[j], ranges[j].0)),
        ];
        joints.into_iter().flatten().find_map(|(t, neighbor, s)| {
            let circle = neighbor.contact_circle(s)?;
            let guide = rbf.edge_curve().subs(t);
            let locate = |surface: &S, contact: Point3| {
                surface
                    .search_parameter(contact, None, 100)
                    .or_else(|| surface.search_parameter(guide, None, 100))
            };
            let (p0, p1) = (circle.contact_point0().point, circle.contact_point1().point);
            let (u, v) = locate(rbf.surface0(), p0)?;
            let uv1 = locate(rbf.surface1(), p1)?;
            let side = (circle.center() - p0)
                .dot(rbf.surface0().normal(u, v))
                .signum();
            ContactCircle::try_from_contacts(
                (guide, rbf.edge_curve().der(t)),
                t,
                rbf.surface0(),
                rbf.surface1(),
                side * rbf.radius().subs(t),
                [(u, v).into(), uv1.into()],
            )
        })
    };
    let mut trackers = Vec::with_capacity(n);
    for k in 0..n {
        let rbf = &rbfs[k];
        let spine = rbf.edge_curve();
        let (a, b) = spine.range_tuple();
        if let Some([(previous, before), (next, after)]) = &spine.neighbors {
            let (p0, p1) = previous.range_tuple();
            let (n0, n1) = next.range_tuple();
            if ranges[k].0 < a - (p1 - p0) / before || ranges[k].1 > b + (n1 - n0) / after {
                return Err(failed().stage("find_contact").selection(k));
            }
        }
        let polar = !closed
            && [rbf.surface0(), rbf.surface1()].into_iter().any(|surface| {
                [a, b].into_iter().any(|t| {
                    surface
                        .search_parameter(spine.subs(t), None, 100)
                        .is_some_and(|(u, v)| {
                            surface.uder(u, v).so_small() || surface.vder(u, v).so_small()
                        })
                })
            });
        let continued = polar || (closed || continue_open) && ranges[k] != (a, b);
        let seed = if continued {
            let middle = rbf.contact_circle((a + b) / 2.0);
            let middle = middle.filter(|circle| !is_mirrored(rbf, circle));
            let seed = middle.or_else(|| joint_contact(k));
            Some(seed.ok_or_else(|| failed().stage("find_contact").selection(k))?)
        } else {
            None
        };
        let divisions = if polar { 64.0 } else { 8.0 };
        let step = (b - a).max(ranges[k].1 - ranges[k].0) / divisions;
        trackers.push(follow_contacts(rbf, seed, step));
    }
    // An exact construction avoids fitting a fold, or solver noise along a short contact. Without
    // one the fit still decides: its refinement is bounded, and it usually resolves the latter.
    let unfit = (trackers.iter().zip(&rbfs).zip(&ranges)).any(|((tracker, rbf), &range)| {
        has_unfit_contact(rbf.edge_curve(), tracker.clone(), range)
    });
    if unfit {
        if let Some(shell) = exact() {
            return Ok(shell);
        }
    }
    let stops = (0..n)
        .map(|k| {
            if !is_still(k) {
                return Ok(None);
            }
            if !closed && (k == 0 || k == n - 1) {
                return Err(failed().stage("find_contact").selection(k));
            }
            let (previous, next) = ((k + n - 1) % n, (k + 1) % n);
            let ends = [(previous, ranges[previous].1), (next, ranges[next].0)]
                .map(|(k, t)| trackers[k].clone()(t));
            let supports = [rbfs[k].surface0(), rbfs[k].surface1()];
            corners
                .zip(Option::zip(ends[0], ends[1]))
                .and_then(|(corners, (a, b))| StandingBall::new([a, b], supports, corners.sphere))
                .map(Some)
                .ok_or_else(|| failed().stage("find_contact").selection(k))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let surfaces = trackers
        .into_iter()
        .enumerate()
        .map(|(k, tracker)| {
            if is_still(k) {
                return Ok(None);
            }
            let (surface0, surface1) = (rbfs[k].surface0(), rbfs[k].surface1());
            ApproxFilletSurface::approx_contact_circles(surface0, surface1, ranges[k], tol, tracker)
                .or_else(|| {
                    let seed = joint_contact(k)?;
                    let step = (ranges[k].1 - ranges[k].0) / 64.0;
                    let tracker = follow_contacts(&rbfs[k], Some(seed), step);
                    ApproxFilletSurface::approx_contact_circles(
                        surface0, surface1, ranges[k], tol, tracker,
                    )
                })
                .map(Some)
                .ok_or_else(|| failed().stage("approximate_surface").selection(k))
        })
        .collect::<Result<Vec<_>, _>>()?;

    let blend_surfaces = surfaces
        .iter()
        .zip(&stops)
        .map(|(surface, stop)| match surface {
            Some(surface) => Some(surface.to_same_geometry()),
            None => stop.as_ref().map(|stop| stop.surface.clone()),
        })
        .collect::<Option<Vec<S>>>()
        .ok_or_else(failed)?;
    let mut contact_curves = surfaces
        .iter()
        .zip(&stops)
        .map(|(surface, stop)| match surface {
            Some(surface) => Some([
                surface.side_pcurve0().to_same_geometry(),
                surface.side_pcurve1().to_same_geometry(),
            ]),
            None => stop.as_ref().map(|stop| stop.contacts.clone()),
        })
        .collect::<Option<Vec<[C; 2]>>>()
        .ok_or_else(failed)?;
    for j in (0..nv).filter(|&j| is_crease(j)) {
        let (previous, next) = ((j + n - 1) % n, j);
        let shared = (0..2)
            .find(|&side| adjacent_edge(j, side).is_none())
            .ok_or_else(|| failed().stage("trim_faces"))?;
        let mut before = contact_curves[previous][shared].clone();
        let mut after = contact_curves[next][shared].clone();
        let hint = (before.range_tuple().1, after.range_tuple().0);
        intersect_trimmed_curves(&before, &after, hint)
            .and_then(|(t, s)| {
                trim_contact_parameter(&mut before, t, false)?;
                trim_contact_parameter(&mut after, s, true)
            })
            .ok_or_else(|| failed().stage("trim_faces").selection(next))?;
        contact_curves[previous][shared] = before;
        contact_curves[next][shared] = after;
    }
    let extensions = std::cell::RefCell::new(Vec::new());
    let TrimmedChain {
        mut faces,
        contacts,
        vertices,
        cuts,
    } = trim_runs(
        shell,
        wire,
        &runs,
        &contact_curves,
        false,
        |k, side| stops[k].as_ref().is_some_and(|stop| stop.shared == side),
        |curve, edge, start| {
            let open_end = ends.iter().flatten().any(|walk| {
                [0, walk.faces.len()]
                    .into_iter()
                    .any(|i| walk.edges[i].id() == edge.id())
            });
            if open_end {
                trim_extended_contact_edge(curve, edge, start).or_else(|| {
                    let (extension, vertex) = extend_past_vertex(shell, curve, edge, start)
                        .or_else(|| extend_from_vertex(shell, curve, edge, start))?;
                    let whole = extension.whole.clone();
                    extensions.borrow_mut().push(extension);
                    Some((Some(whole), vertex))
                })
            } else {
                trim_contact_edge(curve, edge, start)
            }
        },
    )
    .ok_or_else(|| failed().stage("trim_faces"))?;
    let mut cross: Vec<Vec<Edge<Point3, C>>> = vec![Vec::new(); nv];
    for (j, edges) in cross.iter_mut().enumerate() {
        if closed || (0 < j && j < n) {
            let k = (j + n - 1) % n;
            let [a, b] = &vertices[j];
            let edge = if is_crease(j) {
                crease([a, b], [&blend_surfaces[k], &blend_surfaces[j]])
            } else {
                let (surface, end) = match &surfaces[k] {
                    Some(surface) => (Some(surface), true),
                    None => (surfaces[j].as_ref(), false),
                };
                surface.map(|surface| {
                    let (start, stop) = surface.range_tuple().1;
                    let curve = surface.fillet_bezier(if end { stop } else { start });
                    Edge::new(a, b, curve.to_same_geometry())
                })
            };
            *edges = vec![edge.ok_or_else(|| failed().stage("trim_end_faces").selection(k))?];
        }
    }

    if !closed {
        let mut end_pieces: HashMap<EdgeID<C>, Option<Edge<Point3, C>>> = HashMap::new();
        let mut end_edges: HashMap<usize, Vec<Edge<Point3, C>>> = HashMap::new();
        for (which, j, k) in [(0, 0, 0), (1, n, n - 1)] {
            let walk = ends[which].take().ok_or_else(failed)?;
            let vertex = if j == 0 {
                wire.front_vertex().ok_or_else(failed)?
            } else {
                wire.back_vertex().ok_or_else(failed)?
            };
            let m = walk.faces.len();
            let fitted = surfaces[k].as_ref().ok_or_else(failed)?;
            let ((u0, u1), (v0, v1)) = fitted.range_tuple();
            let v_end = if j == 0 { v0 } else { v1 };
            // Points of the cross edge from side 0 to side 1 with their parameters on the fillet,
            // and the kept piece of the edge leaving the chain at each of them.
            let mut points = vec![(vertices[j][0].clone(), (u0, v_end))];
            let mut pieces = vec![cuts.piece(&walk.edges[0]).ok_or_else(failed)?];
            for (i, (w, s, uv)) in walk.crossings.iter().enumerate() {
                let edge = &walk.edges[i + 1];
                // Between its stations the fitted surface misses the rolling one, and with it the
                // crossing found there, by up to `tol`.
                let (w, s, uv) = match fitted.search_parameter(w.point(), Some(*uv), 100) {
                    Some(uv) => (w.clone(), *s, uv),
                    None => {
                        let curve = edge.curve();
                        let (uv, s) = algo::surface::search_intersection_parameter(
                            fitted, *uv, &curve, *s, 100,
                        )
                        .ok_or_else(failed)?;
                        (Vertex::new(curve.subs(s)), s, uv)
                    }
                };
                points.push((w.clone(), uv));
                let piece = match edge.cut_with_parameter(&w, s) {
                    Some((front, _)) if edge.back() == vertex => front,
                    Some((_, back)) => back,
                    None => {
                        let extension =
                            extend_seam(shell, edge, vertex, (&w, s)).ok_or_else(failed)?;
                        let whole = extension.whole.clone();
                        extensions.borrow_mut().push(extension);
                        whole
                    }
                };
                pieces.push(Some(piece));
            }
            points.push((vertices[j][1].clone(), (u1, v_end)));
            let last = walk.edges.last().ok_or_else(failed)?;
            pieces.push(cuts.piece(last).ok_or_else(failed)?);
            for (edge, piece) in walk.edges.iter().zip(&pieces) {
                let canonical = piece.as_ref().map(|piece| {
                    if edge.orientation() {
                        piece.clone()
                    } else {
                        piece.inverse()
                    }
                });
                if let Some(previous) = end_pieces.insert(edge.id(), canonical.clone()) {
                    if previous != canonical {
                        return Err(failed().stage("trim_end_faces"));
                    }
                }
            }

            let blend = &blend_surfaces[k];
            if let ([], [(w0, uv0), (w1, uv1)], [Some(e0), Some(e1)]) =
                (&walk.faces[..], &points[..], &pieces[..])
            {
                cross[j] = vec![free_end_edge(blend, [(w0, *uv0, e0), (w1, *uv1, e1)])
                    .ok_or_else(|| failed().stage("trim_end_faces").selection(k))?];
            }
            for i in 0..m {
                let idx = walk.faces[i];
                let face_surface = shell[idx].oriented_surface();
                let ((w0, uv0), (w1, uv1)) = (&points[i], &points[i + 1]);
                let direction = w1.point() - w0.point();
                let der0 = cross_tangent(blend, *uv0, &face_surface, w0.point(), direction)
                    .ok_or_else(failed)?;
                let der1 = cross_tangent(blend, *uv1, &face_surface, w1.point(), direction)
                    .ok_or_else(failed)?;
                let piece = create_pcurve_edge((w0, *uv0, der0), (w1, *uv1, der1), blend.clone())
                    .ok_or_else(failed)?;
                let fillet_edge = if j == 0 {
                    piece.clone()
                } else {
                    piece.inverse()
                };
                piece.set_curve(
                    IntersectionCurve::new(face_surface, blend.clone(), piece.curve())
                        .to_same_geometry(),
                );
                end_edges
                    .entry(idx)
                    .or_default()
                    .push(fillet_edge.inverse());
                cross[j].push(piece);
            }
        }
        // Both ends may trim the same face, so close its gaps only after collecting both.
        for (idx, bridges) in end_edges {
            let mut used = vec![false; bridges.len()];
            let mut loops = Vec::new();
            for boundary in faces[idx].boundaries() {
                let kept: Vec<_> = boundary
                    .into_iter()
                    .filter_map(|edge| match end_pieces.get(&edge.id()) {
                        Some(piece) => piece.as_ref().map(|piece| {
                            if edge.orientation() {
                                piece.clone()
                            } else {
                                piece.inverse()
                            }
                        }),
                        None => Some(edge),
                    })
                    .collect();
                if kept.is_empty() {
                    return Err(failed().stage("trim_end_faces"));
                }
                let mut boundary = Wire::new();
                for index in 0..kept.len() {
                    boundary.push_back(kept[index].clone());
                    let (a, b) = (kept[index].back(), kept[(index + 1) % kept.len()].front());
                    if a != b {
                        let (i, edge) = bridges
                            .iter()
                            .enumerate()
                            .find(|(i, edge)| !used[*i] && edge.front() == a && edge.back() == b)
                            .ok_or_else(|| failed().stage("trim_end_faces"))?;
                        boundary.push_back(edge.clone());
                        used[i] = true;
                    }
                }
                loops.push(boundary);
            }
            if used.iter().any(|used| !used) {
                return Err(failed().stage("trim_end_faces"));
            }
            faces[idx] = Face::try_new(loops, faces[idx].oriented_surface())
                .map_err(|_| failed().stage("trim_end_faces"))?;
        }
    }

    split_extensions(&mut faces, extensions.into_inner())
        .ok_or_else(|| failed().stage("trim_end_faces"))?;

    let blends: Vec<Face<Point3, C, S>> = (0..n)
        .map(|k| {
            let collapsed = stops[k].as_ref().map(|stop| stop.shared);
            let contact = |side: usize| (collapsed != Some(side)).then(|| &contacts[k][side]);
            let boundary: Vec<_> = contact(0)
                .map(Edge::inverse)
                .into_iter()
                .chain(cross[k].iter().cloned())
                .chain(contact(1).cloned())
                .chain(cross[(k + 1) % nv].iter().rev().map(Edge::inverse))
                .collect();
            Face::try_new(vec![boundary.into()], blend_surfaces[k].clone()).map_err(|e| {
                Diagnostic::new(Code::InvalidOutputTopology, operation, "validate_output")
                    .selection(k)
                    .with_coded_source(e)
            })
        })
        .collect::<Result<_, _>>()?;

    faces.extend(blends);
    Ok(faces.into())
}

pub(super) struct TrimmedChain<C, S> {
    pub(super) faces: Vec<Face<Point3, C, S>>,
    pub(super) contacts: Vec<[Edge<Point3, C>; 2]>,
    pub(super) vertices: Vec<[Vertex<Point3>; 2]>,
    pub(super) cuts: Cuts<C>,
}

pub(super) fn trim_closed_chain<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    contact_curves: &[[C; 2]],
    beside: &[[isize; 2]],
    trim: impl Fn(&mut C, &Edge<Point3, C>, bool) -> Option<TrimmedContact<C>>,
) -> Option<TrimmedChain<C, S>>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
{
    let chain_index = wire.iter().enumerate().map(|(k, e)| (e.id(), k)).collect();
    let mut runs = shell
        .iter()
        .enumerate()
        .map(|(i, f)| find_runs(i, f, wire, &chain_index))
        .collect::<Option<Vec<_>>>()?
        .into_iter()
        .flatten()
        .collect::<Vec<_>>();
    let n = wire.len() as isize;
    for run in &mut runs {
        // The contacts beside edge `k`, in a closed chain also those counted past its ends.
        let on_face = |&k: &usize| {
            let beside =
                |i: isize| beside[i.rem_euclid(n) as usize][run.side] + i.div_euclid(n) * n;
            let contacts = (-n..2 * n).filter(|&i| beside(i) == k as isize);
            let mut contacts: Vec<_> = contacts.map(|i| i.rem_euclid(n) as usize).collect();
            if run.side == 1 {
                contacts.reverse();
            }
            contacts
        };
        run.chain = run.chain.iter().flat_map(on_face).collect();
        if run.chain.is_empty() {
            return None;
        }
    }
    let trimmed = trim_runs(shell, wire, &runs, contact_curves, true, |_, _| false, trim)?;
    (!wire.is_cyclic() || !has_consumed_edges(&trimmed)).then_some(trimmed)
}

pub(super) fn has_consumed_edges<C, S>(trimmed: &TrimmedChain<C, S>) -> bool {
    trimmed.cuts.pieces.values().any(Option::is_none)
}

/// Split a chamfer termination across the surviving supports of consumed neighbors.
///
/// Returns the edges across both ends, from side 0 to side 1. `ends` has those of an end on a free
/// boundary, where there is no support to follow, and nothing for the others.
pub(super) fn trim_consumed_chamfer_ends<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    trimmed: &mut TrimmedChain<C, S>,
    surfaces: &[S],
    mut ends: [Vec<Edge<Point3, C>>; 2],
    intersect_exit: impl Fn(&C, &S) -> Option<Option<Point3>>,
) -> Option<[Vec<Edge<Point3, C>>; 2]>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
{
    let n = wire.len();
    let mut bridges: HashMap<usize, Vec<Edge<Point3, C>>> = HashMap::new();
    for (which, j, k) in [(0, 0, 0), (1, n, n - 1)] {
        if !ends[which].is_empty() {
            continue;
        }
        let blend = &surfaces[k];
        let mut endpoints = Vec::new();
        for side in 0..2 {
            let face = shell.iter().position(|face| {
                face.edge_iter().any(|edge| {
                    edge.id() == wire[k].id()
                        && (edge.orientation() == wire[k].orientation()) == (side == 0)
                })
            })?;
            let vertex = &trimmed.vertices[j][side];
            let edge = shell[face]
                .edge_iter()
                .find(|edge| match trimmed.cuts.piece(edge) {
                    Some(Some(piece)) => piece.front() == vertex || piece.back() == vertex,
                    Some(None) => edge.front() == vertex || edge.back() == vertex,
                    None => false,
                })?;
            endpoints.push((face, edge));
        }
        let mut current = endpoints[0].0;
        let mut entry = endpoints[0].1.clone();
        let mut vertex = trimmed.vertices[j][0].clone();
        let target = &trimmed.vertices[j][1];
        let mut visited = Vec::new();
        for _ in 0..shell.len() {
            let next = shell.iter().enumerate().find_map(|(index, face)| {
                (index != current && face.edge_iter().any(|e| e.id() == entry.id()))
                    .then_some(index)
            })?;
            if next == endpoints[1].0
                || visited.contains(&next)
                || shell[next]
                    .edge_iter()
                    .any(|edge| wire.iter().any(|selected| edge.id() == selected.id()))
            {
                return None;
            }
            visited.push(next);
            let face = &shell[next];
            let reaches_target = face
                .edge_iter()
                .any(|edge| edge.id() == endpoints[1].1.id());
            let mut intersections = Vec::new();
            for edge in face.edge_iter() {
                if edge.id() == entry.id() || trimmed.cuts.pieces.contains_key(&edge.id()) {
                    continue;
                }
                let Some(point) = intersect_exit(&edge.oriented_curve(), blend)? else {
                    continue;
                };
                let end = if point.near(&edge.front().point()) {
                    edge.front().clone()
                } else if point.near(&edge.back().point()) {
                    edge.back().clone()
                } else {
                    Vertex::new(point)
                };
                if end == vertex || (reaches_target && &end == target) {
                    continue;
                }
                intersections.push((edge, end));
            }
            let (exit, end) = if reaches_target {
                if !intersections.is_empty() {
                    return None;
                }
                (None, target.clone())
            } else {
                if intersections.len() != 1 {
                    return None;
                }
                let (edge, end) = intersections.pop()?;
                let piece = if (j == 0 && &end == edge.front()) || (j == n && &end == edge.back()) {
                    None
                } else if (j == 0 && &end == edge.back()) || (j == n && &end == edge.front()) {
                    Some(edge.clone())
                } else {
                    // `end` is on the edge, so the search needs no second derivative, which is
                    // meaningless where an imported curve ends in a span of rounding size.
                    let (curve, point) = (edge.curve(), end.point());
                    let hint = algo::curve::presearch(&curve, point, curve.range_tuple(), 50);
                    let t = algo::curve::search_parameter(&curve, point, hint, 100)?;
                    let (front, back) = edge.cut_with_parameter(&end, t)?;
                    Some(if j == 0 { front } else { back })
                };
                trimmed.cuts.insert(&edge, piece)?;
                (Some(edge), end)
            };
            let surface = face.oriented_surface();
            let edge = transverse_section(&surface, blend, [&vertex, &end])?;
            bridges.entry(next).or_default().push(if j == 0 {
                edge.inverse()
            } else {
                edge.clone()
            });
            ends[which].push(edge);
            if reaches_target {
                break;
            }
            current = next;
            entry = exit?;
            vertex = end;
        }
        if ends[which].last()?.back() != target {
            return None;
        }
    }
    for (index, bridges) in bridges {
        let mut used = vec![false; bridges.len()];
        let mut loops = Vec::new();
        for boundary in shell[index].boundaries() {
            let pieces: Vec<_> = boundary
                .into_iter()
                .filter_map(|edge| trimmed.cuts.piece(&edge).unwrap_or(Some(edge)))
                .collect();
            if pieces.is_empty() {
                return None;
            }
            let mut boundary = Wire::new();
            for i in 0..pieces.len() {
                boundary.push_back(pieces[i].clone());
                let (a, b) = (pieces[i].back(), pieces[(i + 1) % pieces.len()].front());
                if a != b {
                    let (i, edge) = bridges
                        .iter()
                        .enumerate()
                        .find(|(i, edge)| !used[*i] && edge.front() == a && edge.back() == b)?;
                    used[i] = true;
                    boundary.push_back(edge.clone());
                }
            }
            loops.push(boundary);
        }
        if used.iter().any(|used| !used) {
            return None;
        }
        trimmed.faces[index] = Face::try_new(loops, shell[index].oriented_surface()).ok()?;
    }
    Some(ends)
}

fn trim_run_end<C: FilletedCurve<S>, S>(
    curve: &mut C,
    boundary: &Wire<Point3, C>,
    start: usize,
    at_start: bool,
    walk_limit: usize,
    cuts: &mut Cuts<C>,
    trim: &impl Fn(&mut C, &Edge<Point3, C>, bool) -> Option<TrimmedContact<C>>,
) -> Option<TrimmedContact<C>> {
    let mut candidate = curve.clone();
    if let Some(result) = trim(&mut candidate, &boundary[start], at_start) {
        *curve = candidate;
        return Some(result);
    }
    if walk_limit == 0 {
        return None;
    }
    // Follow the boundary away from the selected run; never extrapolate a consumed edge.
    for offset in 1..walk_limit {
        let index = if at_start {
            (start + boundary.len() - offset) % boundary.len()
        } else {
            (start + offset) % boundary.len()
        };
        let edge = &boundary[index];
        let mut candidate = curve.clone();
        if let Some((piece, vertex)) = trim_contact_edge(&mut candidate, edge, at_start) {
            for previous in 1..offset {
                let index = if at_start {
                    (start + boundary.len() - previous) % boundary.len()
                } else {
                    (start + previous) % boundary.len()
                };
                cuts.insert(&boundary[index], None)?;
            }
            cuts.insert(edge, piece)?;
            *curve = candidate;
            return Some((None, vertex));
        }
    }
    None
}

fn trim_runs<C, S>(
    shell: &Shell<Point3, C, S>,
    wire: &Wire<Point3, C>,
    runs: &[Run],
    contact_curves: &[[C; 2]],
    walk_terminals: bool,
    is_point: impl Fn(usize, usize) -> bool,
    trim: impl Fn(&mut C, &Edge<Point3, C>, bool) -> Option<TrimmedContact<C>>,
) -> Option<TrimmedChain<C, S>>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
{
    let n = wire.len();
    let nv = if wire.is_cyclic() { n } else { n + 1 };
    let boundaries: Vec<_> = shell.iter().map(|face| face.boundaries()).collect();
    let mut cuts = Cuts {
        vertices: vec![[None, None]; nv],
        pieces: HashMap::new(),
    };
    let mut contacts: Vec<[Option<Edge<Point3, C>>; 2]> = vec![[None, None]; n];
    let mut faces: Vec<Face<Point3, C, S>> = shell.iter().cloned().collect();
    // Loops touched by runs, as a replacement list per original edge index.
    let mut new_loops: HashMap<(usize, usize), LoopReplacement<C>> = HashMap::new();

    // An edge that leaves the chain and reaches it again is cut at both ends from the face that has
    // no other one, before the face behind it.
    let enclosed = |run: &&Run| boundaries[run.face][run.boundary].len() == run.edges + 1;
    let (first, rest): (Vec<_>, Vec<_>) = runs.iter().partition(enclosed);
    for run in first.into_iter().chain(rest) {
        let side = run.side;
        let boundary = &boundaries[run.face][run.boundary];
        let len = boundary.len();
        let m = run.edges;
        let last = run.chain.len() - 1;
        let whole = run.whole(len);
        if !whole && len < m + 1 {
            return None;
        }
        let mut curves: Vec<C> = run
            .chain
            .iter()
            .map(|&k| match side {
                0 => contact_curves[k][0].clone(),
                _ => contact_curves[k][1].inverse(),
            })
            .collect();
        let (start_vertex, end_vertex) = run.ends(nv);

        let mut piece_prev = None;
        let mut piece_next = None;
        let ends = [start_vertex, end_vertex].map(|j| cuts.vertices[j][side].clone());
        if let (true, [Some(start), Some(end)]) = (!whole && len == m + 1, &ends) {
            // The face behind the only other edge has cut it at both ends.
            trim_to_point(&mut curves[0], start.point(), true)?;
            trim_to_point(&mut curves[last], end.point(), false)?;
            piece_prev = Some(cuts.piece(&boundary[(run.start + len - 1) % len])?);
        } else if !whole && len == m + 1 {
            if ends.iter().any(Option::is_some) {
                return None;
            }
            let adjacent = &boundary[(run.start + len - 1) % len];
            let (before, start) = trim(&mut curves[0], adjacent, true)?;
            let (_, end) = trim(&mut curves[last], adjacent, false)?;
            let before = before?;
            let middle = if before.front() == &end {
                before
            } else {
                let parameter = before
                    .curve()
                    .search_nearest_parameter(end.point(), None, 100)?;
                before.cut_with_parameter(&end, parameter)?.1
            };
            cuts.insert(adjacent, Some(middle.clone()))?;
            cuts.vertices[start_vertex][side] = Some(start);
            cuts.vertices[end_vertex][side] = Some(end);
            piece_prev = Some(Some(middle));
        } else if !whole {
            let prev = &boundary[(run.start + len - 1) % len];
            let next = &boundary[(run.start + m) % len];
            piece_prev = Some(match cuts.vertices[start_vertex][side].clone() {
                Some(vertex) => {
                    let piece = cuts.piece(prev)?;
                    if piece.as_ref().is_some_and(|piece| piece.back() != &vertex) {
                        return None;
                    }
                    trim_to_point(&mut curves[0], vertex.point(), true)?;
                    piece
                }
                None => {
                    let (piece, vertex) = trim_run_end(
                        &mut curves[0],
                        boundary,
                        (run.start + len - 1) % len,
                        true,
                        if walk_terminals && !wire.is_cyclic() && [0, n].contains(&start_vertex) {
                            len - m
                        } else {
                            0
                        },
                        &mut cuts,
                        &trim,
                    )?;
                    cuts.insert(prev, piece.clone())?;
                    cuts.vertices[start_vertex][side] = Some(vertex);
                    piece
                }
            });
            piece_next = Some(match cuts.vertices[end_vertex][side].clone() {
                Some(vertex) => {
                    let piece = cuts.piece(next)?;
                    if piece.as_ref().is_some_and(|piece| piece.front() != &vertex) {
                        return None;
                    }
                    trim_to_point(&mut curves[last], vertex.point(), false)?;
                    piece
                }
                None => {
                    let (piece, vertex) = trim_run_end(
                        &mut curves[last],
                        boundary,
                        (run.start + m) % len,
                        false,
                        if walk_terminals && !wire.is_cyclic() && [0, n].contains(&end_vertex) {
                            len - m
                        } else {
                            0
                        },
                        &mut cuts,
                        &trim,
                    )?;
                    cuts.insert(next, piece.clone())?;
                    cuts.vertices[end_vertex][side] = Some(vertex);
                    piece
                }
            });
        }
        // Interior junctions of the run.
        let junctions = if whole { last + 1 } else { last };
        for i in 0..junctions {
            let (c0, c1) = (&curves[i], &curves[(i + 1) % (last + 1)]);
            let p0 = c0.subs(c0.range_tuple().1);
            let p1 = c1.subs(c1.range_tuple().0);
            let j = match side {
                0 => (run.chain[i] + 1) % nv,
                _ => run.chain[i],
            };
            if !p0.near(&p1) {
                return None;
            }
            if cuts.vertices[j][side]
                .replace(Vertex::new(p0.midpoint(p1)))
                .is_some()
            {
                return None;
            }
        }

        for &k in run.chain.iter().filter(|&&k| is_point(k, side)) {
            cuts.vertices[(k + 1) % nv][side] = cuts.vertices[k][side].clone();
        }

        let vertex_at = |i: usize, at_start: bool| -> Vertex<Point3> {
            let k = run.chain[i];
            let j = match (side, at_start) {
                (0, true) | (1, false) => k,
                _ => (k + 1) % nv,
            };
            cuts.vertices[j][side].clone().unwrap()
        };
        let mut loop_edges = Vec::with_capacity(curves.len());
        for (i, curve) in curves.into_iter().enumerate() {
            let k = run.chain[i];
            // A collapsing contact can meet one existing vertex with both ends.
            let (a, b) = (vertex_at(i, true), vertex_at(i, false));
            if is_point(k, side) {
                contacts[k][side] = Some(Edge::new_unchecked(&a, &b, curve));
                continue;
            }
            let (contact, loop_edge) = match side {
                0 => {
                    let edge = Edge::try_new(&a, &b, curve).ok()?;
                    (edge.clone(), edge)
                }
                _ => {
                    let edge = Edge::try_new(&b, &a, curve.inverse()).ok()?;
                    (edge.clone(), edge.inverse())
                }
            };
            contacts[k][side] = Some(contact);
            loop_edges.push(loop_edge);
        }

        let replacement = new_loops
            .entry((run.face, run.boundary))
            .or_insert_with(|| vec![None; len]);
        // Two runs of one boundary can meet the same edge between them.
        let mut set = |idx: usize, edges: Vec<Edge<Point3, C>>| -> Option<()> {
            let slot = &mut replacement[idx % len];
            if slot.as_ref().is_some_and(|set| *set != edges) {
                return None;
            }
            *slot = Some(edges);
            Some(())
        };
        if let Some(piece) = piece_prev {
            set(run.start + len - 1, piece.into_iter().collect())?;
        }
        set(run.start, loop_edges)?;
        for i in 1..m {
            set(run.start + i, Vec::new())?;
        }
        if let Some(piece) = piece_next {
            set(run.start + m, piece.into_iter().collect())?;
        }
    }

    for ((face_idx, boundary_idx), replacement) in new_loops {
        let mut loops = faces[face_idx].boundaries();
        loops[boundary_idx] = replacement
            .into_iter()
            .enumerate()
            .flat_map(|(idx, edges)| {
                edges.unwrap_or_else(|| {
                    let edge = &boundaries[face_idx][boundary_idx][idx];
                    cuts.piece(edge)
                        .unwrap_or_else(|| Some(edge.clone()))
                        .into_iter()
                        .collect()
                })
            })
            .collect();
        faces[face_idx] = Face::try_new(loops, shell[face_idx].oriented_surface()).ok()?;
    }

    let contacts: Vec<[Edge<Point3, C>; 2]> = contacts
        .into_iter()
        .map(|[c0, c1]| Some([c0?, c1?]))
        .collect::<Option<_>>()?;
    let vertices: Vec<[Vertex<Point3>; 2]> = cuts
        .vertices
        .iter()
        .map(|[v0, v1]| Some([v0.clone()?, v1.clone()?]))
        .collect::<Option<_>>()?;
    Some(TrimmedChain {
        faces,
        contacts,
        vertices,
        cuts,
    })
}

/// The oriented curve of an edge next to the chain and the parameter of its end at `vertex`.
fn adjacent_hint<C: ParametricCurve3D + BoundedCurve + Invertible>(
    edge: &Edge<Point3, C>,
    vertex: &Vertex<Point3>,
) -> (C, f64) {
    let curve = edge.oriented_curve();
    let (t0, t1) = curve.range_tuple();
    let hint = if edge.back() == vertex {
        t1 - (t1 - t0) * 0.05
    } else {
        t0 + (t1 - t0) * 0.05
    };
    (curve, hint)
}

/// The faces around an end vertex of an open chain between the two side faces, the edges crossed
/// walking from side 0 to side 1, and where the fillet meets the edges between those faces.
struct EndWalk<C> {
    faces: Vec<usize>,
    edges: Vec<Edge<Point3, C>>,
    /// per edge between two faces: the crossing vertex, its parameter on the edge's curve and
    /// its parameters on the fillet
    crossings: Vec<(Vertex<Point3>, f64, (f64, f64))>,
}

/// Walks the faces around `vertex` from side 0, leaving through `edge0`, until side 1 is reached,
/// which must happen through `edge1`. There are no faces to walk where both edges are free.
fn walk_around_vertex<C: Clone, S>(
    shell: &Shell<Point3, C, S>,
    sides: [usize; 2],
    vertex: &Vertex<Point3>,
    edge0: Edge<Point3, C>,
    edge1: &Edge<Point3, C>,
) -> Option<EndWalk<C>> {
    let mut faces = Vec::new();
    let mut edges = vec![edge0];
    let mut current = sides[0];
    for _ in 0..shell.len() {
        let edge_id = edges.last()?.id();
        let next = (0..shell.len())
            .find(|&idx| idx != current && shell[idx].edge_iter().any(|e| e.id() == edge_id));
        let Some(next) = next else {
            let free = [edges.first()?, edge1];
            return ends_on_boundary(shell, sides, vertex, free).then(|| EndWalk {
                edges: free.map(Edge::clone).to_vec(),
                faces,
                crossings: Vec::new(),
            });
        };
        if next == sides[1] {
            let crossings = Vec::new();
            return (edge_id == edge1.id()).then_some(EndWalk {
                faces,
                edges,
                crossings,
            });
        }
        let other = shell[next]
            .edge_iter()
            .find(|e| e.id() != edge_id && (e.front() == vertex || e.back() == vertex))?;
        faces.push(next);
        edges.push(other);
        current = next;
    }
    None
}

/// Tangent of the intersection of `blend` and `surface` at `point`, pointing along `direction`.
fn cross_tangent<S>(
    blend: &S,
    (u, v): (f64, f64),
    surface: &S,
    point: Point3,
    direction: Vector3,
) -> Option<Vector3>
where
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
{
    let (s, t) = surface.search_parameter(point, None, 100)?;
    let normal = blend.normal(u, v);
    let mut tangent = normal.cross(surface.normal(s, t));
    if tangent.so_small() {
        // At a tangent endpoint the chord chooses the intersection branch entering the face.
        tangent = direction - normal * direction.dot(normal);
    }
    Some(if tangent.dot(direction) >= 0.0 {
        tangent
    } else {
        -tangent
    })
}

/// The edge between two vertices in which `surface` crosses `other`, found in the parameters of
/// `other`. Returns `None` if they touch or lose each other on the way.
pub(super) fn transverse_section<C, S>(
    surface: &S,
    other: &S,
    [front, back]: [&Vertex<Point3>; 2],
) -> Option<Edge<Point3, C>>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C> + SearchNearestParameter<D2, Point = Point3>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
{
    let uv0 = other.search_parameter(front.point(), None, 100)?;
    let uv1 = other.search_parameter(back.point(), None, 100)?;
    let direction = back.point() - front.point();
    let der0 = cross_tangent(other, uv0, surface, front.point(), direction)?;
    let der1 = cross_tangent(other, uv1, surface, back.point(), direction)?;
    let edge = create_pcurve_edge((front, uv0, der0), (back, uv1, der1), other.clone())?;
    let intersection = IntersectionCurve::new(surface.clone(), other.clone(), edge.curve());
    let (a, b) = intersection.range_tuple();
    for i in 0..=32 {
        let t = a + (b - a) * i as f64 / 32.;
        let (point, uv0, uv1) = intersection.search_triple(t, 100)?;
        let normal = intersection.surface0().normal(uv0.x, uv0.y);
        let transverse = normal.cross(other.normal(uv1.x, uv1.y)).magnitude2();
        if !transverse.is_finite()
            || transverse <= TOLERANCE2
            || (i == 0 && !point.near(&front.point()))
            || (i == 32 && !point.near(&back.point()))
        {
            return None;
        }
    }
    edge.set_curve(intersection.to_same_geometry());
    Some(edge)
}

/// The crease between two rounds, from the common support to the edge between their other supports.
fn crease<C, S>(
    vertices: [&Vertex<Point3>; 2],
    [before, after]: [&S; 2],
) -> Option<Edge<Point3, C>>
where
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3> + Clone,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
    IntersectionCurve<C, S, S>: ToSameGeometry<C>,
    C: ParametricCurve3D + BoundedCurve,
{
    let points = vertices.map(|vertex| vertex.point());
    let direction = points[1] - points[0];
    let mut ends = [None; 2];
    for (end, &point) in ends.iter_mut().zip(&points) {
        let uv = before.search_parameter(point, None, 100)?;
        let tangent = cross_tangent(before, uv, after, point, direction)?;
        *end = Some((uv, tangent));
    }
    let [Some(start), Some(end)] = ends else {
        return None;
    };
    let trace = |start: ((f64, f64), Vector3), end: ((f64, f64), Vector3)| {
        let [a, b] = vertices;
        let edge: Edge<Point3, C> =
            create_pcurve_edge((a, start.0, start.1), (b, end.0, end.1), before.clone())?;
        let curve = IntersectionCurve::new(after.clone(), before.clone(), edge.curve());
        edge.set_curve(curve.to_same_geometry());
        Some(edge)
    };
    // Both rounds touch the common support at one end, so their normals do not give the direction
    // of the crease there. Its points do.
    let curve = trace(start, end)?.curve();
    let (a, b) = curve.range_tuple();
    let h = (b - a) / 64.;
    let slope = |t: f64, h: f64| {
        let [p, q, r] = [t, t + h, t + 2. * h].map(|t| curve.try_subs(t));
        let (p, q, r) = (p?, q?, r?);
        Some(((q - p) * 4. - (r - p)) / (2. * h))
    };
    trace((start.0, slope(a, h)?), (end.0, slope(b, -h)?))
}

/// The end of two rounds at the ball that touches a third one along an arc and stands still there.
struct StandingBall<C, S> {
    surface: S,
    /// Along the chain. The contact with the support shared by the two rounds is a point.
    contacts: [C; 2],
    shared: usize,
}

impl<C, S> StandingBall<C, S>
where
    S: ParametricSurface3D + Invertible,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    fn new(
        ends: [ContactCircle; 2],
        supports: [&S; 2],
        sphere: &dyn Fn(Point3, f64, Vector3) -> S,
    ) -> Option<Self> {
        let [a, b] = ends.map(|end| [end.contact_point0(), end.contact_point1()]);
        let shared = (0..2).find(|&side| a[side].point.near(&b[side].point))?;
        let center = ends[0].center();
        if !center.near(&ends[1].center()) {
            return None;
        }
        let point = a[shared].point;
        let (p, q) = (a[1 - shared].point - center, b[1 - shared].point - center);
        let radius = p.magnitude();
        let half = (p + q) / 2.;
        // The arc about the center from `p` to `q`, less than half a turn.
        let weight = half.magnitude() / radius;
        let control = |v: Vector3, w: f64| (v * w + center.to_vec() * w).extend(w);
        let arc = |points: Vec<Vector4>| -> C {
            let knots = KnotVec::bezier_knot(points.len() - 1);
            NurbsCurve::new(BSplineCurve::new(knots, points)).to_same_geometry()
        };
        let long = arc(vec![
            control(p, 1.),
            control(half / (weight * weight), weight),
            control(q, 1.),
        ]);
        let still = arc(vec![point.to_homogeneous(); 2]);
        let mut surface = sphere(center, radius, p + q + (point - center));
        let uv = a[shared].uv;
        if supports[shared].normal(uv.x, uv.y).dot(point - center) < 0. {
            surface.invert();
        }
        Some(Self {
            surface,
            contacts: if shared == 0 {
                [still, long]
            } else {
                [long, still]
            },
            shared,
        })
    }
}

pub(super) type TrimmedContact<C> = (Option<Edge<Point3, C>>, Vertex<Point3>);

fn intersect_rolling_fillet<C, S, R, E>(
    surface: &RbfSurface<C, S, S, R>,
    (u, v): (f64, f64),
    curve: &E,
    t: f64,
) -> Option<((f64, f64), f64)>
where
    C: ParametricCurve3D,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
    R: ScalarFunctionD1,
    E: ParametricCurve3D,
{
    let mut parameters = Vector3::new(u, v, t);
    for _ in 0..=100 {
        if !parameters.is_finite() {
            return None;
        }
        let Vector3 { x: u, y: v, z: t } = parameters;
        // A Newton step can leave the part of the guide where rolling contacts exist.
        let circle = surface.contact_circle(v)?;
        let residual = circle.subs(u) - curve.subs(t);
        let jacobian = Matrix3::from_cols(circle.der(u), surface.vder(u, v), -curve.der(t));
        let next = parameters - jacobian.invert()? * residual;
        if next.near2(&parameters) {
            return residual.so_small().then_some(((u, v), t));
        }
        parameters = next;
    }
    None
}

/// Finds where the contact on side 0 or 1 of a rolling fillet crosses the `surface` of a face at
/// the end of its guide.
fn intersect_contact<C, S, R>(
    rbf: &RbfSurface<C, S, S, R>,
    side: f64,
    surface: &S,
    end: Point3,
) -> Option<f64>
where
    C: ParametricCurve3D + BoundedCurve,
    S: ParametricSurface3D + SearchParameter<D2, Point = Point3>,
    R: ScalarFunctionD1,
{
    let (a, b) = rbf.edge_curve().range_tuple();
    let (u, v) = surface.search_parameter(end, None, 100)?;
    let mut parameters = Vector3::new(u, v, (a + b) / 2.);
    let mut contact = rbf.contact_circle(parameters.z)?.subs(side);
    for _ in 0..=100 {
        let Vector3 { x: u, y: v, z: t } = parameters;
        let residual = surface.subs(u, v) - contact;
        let jacobian =
            Matrix3::from_cols(surface.uder(u, v), surface.vder(u, v), -rbf.vder(side, t));
        let mut step = jacobian.invert()? * residual;
        // The ball may not fit near the end of the guide.
        let circle = (0..16).find_map(|_| {
            let circle = rbf.contact_circle(t - step.z);
            if circle.is_none() {
                step /= 2.;
            }
            circle
        });
        contact = circle?.subs(side);
        let next = parameters - step;
        if next.near2(&parameters) {
            return (residual.so_small() && a <= t && t <= b).then_some(t);
        }
        parameters = next;
    }
    None
}

pub(super) fn trim_extended_contact_edge<C, S>(
    curve: &mut C,
    edge: &Edge<Point3, C>,
    at_start: bool,
) -> Option<TrimmedContact<C>>
where
    C: FilletedCurve<S> + TryInto<Line<Point3>>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    let mut trimmed = curve.clone();
    if let Some(result) = trim_contact_edge(&mut trimmed, edge, at_start) {
        *curve = trimmed;
        return Some(result);
    }
    let line: Line<Point3> = edge.curve().try_into().ok()?;
    let axis = line.1 - line.0;
    let length2 = axis.magnitude2();
    if !length2.is_finite() || length2 <= TOLERANCE2 {
        return None;
    }
    let range = curve.range_tuple();
    let mut bounds = (0.0_f64, 1.0_f64);
    // Only the end next to the chain may extend; contact evaluations remain inside their trim.
    for i in 0..=16 {
        let point = curve.subs(range.0 + (range.1 - range.0) * i as f64 / 16.);
        let s = (point - line.0).dot(axis) / length2;
        if !s.is_finite() {
            return None;
        }
        if edge.orientation() == at_start {
            bounds.1 = bounds.1.max(s);
        } else {
            bounds.0 = bounds.0.min(s);
        }
    }
    if bounds == (0., 1.) {
        return None;
    }
    let hint = if at_start { range.0 } else { range.1 };
    let end = if edge.orientation() == at_start {
        1.
    } else {
        0.
    };
    let (t, s) = intersect_samples(
        range,
        bounds,
        (hint, end),
        |t| Some(curve.subs(t)),
        |s| Some(line.subs(s)),
        |t| Some(curve.der(t)),
        |_| Some(axis),
    )?;
    if (0. ..=1.).contains(&s) {
        return None;
    }
    let vertex = Vertex::new(curve.subs(t).midpoint(line.subs(s)));
    trim_contact_parameter(curve, t, at_start)?;
    let (front, back) = if at_start {
        (edge.front(), &vertex)
    } else {
        (&vertex, edge.back())
    };
    let extended = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(1),
        vec![
            front.point().to_homogeneous(),
            back.point().to_homogeneous(),
        ],
    ));
    Some((
        Some(Edge::new(front, back, extended.to_same_geometry())),
        vertex,
    ))
}

/// An edge continued beyond its vertex, in one piece while the faces around it are trimmed.
pub(super) struct Extension<C> {
    pub(super) whole: Edge<Point3, C>,
    /// The original edge and the part beyond the vertex, along `whole`.
    pub(super) pieces: [Edge<Point3, C>; 2],
}

/// Divides the extended edges at the vertices they were continued from.
pub(super) fn split_extensions<'a, C: Clone + 'a, S: Clone + Invertible + 'a>(
    faces: impl IntoIterator<Item = &'a mut Face<Point3, C, S>>,
    extensions: Vec<Extension<C>>,
) -> Option<()> {
    for face in faces {
        for Extension { whole, pieces } in &extensions {
            if !face.edge_iter().any(|edge| edge.id() == whole.id()) {
                continue;
            }
            let split = |edge: Edge<Point3, C>| {
                let [a, b] = pieces.clone();
                match edge.id() == whole.id() {
                    false => vec![edge],
                    true if edge.orientation() == whole.orientation() => vec![a, b],
                    true => vec![b.inverse(), a.inverse()],
                }
            };
            let boundaries = face.boundaries().into_iter();
            let loops = boundaries.map(|wire| wire.into_iter().flat_map(split).collect());
            *face = Face::try_new(loops.collect(), face.oriented_surface()).ok()?;
        }
    }
    Some(())
}

/// Meets a contact with the continuation of `edge` beyond its end at the chain. The end faces keep
/// their surfaces there, so the continuation has to lie on both supports of the edge.
fn extend_past_vertex<C, S>(
    shell: &Shell<Point3, C, S>,
    curve: &mut C,
    edge: &Edge<Point3, C>,
    at_start: bool,
) -> Option<(Extension<C>, Vertex<Point3>)>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    let adjacent = edge.oriented_curve();
    let (a, b) = adjacent.range_tuple();
    let (far, near) = if at_start { (a, b) } else { (b, a) };
    let bounds = (near.min(2. * near - far), near.max(2. * near - far));
    let range = curve.range_tuple();
    let hint = if at_start { range.0 } else { range.1 };
    let (t, end) = intersect_samples(
        range,
        bounds,
        (hint, near),
        |t| curve.try_subs(t),
        |s| adjacent.try_subs(s),
        |t| Some(curve.der(t)),
        |s| Some(adjacent.der(s)),
    )?;
    let vertex = Vertex::new(curve.subs(t).midpoint(adjacent.subs(end)));
    let beyond = conic_arc(&adjacent, near, end)?;
    let mut supports = shell
        .iter()
        .filter(|face| face.edge_iter().any(|e| e.id() == edge.id()))
        .map(|face| face.surface());
    if !supports.all(|surface| {
        (1..=16).all(|i| {
            let point = beyond.subs(i as f64 / 16.);
            surface.search_parameter(point, None, 100).is_some()
        })
    }) {
        return None;
    }
    trim_contact_parameter(curve, t, at_start)?;
    let whole = conic_arc(&adjacent, far, end)?.to_same_geometry();
    let beyond = beyond.to_same_geometry();
    let extension = if at_start {
        Extension {
            whole: Edge::new(edge.front(), &vertex, whole),
            pieces: [edge.clone(), Edge::new(edge.back(), &vertex, beyond)],
        }
    } else {
        Extension {
            whole: Edge::new(&vertex, edge.back(), whole.inverse()),
            pieces: [
                Edge::new(&vertex, edge.front(), beyond.inverse()),
                edge.clone(),
            ],
        }
    };
    Some((extension, vertex))
}

/// Meets a contact with a second line in which the faces of `edge` cross, from the vertex of the
/// chain. A cone and a plane through its axis have one on either side of the apex.
fn extend_from_vertex<C, S>(
    shell: &Shell<Point3, C, S>,
    curve: &mut C,
    edge: &Edge<Point3, C>,
    at_start: bool,
) -> Option<(Extension<C>, Vertex<Point3>)>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
{
    let vertex = if at_start { edge.back() } else { edge.front() };
    let supports: Vec<S> = shell
        .iter()
        .filter(|face| face.edge_iter().any(|e| e.id() == edge.id()))
        .map(|face| face.surface())
        .collect();
    let range = curve.range_tuple();
    let hint = if at_start { range.0 } else { range.1 };
    let (t, end, line) = supports.iter().find_map(|surface| {
        let uv = surface.search_parameter(vertex.point(), None, 100)?;
        let (_, t) = algo::surface::search_intersection_parameter(surface, uv, curve, hint, 100)?;
        let end = curve.subs(t);
        let line = Line(vertex.point(), end);
        let mut stations = (1..=16).map(|i| line.subs(i as f64 / 16.));
        stations
            .all(|p| {
                let mut on = supports.iter().map(|s| s.search_parameter(p, None, 100));
                on.all(|uv| uv.is_some())
            })
            .then_some((t, end, line))
    })?;
    if end.near(&vertex.point()) {
        return None;
    }
    trim_contact_parameter(curve, t, at_start)?;
    let end = Vertex::new(end);
    let points = [line.0, line.1].map(|p| p.to_homogeneous()).to_vec();
    let beyond = NurbsCurve::new(BSplineCurve::new(KnotVec::bezier_knot(1), points));
    let beyond = Edge::new(vertex, &end, beyond.to_same_geometry());
    let curve = edge.oriented_curve();
    let extension = if at_start {
        Extension {
            whole: Edge::new_unchecked(edge.front(), &end, curve),
            pieces: [edge.clone(), beyond],
        }
    } else {
        Extension {
            whole: Edge::new_unchecked(&end, edge.back(), curve),
            pieces: [beyond.inverse(), edge.clone()],
        }
    };
    Some((extension, end))
}

/// Continues an edge between two faces of one surface beyond its end at `vertex` to `w`, which lies
/// at `parameter` on the curve of the edge. Any curve on the surface separates the faces there.
fn extend_seam<C, S>(
    shell: &Shell<Point3, C, S>,
    edge: &Edge<Point3, C>,
    vertex: &Vertex<Point3>,
    (w, parameter): (&Vertex<Point3>, f64),
) -> Option<Extension<C>>
where
    C: FilletedCurve<S>,
    S: FilletedSurface<C>,
    PCurve<BSplineCurve<Point2>, S>: ToSameGeometry<C>,
{
    let (a, b) = edge.curve().range_tuple();
    let end = if edge.absolute_front() == vertex {
        a
    } else {
        b
    };
    if (parameter - end) * (end - (a + b) / 2.) <= 0. {
        return None;
    }
    let mut supports = shell
        .iter()
        .filter(|face| face.edge_iter().any(|e| e.id() == edge.id()))
        .map(|face| face.surface());
    let surface = supports.next()?;
    let (u0, v0) = surface.search_parameter(vertex.point(), None, 100)?;
    let (u1, v1) = surface.search_parameter(w.point(), Some((u0, v0)), 100)?;
    let line = BSplineCurve::from(Line(Point2::new(u0, v0), Point2::new(u1, v1)));
    let beyond = PCurve::new(line, surface);
    if !supports.all(|other| {
        (0..=16).all(|i| {
            let point = beyond.subs(i as f64 / 16.);
            other.search_parameter(point, None, 100).is_some()
        })
    }) {
        return None;
    }
    let beyond = Edge::new(vertex, w, beyond.to_same_geometry());
    let curve = edge.oriented_curve();
    Some(if edge.back() == vertex {
        Extension {
            whole: Edge::new_unchecked(edge.front(), w, curve),
            pieces: [edge.clone(), beyond],
        }
    } else {
        Extension {
            whole: Edge::new_unchecked(w, edge.back(), curve),
            pieces: [beyond.inverse(), edge.clone()],
        }
    })
}

/// The arc of `curve` from `a` to `b`, less than half a turn, for a line or a conic evaluated at
/// an affine image of its angle. Other curves give an arc that leaves them.
fn conic_arc(curve: &impl ParametricCurve3D, a: f64, b: f64) -> Option<NurbsCurve<Vector4>> {
    let [p, middle, q] = [a, (a + b) / 2., b].map(|t| curve.try_subs(t));
    let (p, middle, q) = (p?, middle?, q?);
    let (u, v) = (curve.der(a), curve.der(b));
    let (chord, turn) = (q - p, u.cross(v));
    let points = if turn.magnitude() <= TOLERANCE * u.magnitude() * v.magnitude() {
        vec![p.to_homogeneous(), q.to_homogeneous()]
    } else {
        let apex = p + u * (chord.cross(v).dot(turn) / turn.magnitude2());
        let weight = (middle - p.midpoint(q)).magnitude() / (apex - middle).magnitude();
        if !weight.is_finite() || (apex - p).dot(u) * (b - a) <= 0. {
            return None;
        }
        vec![
            p.to_homogeneous(),
            apex.to_homogeneous() * weight,
            q.to_homogeneous(),
        ]
    };
    let knots = KnotVec::bezier_knot(points.len() - 1);
    Some(NurbsCurve::new(BSplineCurve::new(knots, points)))
}

pub(super) fn trim_contact_edge<C: FilletedCurve<S>, S>(
    curve: &mut C,
    edge: &Edge<Point3, C>,
    at_start: bool,
) -> Option<TrimmedContact<C>> {
    let adjacent = edge.curve();
    let (a, b) = adjacent.range_tuple();
    let adjacent_hint = if edge.orientation() == at_start { b } else { a };
    let range = curve.range_tuple();
    let hint = if at_start { range.0 } else { range.1 };
    let (t, s) = intersect_trimmed_curves(curve, &adjacent, (hint, adjacent_hint))?;
    let p = curve.subs(t).midpoint(adjacent.subs(s));
    let vertex = if p.near(&edge.front().point()) {
        edge.front().clone()
    } else if p.near(&edge.back().point()) {
        edge.back().clone()
    } else {
        Vertex::new(p)
    };
    trim_contact_parameter(curve, t, at_start)?;
    let piece = if at_start {
        if &vertex == edge.front() {
            None
        } else if &vertex == edge.back() {
            Some(edge.clone())
        } else {
            Some(edge.cut_with_parameter(&vertex, s)?.0)
        }
    } else if &vertex == edge.back() {
        None
    } else if &vertex == edge.front() {
        Some(edge.clone())
    } else {
        Some(edge.cut_with_parameter(&vertex, s)?.1)
    };
    Some((piece, vertex))
}

fn intersect_trimmed_curves<C: ParametricCurve3D + BoundedCurve>(
    curve0: &C,
    curve1: &C,
    hint: (f64, f64),
) -> Option<(f64, f64)> {
    intersect_samples(
        curve0.range_tuple(),
        curve1.range_tuple(),
        hint,
        |t| curve0.try_subs(t),
        |t| curve1.try_subs(t),
        |t| Some(curve0.der(t)),
        |t| Some(curve1.der(t)),
    )
}

pub(super) fn intersect_samples(
    (a, b): (f64, f64),
    (c, d): (f64, f64),
    (t, s): (f64, f64),
    curve0: impl Fn(f64) -> Option<Point3>,
    curve1: impl Fn(f64) -> Option<Point3>,
    tangent0: impl Fn(f64) -> Option<Vector3>,
    tangent1: impl Fn(f64) -> Option<Vector3>,
) -> Option<(f64, f64)> {
    if ![a, b, c, d, t, s].iter().all(|x| x.is_finite()) || a >= b || c >= d {
        return None;
    }
    let clamp = |p: Vector2| Vector2::new(p.x.clamp(a, b), p.y.clamp(c, d));
    let solve = |mut param: Vector2| {
        for _ in 0..=100 {
            let (p, q) = (curve0(param.x)?, curve1(param.y)?);
            if p.near2(&q) {
                return Some(param.into());
            }
            let diff = p - q;
            let (du, dv) = (tangent0(param.x)?, -tangent1(param.y)?);
            let uv = du.dot(dv);
            let jacobian = Matrix2::new(du.dot(du), uv, uv, dv.dot(dv));
            let Some(inverse) = jacobian.invert() else {
                return p.near(&q).then_some(param.into());
            };
            let step = inverse * Vector2::new(du.dot(diff), dv.dot(diff));
            if !step.x.is_finite() || !step.y.is_finite() {
                return None;
            }
            // Trimmed intersections have no guaranteed continuation outside either curve's range.
            let mut next = None;
            let mut fraction = 1.;
            for _ in 0..16 {
                let candidate = clamp(param - fraction * step);
                let residual = curve0(candidate.x)? - curve1(candidate.y)?;
                if residual.magnitude2() < diff.magnitude2() {
                    next = Some(candidate);
                    break;
                }
                fraction *= 0.5;
            }
            match next {
                Some(next) => param = next,
                None => return p.near(&q).then_some(param.into()),
            }
        }
        None
    };
    solve(clamp(Vector2::new(t, s))).or_else(|| {
        fn samples(
            curve: impl Fn(f64) -> Option<Point3>,
            a: f64,
            b: f64,
        ) -> Option<[(f64, Point3); 5]> {
            let mut result = [(0., Point3::origin()); 5];
            for (i, item) in result.iter_mut().enumerate() {
                let t = (a + (b - a) * i as f64 / 4.).clamp(a, b);
                *item = (t, curve(t)?);
            }
            Some(result)
        }
        let samples0 = samples(&curve0, a, b)?;
        let samples1 = samples(&curve1, c, d)?;
        let mut nearest = (f64::INFINITY, Vector2::new(a, c));
        for (t, p) in samples0 {
            for &(s, q) in &samples1 {
                let distance = p.distance2(q);
                if distance < nearest.0 {
                    nearest = (distance, Vector2::new(t, s));
                }
            }
        }
        solve(nearest.1)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The line from `x0` to `x1` at the parameters from 0 to `end`. It has no point between 0.4
    /// and 0.7 of them if the leader stands still there.
    fn segment(
        [x0, x1]: [f64; 2],
        end: f64,
        stop: bool,
    ) -> IntersectionCurve<BSplineCurve<Point3>, Plane, Plane> {
        let at = |w: f64| Point3::new(x0 + (x1 - x0) * w, 0., 0.);
        let middle = if stop { [0.5, 0.5] } else { [0.4, 0.7] };
        let knots = KnotVec::from([0., 0., 0.4, 0.7, 1., 1.].map(|w| w * end).to_vec());
        let leader = BSplineCurve::new(knots, [0., middle[0], middle[1], 1.].map(at).to_vec());
        IntersectionCurve::new(Plane::xy(), Plane::zx(), leader)
    }

    #[test]
    fn a_spine_has_the_gaps_of_the_edges_it_continues_on() {
        // On the spine these gaps are (-0.6, -0.3), (0.4, 0.7) and (1.4, 1.7).
        let gaps = [-0.6, 0.4, 1.4].map(|from| (from, from + 0.3));
        for broken in [None, Some(0), Some(1), Some(2)] {
            let stops = [0, 1, 2].map(|i| broken == Some(i));
            let spine = ExtendedSpine {
                current: segment([1., 2.], 1., stops[1]),
                neighbors: Some([
                    (segment([0., 1.], 2., stops[0]), 2.),
                    (segment([2., 3.], 0.5, stops[2]), 0.5),
                ]),
            };
            let gap = broken.map(|i| gaps[i]);
            let healthy: Vec<_> = (0..29)
                .map(|i| -0.95 + 0.1 * i as f64)
                .filter(|&t| gap.is_none_or(|(a, b)| t < a || b < t))
                .collect();
            for &t in &healthy {
                assert!(spine.is_resolved(t));
                let point = spine.try_subs(t).unwrap();
                let found = algo::curve::search_parameter(&spine, point, t + 0.01, 100);
                assert_near!(found.unwrap(), t);
                let nearest = point + Vector3::unit_z();
                let found = algo::curve::search_nearest_parameter(&spine, nearest, t + 0.01, 100);
                assert_near!(found.unwrap(), t);
            }
            let Some((a, b)) = gap else {
                assert_eq!(healthy.len(), 29);
                continue;
            };
            assert_eq!(healthy.len(), 26);
            for hint in [0.1, 0.5, 0.9].map(|w| a + (b - a) * w) {
                assert!(!spine.is_resolved(hint) && spine.try_subs(hint).is_none());
                let point = spine.subs(healthy[0]);
                for search in [
                    algo::curve::search_parameter,
                    algo::curve::search_nearest_parameter,
                ] {
                    assert!(search(&spine, point, hint, 100).is_none());
                }
            }
        }
    }

    #[test]
    fn consumed_terminal_walk_rejects_a_twice_crossing_curved_exit() {
        use truck_modeling::{builder, Curve, Surface};
        let [a, b, c, d, e]: [Vertex<Point3>; 5] = builder::vertices([
            Point3::new(0., 0., 0.),
            Point3::new(1., 0., 0.),
            Point3::new(0., 1., 0.),
            Point3::new(1., -1., 0.),
            Point3::new(2., 1., 0.),
        ])
        .try_into()
        .unwrap();
        let selected = builder::line(&a, &b);
        let entry = builder::line(&a, &c);
        let target = builder::line(&d, &b);
        // y(t) - 0.5 = 4(t - 0.5)^2 - 0.5: two crossings on one exit.
        let curved = Edge::new(
            &c,
            &e,
            Curve::BSplineCurve(BSplineCurve::new(
                KnotVec::bezier_knot(2),
                vec![c.point(), Point3::new(1., -1., 0.), e.point()],
            )),
        );
        let low0 = Vertex::new(Point3::new(3., -2., 0.));
        let low1 = Vertex::new(Point3::new(-1., -2., 0.));
        let loops: [Wire<Point3, Curve>; 3] = [
            vec![selected.clone(), builder::line(&b, &c), entry.inverse()].into(),
            vec![selected.inverse(), builder::line(&a, &d), target.clone()].into(),
            vec![
                entry.clone(),
                curved.clone(),
                builder::line(&e, &low0),
                builder::line(&low0, &low1),
                builder::line(&low1, &a),
            ]
            .into(),
        ];
        let shell: Shell<Point3, Curve, Surface> = loops
            .into_iter()
            .map(|wire| builder::try_attach_plane(&[wire]).unwrap())
            .collect();
        let v0 = Vertex::new(Point3::new(0., 0.5, 0.));
        let v1 = Vertex::new(Point3::new(1., -0.5, 0.));
        let mut cuts = Cuts {
            vertices: Vec::new(),
            pieces: HashMap::new(),
        };
        cuts.insert(&entry, Some(builder::line(&v0, &c))).unwrap();
        cuts.insert(&target, Some(builder::line(&d, &v1))).unwrap();
        let mut trimmed = TrimmedChain {
            faces: shell.iter().cloned().collect(),
            contacts: Vec::new(),
            vertices: vec![[v0.clone(), v1.clone()], [v0, v1]],
            cuts,
        };
        let blend = Surface::Plane(Plane::new(
            Point3::new(0., 0.5, 0.),
            Point3::new(0., 0.5, 1.),
            Point3::new(1., 0.5, 0.),
        ));
        for t in [(1. - 0.5_f64.sqrt()) / 2., (1. + 0.5_f64.sqrt()) / 2.] {
            assert!((curved.curve().subs(t).y - 0.5).abs() < 1e-12);
        }
        let before = serde_json::to_string(&shell.compress()).unwrap();
        let rejected_curved = std::cell::Cell::new(false);
        let result = trim_consumed_chamfer_ends(
            &shell,
            &vec![selected].into(),
            &mut trimmed,
            &[blend],
            Default::default(),
            |curve, surface| {
                let result = modeling::consumed_chamfer_exit(curve, surface);
                if matches!(curve, Curve::BSplineCurve(_)) && result.is_none() {
                    rejected_curved.set(true);
                }
                result
            },
        );
        assert!(result.is_none());
        assert!(rejected_curved.get());
        assert_eq!(before, serde_json::to_string(&shell.compress()).unwrap());
        assert_eq!(trimmed.cuts.pieces.len(), 2);
    }

    fn check_fully_consumed_contact(mode: usize) {
        use truck_modeling::{Curve, Surface};
        for at_start in [false, true] {
            let mut contact = Curve::BSplineCurve(BSplineCurve::new(
                KnotVec::bezier_knot(1),
                vec![Point3::origin(), Point3::new(1., 0., 0.)],
            ));
            let before = serde_json::to_string(&contact).unwrap();
            let x = if at_start { 1. } else { 0. };
            let (y0, y1) = if mode == 2 { (1., 2.) } else { (-1., 1.) };
            let a = Vertex::new(Point3::new(x, y0, 0.));
            let b = Vertex::new(Point3::new(x, y1, 0.));
            let edge = Edge::new(&a, &b, Curve::Line(Line(a.point(), b.point())));
            let edge = if at_start { edge.inverse() } else { edge };
            let edge_before = serde_json::to_string(&edge.curve()).unwrap();
            let rejected = match mode {
                0 => trim_to_point::<_, Surface>(&mut contact, Point3::new(x, 0., 0.), at_start)
                    .is_none(),
                1 => trim_contact_edge::<_, Surface>(&mut contact, &edge, at_start).is_none(),
                _ => trim_extended_contact_edge::<_, Surface>(&mut contact, &edge, at_start)
                    .is_none(),
            };
            assert!(
                rejected,
                "fully consumed contact accepted: start={at_start}"
            );
            assert_eq!(serde_json::to_string(&contact).unwrap(), before);
            assert_eq!(serde_json::to_string(&edge.curve()).unwrap(), edge_before);
        }
    }

    #[test]
    fn shared_station_rejects_fully_consumed_contact() { check_fully_consumed_contact(0); }

    #[test]
    fn bounded_edge_rejects_fully_consumed_contact() { check_fully_consumed_contact(1); }

    #[test]
    fn extended_edge_rejects_fully_consumed_contact() { check_fully_consumed_contact(2); }

    fn periodic_contact(at_start: bool) {
        use truck_modeling::{Curve, Surface};
        for gap in [0., TOLERANCE / 4.] {
            let mut curve = Curve::Conic(Processor::new(TrimmedCurve::new(
                UnitCircle::<Point3>::new(),
                (0., std::f64::consts::TAU - gap),
            )));
            let before = serde_json::to_string(&curve).unwrap();
            let point = curve.subs(if at_start { 0. } else { curve.range_tuple().1 });
            trim_to_point::<_, Surface>(&mut curve, point, at_start).unwrap();
            assert_eq!(serde_json::to_string(&curve).unwrap(), before);
        }
    }

    #[test]
    fn periodic_contact_keeps_start_endpoint() { periodic_contact(true); }

    #[test]
    fn periodic_contact_keeps_end_endpoint() { periodic_contact(false); }

    #[test]
    fn continued_cylinder_contact_trims_to_the_shared_station() {
        use truck_modeling::{Curve, Surface};
        let surface = Surface::RevolutedCurve(Processor::new(RevolutedCurve::by_revolution(
            Curve::Line(Line(Point3::new(0.5, 0., 0.), Point3::new(0.5, 0., 1.))),
            Point3::origin(),
            Vector3::unit_z(),
        )));
        let mut curve: Curve = PCurve::new(
            BSplineCurve::new(
                KnotVec::bezier_knot(1),
                vec![Point2::new(0.5, -2.), Point2::new(0.5, 3.5)],
            ),
            surface.clone(),
        )
        .to_same_geometry();
        let point = surface.subs(0.5, 1.5);
        trim_to_point::<_, Surface>(&mut curve, point, false).unwrap();
        assert_near!(curve.subs(curve.range_tuple().1), point);
    }

    #[test]
    fn straight_contact_edges_extend_only_toward_the_chain_endpoint() {
        use truck_modeling::{Curve, Surface};
        let a = Vertex::new(Point3::origin());
        let b = Vertex::new(Point3::new(1., 0., 0.));
        for orientation in [false, true] {
            for at_start in [false, true] {
                let edge = Edge::new(&a, &b, Curve::Line(Line(a.point(), b.point())));
                let edge = if orientation { edge } else { edge.inverse() };
                let toward_end = orientation == at_start;
                for allowed in [false, true] {
                    let x = if toward_end == allowed { 1.2 } else { -0.2 };
                    let mut contact =
                        Curve::Line(Line(Point3::new(x, -0.2, 0.), Point3::new(x, 0.2, 0.)));
                    let before = serde_json::to_string(&contact).unwrap();
                    let result =
                        trim_extended_contact_edge::<_, Surface>(&mut contact, &edge, at_start);
                    if !allowed {
                        assert!(result.is_none());
                        assert_eq!(before, serde_json::to_string(&contact).unwrap());
                        continue;
                    }
                    let (piece, vertex) = result.unwrap();
                    let piece = piece.unwrap();
                    assert_near!(vertex.point(), Point3::new(x, 0., 0.));
                    let bounds = contact.range_tuple();
                    assert_near!(
                        contact.subs(if at_start { bounds.0 } else { bounds.1 }),
                        vertex.point()
                    );
                    assert!(piece.is_geometric_consistent());
                    if at_start {
                        assert_eq!(piece.front(), edge.front());
                        assert_eq!(piece.back(), &vertex);
                    } else {
                        assert_eq!(piece.front(), &vertex);
                        assert_eq!(piece.back(), edge.back());
                    }
                    assert_near!(edge.absolute_front().point(), Point3::origin());
                    assert_near!(edge.absolute_back().point(), Point3::new(1., 0., 0.));
                }
            }
        }
    }

    #[test]
    fn curved_contact_edges_keep_their_trimmed_domains() {
        use truck_modeling::{Curve, Surface};
        let a = Vertex::new(Point3::origin());
        let b = Vertex::new(Point3::new(1., 0., 0.));
        let edge = Edge::new(
            &a,
            &b,
            Curve::BSplineCurve(BSplineCurve::new(
                KnotVec::bezier_knot(2),
                vec![a.point(), Point3::new(0.5, 0.01, 0.), b.point()],
            )),
        );
        let mut contact = Curve::Line(Line(Point3::new(1.2, -0.2, 0.), Point3::new(1.2, 0.2, 0.)));
        let before = serde_json::to_string(&contact).unwrap();
        assert!(trim_extended_contact_edge::<_, Surface>(&mut contact, &edge, true).is_none());
        assert_eq!(before, serde_json::to_string(&contact).unwrap());
    }

    #[derive(Clone)]
    struct Trimmed(BSplineCurve<Point3>);

    impl ParametricCurve for Trimmed {
        type Point = Point3;
        type Vector = Vector3;
        fn subs(&self, t: f64) -> Point3 {
            assert!((0. ..=1.).contains(&t), "evaluation outside trim: {t}");
            self.0.subs(t)
        }
        fn der(&self, t: f64) -> Vector3 { self.der_n(1, t) }
        fn der2(&self, t: f64) -> Vector3 { self.der_n(2, t) }
        fn der_n(&self, n: usize, t: f64) -> Vector3 {
            assert!((0. ..=1.).contains(&t), "derivative outside trim: {t}");
            self.0.der_n(n, t)
        }
        fn parameter_range(&self) -> ParameterRange { self.0.parameter_range() }
    }
    impl BoundedCurve for Trimmed {}

    fn quadratic(points: [[f64; 3]; 3]) -> Trimmed {
        Trimmed(BSplineCurve::new(
            KnotVec::bezier_knot(2),
            points.into_iter().map(Point3::from).collect(),
        ))
    }

    #[test]
    fn contact_intersections_stay_inside_trimmed_domains() {
        let parabola = quadratic([[0., 0., 0.], [0., 0., 0.], [1., 0., 0.]]);
        for x in [0.5, 1.] {
            let line = quadratic([[x, -0.5, 0.], [x, 0., 0.], [x, 0.5, 0.]]);
            // At t = 0.1, an unrestricted Newton step jumps beyond the curve's domain.
            for hint in [(0.1, 0.5), (-1., 2.)] {
                let (t, s) = intersect_trimmed_curves(&parabola, &line, hint).unwrap();
                assert_near!(t, x.sqrt());
                assert_near!(s, 0.5);
                assert_near!(parabola.subs(t), line.subs(s));
            }
        }
    }

    #[test]
    fn contact_intersections_reseed_parallel_endpoint_tangents() {
        let parabola = quadratic([[0., 1., 0.], [0.5, 1., 0.], [1., 0., 0.]]);
        let line = quadratic([[0., 0.5, 0.], [0.5, 0.5, 0.], [1., 0.5, 0.]]);
        let (t, s) = intersect_trimmed_curves(&parabola, &line, (0., 0.)).unwrap();
        assert_near!(t, 0.5_f64.sqrt());
        assert_near!(s, t);
    }

    #[test]
    fn contact_intersections_reject_disjoint_curves_and_invalid_hints() {
        let parabola = quadratic([[0., 0., 0.], [0., 0., 0.], [1., 0., 0.]]);
        let line = quadratic([[2., -0.5, 0.], [2., 0., 0.], [2., 0.5, 0.]]);
        for hint in [(0.1, 0.5), (f64::NAN, 0.5), (0.1, f64::INFINITY)] {
            assert!(intersect_trimmed_curves(&parabola, &line, hint).is_none());
        }
        let parallel = quadratic([[0., 1., 0.], [0., 1., 0.], [1., 1., 0.]]);
        assert!(intersect_trimmed_curves(&parabola, &parallel, (0.5, 0.5)).is_none());
    }
}
