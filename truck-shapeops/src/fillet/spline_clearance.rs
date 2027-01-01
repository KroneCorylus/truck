//! Whether new bevels stay clear of the faces they share no vertex with.
//!
//! Points whose convex hull certainly contains each face rule out most pairs, and ever smaller
//! pieces of the surfaces most others. The rest are compared as meshes. The general mesher takes
//! an interval for straight when one point near its middle lies on the chord, which overlooks
//! bulges elsewhere in it, so here the poles of a spline decide.
use super::BlendResult;
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::{array, f64::consts::TAU, result::Result};
use truck_base::diagnostics::Code;
use truck_geotrait::{algo, BoundedCurve, ParametricCurve, ParametricSurface, SearchParameterD2};
use truck_meshalgo::prelude::*;
use truck_modeling::*;

/// Points whose convex hull contains some geometry.
type Hull = Vec<Point3>;
type Bounds = BoundingBox<Point3>;
/// Parameters of a surface.
type Domain = BoundingBox<Point2>;
/// From where to where in `u` and in `v`.
type Range = ((f64, f64), (f64, f64));
/// A spline in homogeneous coordinates.
type Row = BSplineCurve<Vector4>;

/// Where a face may lie.
#[derive(Clone)]
struct Extent {
    hull: Option<(Hull, Bounds)>,
    /// Unit normal and offset of a flat face.
    plane: Option<(Vector3, f64)>,
}

impl Extent {
    /// `across` finds the surface on the other side of an edge.
    fn new(face: &Face, across: impl Fn(EdgeID) -> Option<Surface>) -> Self {
        let plane = match face.surface() {
            Surface::Plane(plane) => {
                let normal = plane.normal();
                Some((normal, normal.dot(plane.origin().to_vec())))
            }
            _ => None,
        };
        let hull = face_hull(face, across).map(|mut hull| {
            if let Some((normal, offset)) = plane {
                for p in &mut hull {
                    *p -= normal * (normal.dot(p.to_vec()) - offset);
                }
            }
            let bounds = hull.iter().collect();
            (hull, bounds)
        });
        Self { hull, plane }
    }

    /// Whether the faces are certainly more than `gap` apart.
    fn is_apart(&self, other: &Self, gap: f64) -> bool {
        let boxes = match (&self.hull, &other.hull) {
            (Some((_, a)), Some((_, b))) => {
                (0..3).any(|k| a.min()[k] > b.max()[k] + gap || b.min()[k] > a.max()[k] + gap)
            }
            _ => false,
        };
        boxes || self.is_beside(other, gap) || other.is_beside(self, gap) || {
            let hulls = self.hull.as_ref().zip(other.hull.as_ref());
            hulls.is_some_and(|((a, _), (b, _))| are_apart(a, b, gap))
        }
    }

    fn around(points: Hull) -> Self {
        let bounds = points.iter().collect();
        let hull = Some((points, bounds));
        Self { hull, plane: None }
    }

    /// Whether `other` lies on one side of the plane of this face.
    fn is_beside(&self, other: &Self, gap: f64) -> bool {
        let (Some((normal, offset)), Some((hull, _))) = (self.plane, &other.hull) else {
            return false;
        };
        let mut heights = hull.iter().map(|p| normal.dot(p.to_vec()) - offset);
        heights.clone().all(|height| height > gap) || heights.all(|height| height < -gap)
    }
}

/// Whether the convex hulls of the points are certainly more than `gap` apart.
fn are_apart(a: &[Point3], b: &[Point3], gap: f64) -> bool {
    let lowest = |points: &[Point3], way: Vector3| {
        let height = |p: &Point3| way.dot(p.to_vec());
        let points = points.iter().copied();
        points.min_by(|p, q| height(p).total_cmp(&height(q)))
    };
    let (Some(p), Some(q)) = (a.first(), b.first()) else {
        return false;
    };
    // Walks from the difference of two points towards the shortest one between the hulls, and
    // looks for a gap that way at every step.
    let mut way = p - q;
    for _ in 0..16 {
        let (Some(p), Some(q)) = (lowest(a, way), lowest(b, -way)) else {
            return false;
        };
        let nearest = p - q;
        if way.dot(nearest) > gap * way.magnitude() {
            return true;
        }
        let step = way - nearest;
        let part = way.dot(step) / step.magnitude2();
        if part.is_nan() || part <= 0. {
            return false;
        }
        way -= step * part.min(1.);
    }
    false
}

/// Whether one of the new faces `bevels` of the solid crosses a face that shares none of its
/// vertices, or cannot be told apart from it. Returns the reason if a face that may be close to
/// one could not be meshed.
pub(super) fn interferes(solid: &Solid, bevels: &[Face], tol: f64) -> Result<bool, Code> {
    faces_interfere(solid.boundaries(), bevels, tol)
}

/// [`interferes`] for shells that need not be closed.
pub(in crate::fillet) fn faces_interfere(
    shells: &[Shell],
    bevels: &[Face],
    tol: f64,
) -> Result<bool, Code> {
    // The mesher goes no finer.
    let tol = tol.max(TOLERANCE);
    let new: HashSet<_> = bevels.iter().map(Face::id).collect();
    // The new faces come last, so that each pair is met once.
    let (mut faces, last): (Vec<_>, Vec<_>) = shells
        .iter()
        .flatten()
        .partition(|face| !new.contains(&face.id()));
    let first_bevel = faces.len();
    faces.extend(last);
    let mut pairs = close_pairs(&faces, first_bevel, 2. * tol);
    let size = size(shells);
    let flat = |i: usize| matches!(faces[i].surface(), Surface::Plane(_));
    let mut meshed = HashMap::default();
    // Meshes of flat faces cost little, and spare most of the others.
    for others in [false, true] {
        pairs.retain(|&(i, j)| {
            let sides = [i, j].map(|k| Pieces::new(&faces, k, meshed.get(&k)));
            let known = others && !flat(i) && !flat(j);
            known || !are_apart_in_pieces(sides, size, tol)
        });
        let mut needed: Vec<_> = pairs.iter().flat_map(|&(i, j)| [i, j]).collect();
        needed.sort_unstable();
        needed.dedup();
        needed.retain(|&i| flat(i) != others);
        let missing: Vec<_> = needed.iter().map(|&i| faces[i]).collect();
        meshed.extend(needed.into_iter().zip(meshes(&missing, tol)));
    }
    let mut unknown = None;
    for (i, j) in pairs {
        match (&meshed[&i], &meshed[&j]) {
            (Ok(a), Ok(b)) if a.collide_with(b).is_some() => return Ok(true),
            (Ok(_), Ok(_)) => {}
            (Err(code), _) | (_, Err(code)) => unknown = unknown.or(Some(*code)),
        }
    }
    unknown.map_or(Ok(false), Err)
}

/// The diagonal of a box around the vertices.
fn size(shells: &[Shell]) -> f64 {
    let vertices = shells.iter().flat_map(Shell::vertex_iter);
    let vertices = vertices.map(|v| v.point());
    vertices.collect::<Bounds>().diagonal().magnitude()
}

/// Tolerances from a part of `size` down to `tol`. A mesh of a large face at `tol` is slow, and
/// most questions are settled long before.
fn levels(size: f64, tol: f64) -> impl Iterator<Item = f64> {
    let coarser = std::iter::successors(Some(size / 8.), |t| Some(t / 4.));
    coarser.take_while(move |&t| t > tol).chain([tol])
}

/// Parts that together hold a face. On a curved surface they do so whatever its edges are.
enum Pieces {
    Flat(Vec<Extent>),
    Curved(Box<ResolvedSurface>, Vec<Range>),
}

impl Pieces {
    fn new(faces: &[&Face], i: usize, mesh: Option<&Result<PolygonMesh, Code>>) -> Option<Self> {
        let surface = faces[i].surface();
        let profile = match &surface {
            Surface::Plane(_) => {
                let parts = match mesh {
                    Some(Ok(mesh)) => triangles(mesh).map(|t| Extent::around(t.into())).collect(),
                    _ => vec![Extent::new(faces[i], |edge| {
                        across(faces, faces[i].id(), edge)
                    })],
                };
                return Some(Self::Flat(parts));
            }
            Surface::Extruded(s) => Some(s.entity_curve()),
            Surface::RevolutedCurve(s) => Some(s.entity().entity_curve()),
            _ => None,
        };
        // An intersection may lack a point where a part of it needs one.
        if matches!(profile, Some(Curve::IntersectionCurve(_))) {
            return None;
        }
        let (us, vs) = surface.try_range_tuple();
        let surface = Box::new(ResolvedSurface(surface));
        Some(Self::Curved(surface, vec![(us?, vs?)]))
    }

    /// Divides the parts until each is within twice `tol` of the hull of its corners.
    fn divide(&self, tol: f64) -> Vec<(Range, Extent)> {
        let (surface, ranges) = match self {
            Self::Flat(parts) => {
                let parts = parts.iter().cloned();
                return parts.map(|part| (Default::default(), part)).collect();
            }
            Self::Curved(surface, ranges) => (surface, ranges),
        };
        let cells = ranges.iter().flat_map(|&range| {
            let (us, vs) = match &surface.0 {
                Surface::Fillet(_) => divide_blend(&surface.0, range, tol),
                _ => surface.parameter_division(range, tol),
            };
            let pairs = |ts: Vec<f64>| ts.windows(2).map(|t| (t[0], t[1])).collect::<Vec<_>>();
            let (us, vs) = (pairs(us), pairs(vs));
            let row = |u| vs.iter().map(move |&v| (u, v)).collect::<Vec<_>>();
            us.into_iter().flat_map(row).collect::<Vec<_>>()
        });
        let extent = |(u, v): Range| {
            let corners = [(u.0, v.0), (u.0, v.1), (u.1, v.0), (u.1, v.1)];
            Extent::around(corners.map(|(u, v)| surface.subs(u, v)).into())
        };
        cells.map(|range| (range, extent(range))).collect()
    }

    fn keep(&mut self, parts: Vec<(Range, Extent)>, close: Vec<bool>) {
        let close = parts.into_iter().zip(close).filter(|(_, close)| *close);
        let (close, extents) = close.map(|(part, _)| part).unzip();
        match self {
            Self::Flat(parts) => *parts = extents,
            Self::Curved(_, ranges) => *ranges = close,
        }
    }
}

/// Divides a rolling-ball blend until its cells follow it within `tol`. Between its knots it is as
/// smooth as a cubic, whose departures from a chord show at the quarter points.
fn divide_blend(surface: &Surface, (us, vs): Range, tol: f64) -> (Vec<f64>, Vec<f64>) {
    let mut lines = [us, vs].map(|(a, b)| vec![a, b]);
    if let Surface::Fillet(s) = surface {
        let along = &mut lines[usize::from(s.orientation())];
        let (a, b) = (along[0], along[1]);
        let knots = s.entity().vknot_vec().to_single_multi().0.into_iter();
        along.splice(1..1, knots.filter(|&t| a < t && t < b));
    }
    for _ in 0..32 {
        let mut bent = [0, 1].map(|k| vec![false; lines[k].len() - 1]);
        for i in 0..bent[0].len() {
            for j in 0..bent[1].len() {
                if bent[0][i] && bent[1][j] {
                    continue;
                }
                let at = |s: usize, t: usize| {
                    let part = |line: &[f64], s| line[0] + (line[1] - line[0]) * s as f64 / 4.;
                    surface.subs(part(&lines[0][i..], s), part(&lines[1][j..], t))
                };
                let points: [[_; 5]; 5] = array::from_fn(|s| array::from_fn(|t| at(s, t)));
                let leaves = |a: Point3, p: Point3, b: Point3, s: usize| {
                    (p - a - (b - a) * (s as f64 / 4.)).magnitude() > tol / 2.
                };
                for (s, t) in (1..4).flat_map(|s| [0, 2, 4].map(|t| (s, t))) {
                    bent[0][i] |= leaves(points[0][t], points[s][t], points[4][t], s);
                    bent[1][j] |= leaves(points[t][0], points[t][s], points[t][4], s);
                }
            }
        }
        if !bent.iter().flatten().any(|&bent| bent) {
            break;
        }
        for (line, bent) in lines.iter_mut().zip(bent) {
            let middles = line.windows(2).zip(bent).filter(|(_, bent)| *bent);
            let middles: Vec<_> = middles.map(|(t, _)| (t[0] + t[1]) / 2.).collect();
            line.extend(middles);
            line.sort_by(f64::total_cmp);
        }
    }
    let [us, vs] = lines;
    (us, vs)
}

/// Whether two faces are certainly apart.
fn are_apart_in_pieces(sides: [Option<Pieces>; 2], size: f64, tol: f64) -> bool {
    /// Comparing more pieces takes as long as most meshes.
    const LIMIT: usize = 1 << 22;
    /// Faces that are apart leave fewer parts than this in doubt.
    const CLOSE: usize = 1 << 12;
    let [Some(mut a), Some(mut b)] = sides else {
        return false;
    };
    // Going on below `tol` costs far less than a mesh and leaves fewer pairs in doubt.
    for t in levels(size, (tol / 8.).max(TOLERANCE)) {
        let (ps, qs) = (a.divide(t), b.divide(t));
        if ps.len() * qs.len() > LIMIT {
            return false;
        }
        let gap = 2. * tol + 4. * t;
        let mut close = (vec![false; ps.len()], vec![false; qs.len()]);
        for (i, (_, p)) in ps.iter().enumerate() {
            for (j, (_, q)) in qs.iter().enumerate() {
                if !(close.0[i] && close.1[j]) && !p.is_apart(q, gap) {
                    (close.0[i], close.1[j]) = (true, true);
                }
            }
        }
        if !close.0.contains(&true) {
            return true;
        }
        a.keep(ps, close.0);
        b.keep(qs, close.1);
        let many = |side: &Pieces| matches!(side, Pieces::Curved(_, parts) if parts.len() > CLOSE);
        if many(&a) || many(&b) {
            return false;
        }
    }
    false
}

/// The surface on the other side of an edge.
fn across(faces: &[&Face], face: FaceID, edge: EdgeID) -> Option<Surface> {
    let mut others = faces.iter().filter(|other| other.id() != face);
    let other = others.find(|other| other.edge_iter().any(|e| e.id() == edge))?;
    Some(other.surface())
}

/// Whether the space a blend of `input` removed or filled surrounded a boundary that it left as it
/// was, or cannot be told apart from it. That boundary must not cross the new faces. Returns the
/// reason if a face around that space could not be meshed.
pub(super) fn engulfs(input: &Solid, result: &BlendResult, tol: f64) -> Result<bool, Code> {
    let tol = tol.max(TOLERANCE);
    let ids = |solid: &Solid| solid.face_iter().map(Face::id).collect::<HashSet<_>>();
    let (before, after) = (ids(input), ids(&result.solid));
    let shells = result.solid.boundaries().iter();
    let mut untouched: Vec<_> = shells
        .filter(|shell| shell.iter().all(|face| before.contains(&face.id())))
        .collect();
    if untouched.is_empty() {
        return Ok(false);
    }
    let faces = input.face_iter();
    let old: Vec<_> = faces.filter(|face| !after.contains(&face.id())).collect();
    let faces = result.solid.face_iter();
    let new: Vec<_> = faces.filter(|face| !before.contains(&face.id())).collect();
    if let Some(space) = changed_space(&old, &new, &result.modified_faces) {
        let (low, high) = (space.min(), space.max());
        let near = |p: Point3| (0..3).all(|i| low[i] - tol <= p[i] && p[i] <= high[i] + tol);
        untouched.retain(|shell| shell.vertex_iter().all(|v| near(v.point())));
    }
    if untouched.is_empty() {
        return Ok(false);
    }
    // Together, the faces taken away and the faces put in their place enclose that space.
    let changed = [&old[..], &new].concat();
    let mut engulfed = Ok(true);
    for t in levels(size(input.boundaries()), tol) {
        let meshes = meshes(&changed, t).into_iter();
        let meshes = match meshes.collect::<Result<Vec<_>, _>>() {
            Ok(meshes) => meshes,
            Err(code) => {
                engulfed = Err(code);
                continue;
            }
        };
        let turns = |p: Point3| -> f64 {
            let sides = changed.iter().zip(&meshes).enumerate();
            let turns = sides.map(|(i, (face, mesh))| {
                let front = face.orientation() == (i >= old.len());
                turns_around(mesh, p) * if front { 1. } else { -1. }
            });
            turns.sum()
        };
        // A whole number away from the faces, and a part of one on them. A coarse mesh tells only
        // for points that stay on the same side of the faces themselves.
        let reach = 4. * t;
        let sides = untouched.iter().map(|shell| {
            let points = shell.vertex_iter().map(|v| v.point());
            let mut points = points.map(|p| (p, turns(p).abs()));
            let clear = points.find(|&(p, turns)| {
                (turns - turns.round()).abs() < 0.1
                    && (t <= tol
                        || meshes
                            .iter()
                            .flat_map(triangles)
                            .all(|t| are_apart(&[p], &t, reach)))
            });
            clear.map(|(_, turns)| turns > 0.5)
        });
        if let Some(sides) = sides.collect::<Option<Vec<_>>>() {
            return Ok(sides.contains(&true));
        }
        engulfed = Ok(true);
    }
    engulfed
}

/// A box around the space between the faces that a blend took away and the ones it put in their
/// place, if their geometry has such a bound here.
fn changed_space(old: &[&Face], new: &[&Face], replaced: &[(FaceID, Face)]) -> Option<Bounds> {
    let faces = [old, new].concat();
    let mut points = Hull::new();
    for face in old {
        let replacements = replaced.iter().filter(|(id, _)| *id == face.id());
        let mut gone: Vec<_> = face.edge_iter().collect();
        let mut added: Vec<_> = replacements.flat_map(|(_, f)| f.edge_iter()).collect();
        // Only edges that changed bound the part of the face that came or went.
        let ids = [&gone, &added].map(|edges| edges.iter().map(Edge::id).collect::<HashSet<_>>());
        gone.retain(|edge| !ids[1].contains(&edge.id()));
        added.retain(|edge| !ids[0].contains(&edge.id()));
        // Of a straight edge that was cut, only the piece cut off does.
        gone.retain(|edge| {
            let cut = added.iter().enumerate();
            let mut cut = cut.filter_map(|(i, rest)| Some((i, moved_ends(edge, rest)?)));
            let Some((i, ends)) = cut.next() else {
                return true;
            };
            if !ends[0].near(&ends[1]) {
                points.extend(ends);
            }
            added.swap_remove(i);
            false
        });
        let moved = gone.into_iter().chain(added);
        let across = |edge| across(&faces, face.id(), edge);
        points.extend(bounded_hull(&face.surface(), moved, across)?);
    }
    let kept: HashSet<_> = replaced.iter().map(|(_, face)| face.id()).collect();
    for face in new.iter().filter(|face| !kept.contains(&face.id())) {
        points.extend(face_hull(face, |edge| across(&faces, face.id(), edge))?);
    }
    Some(points.iter().collect())
}

/// The other ends of two edges that run along one line from a common end.
fn moved_ends(old: &Edge, new: &Edge) -> Option<[Point3; 2]> {
    let (Curve::Line(old), Curve::Line(new)) = (old.curve(), new.curve()) else {
        return None;
    };
    let ends = |line: Line<Point3>| [[line.0, line.1], [line.1, line.0]];
    ends(old).into_iter().find_map(|[start, end]| {
        let mut others = ends(new).into_iter();
        let [_, moved] = others.find(|[other, _]| other.near(&start))?;
        let (along, way) = ((end - start).normalize(), moved - start);
        (way.cross(along).magnitude() <= TOLERANCE && way.dot(along) > 0.).then_some([end, moved])
    })
}

/// How much of a sphere around `p` the mesh covers, negative where it is seen from its front.
fn turns_around(mesh: &PolygonMesh, p: Point3) -> f64 {
    let solid_angle = |triangle: [Point3; 3]| {
        let [a, b, c] = triangle.map(|corner| corner - p);
        let [l, m, n] = [a, b, c].map(|v| v.magnitude());
        let reach = l * m * n + a.dot(b) * n + b.dot(c) * l + c.dot(a) * m;
        2. * a.dot(b.cross(c)).atan2(reach)
    };
    triangles(mesh).map(solid_angle).sum::<f64>() / (2. * TAU)
}

fn triangles(mesh: &PolygonMesh) -> impl Iterator<Item = [Point3; 3]> + '_ {
    let corner = |v: StandardVertex| mesh.positions()[v.pos];
    let triangles = mesh.faces().triangle_iter();
    triangles.map(move |triangle| triangle.map(corner))
}

/// The mesh of each face, or why it has none.
fn meshes(faces: &[&Face], tol: f64) -> Vec<Result<PolygonMesh, Code>> {
    // An intersection curve may lack a point on its supports where a mesh needs one.
    let mesh = |shell: Shell| -> Option<Vec<_>> {
        let resolved = shell.try_mapped(
            |p| Some(*p),
            |curve| ResolvedCurve::new(curve, tol),
            |surface| ResolvedSurface::new(surface, tol),
        )?;
        let meshed = resolved.triangulation(tol);
        let meshes = meshed.face_iter().map(|face| face.surface());
        Some(meshes.map(|m| m.ok_or(Code::TessellationFailed)).collect())
    };
    mesh(faces.iter().copied().cloned().collect()).unwrap_or_else(|| {
        let alone = faces.iter().map(|&face| mesh(vec![face.clone()].into()));
        let alone = alone.map(|mesh| mesh.unwrap_or_else(|| vec![Err(Code::ProjectionFailed)]));
        alone.flatten().collect()
    })
}

/// Pairs of a bevel and an earlier face that share no vertex and may be within `gap`.
fn close_pairs(faces: &[&Face], first_bevel: usize, gap: f64) -> Vec<(usize, usize)> {
    let mut users = HashMap::<_, Vec<usize>>::default();
    for (i, face) in faces.iter().enumerate() {
        for edge in face.edge_iter() {
            users.entry(edge.id()).or_default().push(i);
        }
    }
    let extent = |(i, face): (usize, &&Face)| {
        Extent::new(face, |edge| {
            let other = users[&edge].iter().find(|&&j| j != i)?;
            Some(faces[*other].surface())
        })
    };
    let extents: Vec<_> = faces.iter().enumerate().map(extent).collect();
    let vertices = |face: &&Face| face.vertex_iter().map(|v| v.id()).collect::<HashSet<_>>();
    let vertices: Vec<_> = faces.iter().map(vertices).collect();
    (first_bevel..faces.len())
        .flat_map(|i| (0..i).map(move |j| (i, j)))
        .filter(|&(i, j)| {
            vertices[i].is_disjoint(&vertices[j]) && !extents[i].is_apart(&extents[j], gap)
        })
        .collect()
}

/// Points around the face, or `None` if its geometry has no such bound here. Faces lie inside the
/// domains of their surfaces.
fn face_hull(face: &Face, across: impl Fn(EdgeID) -> Option<Surface>) -> Option<Hull> {
    bounded_hull(&face.surface(), face.edge_iter(), across)
}

/// Points around the part of `surface` inside `edges`.
fn bounded_hull(
    surface: &Surface,
    edges: impl Iterator<Item = Edge>,
    across: impl Fn(EdgeID) -> Option<Surface>,
) -> Option<Hull> {
    let whole = |surface: &Surface| surface_hull(surface, &Domain::new());
    if !matches!(surface, Surface::Plane(_) | Surface::Extruded(_)) {
        return whole(surface);
    }
    // Through every point of these faces runs a straight line that leaves it at both ends.
    let edges = edges.map(|edge| curve_hull(&edge.curve()).or_else(|| whole(&across(edge.id())?)));
    match edges.collect::<Option<Vec<_>>>() {
        Some(edges) => Some(edges.concat()),
        None => whole(surface),
    }
}

fn corners(bounds: Bounds) -> impl Iterator<Item = Point3> {
    let (a, b) = (bounds.min(), bounds.max());
    (0..8).map(move |i| {
        let [x, y, z] = [0, 1, 2].map(|k| if i >> k & 1 == 0 { a[k] } else { b[k] });
        Point3::new(x, y, z)
    })
}

/// Points around the whole surface, and around where `reach` leaves its domain.
fn surface_hull(surface: &Surface, reach: &Domain) -> Option<Hull> {
    let around = |local: Bounds, placement: &Matrix4| {
        corners(local)
            .map(|corner| placement.transform_point(corner))
            .collect()
    };
    let (low, high) = (reach.min(), reach.max());
    match surface {
        Surface::Plane(_) => None,
        Surface::BSplineSurface(_) | Surface::NurbsSurface(_) => {
            let mut surface = lift_up(surface)?;
            let mut points = None;
            // Along `v`, then along `u`.
            for range in [(low.y, high.y), (low.x, high.x)] {
                let rows = (0..surface.control_points().len())
                    .map(|i| continued(&surface.column_curve(i), range));
                let rows = rows.collect::<Option<Vec<_>>>()?;
                points = Some(hull(&rows)?);
                let knots = (surface.uknot_vec().clone(), rows[0].knot_vec().clone());
                let poles = rows.iter().map(|row| row.control_points().clone());
                surface = BSplineSurface::new(knots, poles.collect());
                surface.swap_axes();
            }
            points
        }
        Surface::Extruded(s) => {
            let base = continued_hull(s.entity_curve(), (low.x, high.x))?;
            let ends = [low.y.min(0.), high.y.max(1.)];
            let ends = |p: &Point3| ends.map(|v| p + s.extruding_vector() * v);
            Some(base.iter().flat_map(ends).collect())
        }
        Surface::Sphere(s) => {
            let (center, radius) = (s.entity().center(), s.entity().radius());
            let reach = Vector3::new(radius, radius, radius);
            let local = Bounds::from_iter([center - reach, center + reach]);
            Some(around(local, s.transform()))
        }
        // The profile's hull bounds the distance to the axis and the position along it.
        Surface::RevolutedCurve(s) => {
            let (origin, axis) = (s.entity().origin(), s.entity().axis());
            let mut local = Bounds::new();
            for point in continued_hull(s.entity().entity_curve(), (low.x, high.x))? {
                let from_origin = point - origin;
                let along = axis * from_origin.dot(axis);
                let radius = (from_origin - along).magnitude();
                let reach = [axis.x, axis.y, axis.z].map(|a| radius * (1. - a * a).max(0.).sqrt());
                local.push(origin + along + Vector3::from(reach));
                local.push(origin + along - Vector3::from(reach));
            }
            Some(around(local, s.transform()))
        }
        // Every section is a rational cubic between the contacts. Its middle poles leave them by
        // a third of the blended tangents over the blended weight.
        Surface::Fillet(s) => {
            let fillet = s.entity();
            let (tangents0, tangents1, weights) = fillet.section_coefficients();
            let (us, vs) = fillet.range_tuple();
            let inside = covers(us, (low.x, high.x)) && covers(vs, (low.y, high.y));
            if !inside || weights.iter().any(|&w| w.is_nan() || w <= 0.) {
                return None;
            }
            let contacts = [
                (Curve::PCurve(fillet.side_pcurve0()), tangents0),
                (Curve::PCurve(fillet.side_pcurve1()), tangents1),
            ];
            let mut points = Vec::new();
            for (contact, tangents) in contacts {
                let bounds: Bounds = curve_hull(&contact)?.iter().collect();
                let reach = tangents
                    .iter()
                    .zip(weights)
                    .map(|(t, w)| t.magnitude() / (3. * w));
                let reach = reach.fold(0., f64::max);
                let reach = Vector3::new(reach, reach, reach);
                points.extend(around(
                    Bounds::from_iter([bounds.min() - reach, bounds.max() + reach]),
                    s.transform(),
                ));
            }
            Some(points)
        }
    }
}

/// Points around the curve, or `None` if its geometry has no such bound here.
fn curve_hull(curve: &Curve) -> Option<Hull> {
    match curve {
        Curve::PCurve(c) => {
            let poles = c.curve().control_points();
            let reach: Domain = c.curve().is_clamped().then(|| poles.iter().collect())?;
            match &**c.surface() {
                Surface::Plane(plane) => Some(poles.iter().map(|p| plane.subs(p.x, p.y)).collect()),
                Surface::Extruded(s) => {
                    let base = continued_hull(s.entity_curve(), (reach.min().x, reach.max().x))?;
                    let ends = [reach.min().y, reach.max().y];
                    let ends = |p: &Point3| ends.map(|v| p + s.extruding_vector() * v);
                    Some(base.iter().flat_map(ends).collect())
                }
                surface => surface_hull(surface, &reach),
            }
        }
        // Nothing tells how far it runs past the domains of its surfaces.
        Curve::IntersectionCurve(_) => None,
        _ => hull([&curve.try_lift_up()?]),
    }
}

/// Whether `range` stays within `domain`, up to rounding.
fn covers(domain: (f64, f64), range: (f64, f64)) -> bool {
    let margin = TOLERANCE * (domain.1 - domain.0);
    domain.0 - margin <= range.0 && range.1 <= domain.1 + margin
}

/// Points around the curve, and around where `range` leaves its domain.
fn continued_hull(curve: &Curve, range: (f64, f64)) -> Option<Hull> {
    match curve {
        Curve::Line(_) | Curve::BSplineCurve(_) | Curve::NurbsCurve(_) => {
            hull([&continued(&curve.try_lift_up()?, range)?])
        }
        // An arc goes on around its circle.
        Curve::Conic(arc) => {
            let (a, b) = arc.range_tuple();
            let (start, end) = (range.0.min(a), range.1.max(b));
            let (start, end) = match arc.orientation() {
                true => (start, end),
                false => (a + b - end, a + b - start),
            };
            let turn = (start, end.min(start + TAU));
            let circle = TrimmedCurve::new(UnitCircle::new(), turn);
            let wider = Processor::with_transform(circle, *arc.transform());
            hull([&Curve::Conic(wider).try_lift_up()?])
        }
        _ => covers(curve.range_tuple(), range).then(|| curve_hull(curve))?,
    }
}

/// Extends the domain of a clamped spline to `range`. Out there it is evaluated as the
/// polynomials of its first and last pieces, whose poles follow from moving the end knots.
fn continued(row: &Row, range: (f64, f64)) -> Option<Row> {
    if !row.is_clamped() {
        return None;
    }
    let (a, b) = row.range_tuple();
    let degree = row.degree();
    let (mut knots, mut poles) = (row.knot_vec().to_vec(), row.control_points().clone());
    for (from, to) in [(a, range.0.min(a)), (b, range.1.max(b))] {
        if from != to {
            for left in (1..=degree).rev() {
                for i in 0..left {
                    let step = poles[i + 1] - poles[i];
                    poles[i] += step * ((to - from) / (knots[i + degree + 1] - from));
                }
            }
            knots[..=degree].fill(to);
        }
        // The other end comes first now, and is first again after its own turn.
        knots.reverse();
        poles.reverse();
    }
    Some(Row::new(knots.into(), poles))
}

/// The same surface with its domain extended to `ranges`, or as it is if that is no spline.
pub(in crate::fillet) fn continue_surface(
    surface: &Surface,
    ranges: [(f64, f64); 2],
) -> Option<Surface> {
    let Some(mut lifted) = lift_up(surface) else {
        return Some(surface.clone());
    };
    for range in ranges {
        let rows = (0..lifted.control_points()[0].len()).map(|j| lifted.row_curve(j));
        let rows: Vec<_> = rows
            .map(|row| continued(&row, range))
            .collect::<Option<_>>()?;
        let knots = (rows[0].knot_vec().clone(), lifted.knot_vecs().1.clone());
        let poles = (0..rows[0].control_points().len())
            .map(|i| rows.iter().map(|row| *row.control_point(i)).collect())
            .collect();
        lifted = BSplineSurface::new(knots, poles);
        lifted.swap_axes();
    }
    Some(match surface {
        Surface::BSplineSurface(_) => {
            let project = |row: &Vec<Vector4>| row.iter().map(|p| p.to_point()).collect();
            let poles = lifted.control_points().iter().map(project).collect();
            BSplineSurface::new(lifted.knot_vecs().clone(), poles).into()
        }
        _ => NurbsSurface::new(lifted).into(),
    })
}

/// The poles. Their convex hull contains the splines, and everything between rows of one surface,
/// only where the knots are clamped and every weight is positive.
fn hull<'a>(rows: impl IntoIterator<Item = &'a Row>) -> Option<Hull> {
    let mut hull = Vec::new();
    for row in rows {
        if !row.is_clamped() || row.degree() == 0 {
            return None;
        }
        for pole in row.control_points() {
            if pole.w.is_nan() || pole.w <= 0. {
                return None;
            }
            hull.push(pole.to_point());
        }
    }
    Some(hull)
}

/// A spline surface in homogeneous coordinates.
fn lift_up(surface: &Surface) -> Option<BSplineSurface<Vector4>> {
    match surface {
        Surface::BSplineSurface(s) => {
            let lift = |row: &Vec<Point3>| row.iter().map(|p| p.to_vec().extend(1.)).collect();
            let poles = s.control_points().iter().map(lift).collect();
            Some(BSplineSurface::new(s.knot_vecs().clone(), poles))
        }
        Surface::NurbsSurface(s) => Some(s.non_rationalized().clone()),
        _ => None,
    }
}

/// The poles of a spline surface as curves in `u`, and as curves in `v`.
fn rows(surface: &Surface) -> Option<[Vec<Row>; 2]> {
    let surface = lift_up(surface)?;
    let poles = surface.control_points();
    Some([
        (0..poles[0].len()).map(|j| surface.row_curve(j)).collect(),
        (0..poles.len()).map(|i| surface.column_curve(i)).collect(),
    ])
}

/// Bounds the distance from the splines, or from the surface they are the rows of, to the chords
/// between their ends. A spline differs from a linear function by a mean of the differences at
/// its poles, taken at the average of the knots inside each pole's support. In homogeneous
/// coordinates a point `q` on the chord also moves by `q` times the difference in weight.
fn deviation(rows: &[Row]) -> Option<f64> {
    let bounds: Bounds = hull(rows)?.iter().collect();
    let (center, radius) = (bounds.center().to_vec(), bounds.diagonal().magnitude() / 2.);
    let mut largest = 0_f64;
    let mut least_weight = f64::INFINITY;
    for row in rows {
        let (knots, poles, degree) = (row.knot_vec(), row.control_points(), row.degree());
        let (a, b) = row.range_tuple();
        let (first, last) = (poles[0], poles[poles.len() - 1]);
        for (i, &pole) in poles.iter().enumerate() {
            let average = knots[i + 1..=i + degree].iter().sum::<f64>() / degree as f64;
            let gap = pole - (first + (last - first) * ((average - a) / (b - a)));
            let moved = (gap.truncate() - center * gap.w).magnitude() + radius * gap.w.abs();
            largest = largest.max(moved);
            least_weight = least_weight.min(pole.w);
        }
    }
    Some(largest / least_weight)
}

/// Parameters from `start` to `end` that divide splines with common knots into pieces within
/// `tol` of their chords. Returns `None` where the poles do not bound the splines.
fn divide(mut rows: Vec<Row>, (start, end): (f64, f64), tol: f64) -> Option<Vec<f64>> {
    // Inserting knots takes a span shorter than `TOLERANCE` for empty.
    const LENGTH: f64 = 1e3;
    fn split(rows: Vec<Row>, range: (f64, f64), tol: f64, found: &mut Vec<f64>) -> Option<()> {
        let (a, b) = rows[0].range_tuple();
        let outside = b <= range.0 || range.1 <= a;
        if outside || b - a <= 1e-6 * LENGTH || deviation(&rows)? <= tol {
            return Some(());
        }
        // A cut right beside a knot would leave a span too short to use.
        let middle = (a + b) / 2.;
        let knots = rows[0].knot_vec().iter().copied();
        let middle = knots
            .filter(|knot| (knot - middle).abs() < (b - a) / 4.)
            .min_by(|s, t| (s - middle).abs().total_cmp(&(t - middle).abs()))
            .unwrap_or(middle);
        let mut before = rows;
        let after = before.iter_mut().map(|row| row.cut(middle)).collect();
        split(before, range, tol, found)?;
        found.push(middle);
        split(after, range, tol, found)
    }
    hull(&rows)?;
    let (a, b) = rows[0].range_tuple();
    let scale = LENGTH / (b - a);
    for row in &mut rows {
        row.parameter_transform(scale, -a * scale);
    }
    let mut found = Vec::new();
    let range = ((start - a) * scale, (end - a) * scale);
    split(rows, range, tol, &mut found)?;
    let found = found.into_iter().map(|t| a + t / scale);
    let inside = found.filter(|&t| start < t && t < end);
    Some(
        std::iter::once(start)
            .chain(inside)
            .chain(std::iter::once(end))
            .collect(),
    )
}

/// Parameters over `range` that follow all of the curve within `tol`. Returns `None` if it needs a
/// point that an intersection lacks.
fn divide_curve(curve: &Curve, range: (f64, f64), tol: f64) -> Option<Vec<f64>> {
    let general = || curve.parameter_division(range, tol).0;
    let starts = match curve {
        Curve::Conic(_) => return Some(general()),
        Curve::Line(_) | Curve::BSplineCurve(_) | Curve::NurbsCurve(_) => {
            let row = curve.try_lift_up();
            let division = row.and_then(|row| divide(vec![row], range, tol));
            return Some(division.unwrap_or_else(general));
        }
        Curve::PCurve(c) => grid_crossings(c.curve(), c.surface(), range, tol)?,
        Curve::IntersectionCurve(c) => divide_curve(c.leader(), range, tol)?,
    };
    // Between those, sample as the general mesher does.
    let mut division = vec![range.0];
    for piece in starts.windows(2) {
        let piece = (piece[0], piece[1]);
        let (piece, _) = algo::curve::try_parameter_division(curve, piece, tol)?;
        division.extend(&piece[1..]);
    }
    Some(division)
}

/// Divides a path in the parameters of `surface` until each piece crosses at most one line of
/// the surface's own division in either direction.
fn grid_crossings(
    path: &BSplineCurve<Point2>,
    surface: &Surface,
    range: (f64, f64),
    tol: f64,
) -> Option<Vec<f64>> {
    let knots = path.knot_vec().to_single_multi().0.into_iter();
    let mut ahead: Vec<_> = knots.filter(|&t| range.0 < t && t < range.1).collect();
    ahead.push(range.1);
    ahead.reverse();
    let grid = if matches!(surface, Surface::Fillet(_)) {
        Default::default()
    } else {
        let poles = path.roughly_bounding_box();
        let (a, b) = (poles.min(), poles.max());
        ResolvedSurface(surface.clone()).try_parameter_division(((a.x, b.x), (a.y, b.y)), tol)?
    };
    let cell = |t: f64| {
        let p = path.subs(t);
        [(&grid.0, p.x), (&grid.1, p.y)].map(|(lines, at)| lines.partition_point(|&s| s < at))
    };
    let mut division = vec![range.0];
    let mut from = range.0;
    while let Some(&to) = ahead.last() {
        let middle = (from + to) / 2.;
        let [p, q] = [cell(from), cell(to)];
        if (0..2).all(|i| p[i].abs_diff(q[i]) <= 1) || middle <= from || to <= middle {
            division.push(to);
            from = to;
            ahead.pop();
        } else {
            ahead.push(middle);
        }
    }
    Some(division)
}

/// A curve whose divisions follow all of its shape.
#[derive(Clone, Debug, ParametricCurve, BoundedCurve)]
struct ResolvedCurve(Curve);

impl ResolvedCurve {
    /// Returns `None` if an intersection has no point where its division at `tol` needs one.
    fn new(curve: &Curve, tol: f64) -> Option<Self> {
        if matches!(curve, Curve::IntersectionCurve(_)) {
            divide_curve(curve, curve.range_tuple(), tol)?;
        }
        Some(Self(curve.clone()))
    }
}

impl ParameterDivision1D for ResolvedCurve {
    type Point = Point3;
    fn parameter_division(&self, range: (f64, f64), tol: f64) -> (Vec<f64>, Vec<Point3>) {
        let division = self.try_parameter_division(range, tol);
        division.expect("unresolved curve sample")
    }
    fn try_parameter_division(
        &self,
        range: (f64, f64),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<Point3>)> {
        // The mesher halves its tolerance up to seven times to unfold triangles. Where that needs
        // a point that an intersection lacks, a coarser division still keeps the one requested.
        let division =
            (0..8).find_map(|k| divide_curve(&self.0, range, tol * f64::from(1 << k)))?;
        let points: Option<_> = division.iter().map(|&t| self.0.try_subs(t)).collect();
        Some((division, points?))
    }
}

/// A surface whose divisions follow all of its shape, except on rolling-ball blends.
#[derive(Clone, Debug, ParametricSurface, SearchParameterD2)]
struct ResolvedSurface(Surface);

impl ResolvedSurface {
    fn new(surface: &Surface, tol: f64) -> Option<Self> {
        match surface {
            Surface::Extruded(s) => drop(ResolvedCurve::new(s.entity_curve(), tol)?),
            Surface::RevolutedCurve(s) => drop(ResolvedCurve::new(s.entity().entity_curve(), tol)?),
            _ => {}
        }
        Some(Self(surface.clone()))
    }
}

impl ParametricSurface3D for ResolvedSurface {
    fn normal(&self, u: f64, v: f64) -> Vector3 { self.0.normal(u, v) }
}

impl ParameterDivision2D for ResolvedSurface {
    fn parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        let division = self.try_parameter_division(range, tol);
        division.expect("unresolved surface sample")
    }
    fn try_parameter_division(
        &self,
        range: ((f64, f64), (f64, f64)),
        tol: f64,
    ) -> Option<(Vec<f64>, Vec<f64>)> {
        match &self.0 {
            // A sphere has no division at a tolerance beyond its radius.
            Surface::Sphere(s) => {
                let hull = surface_hull(&self.0, &Domain::new());
                let bounds: Bounds = hull.iter().flatten().collect();
                s.try_parameter_division(range, tol.min(bounds.diagonal().magnitude() / 8.))
            }
            Surface::Extruded(s) => {
                let curve = ResolvedCurve(s.entity_curve().clone());
                ExtrudedCurve::by_extrusion(curve, s.extruding_vector())
                    .try_parameter_division(range, tol)
            }
            Surface::RevolutedCurve(s) => s
                .map_ref(|s| {
                    let curve = ResolvedCurve(s.entity_curve().clone());
                    RevolutedCurve::by_revolution(curve, s.origin(), s.axis())
                })
                .try_parameter_division(range, tol),
            surface => rows(surface)
                .and_then(|[us, vs]| {
                    // Both directions share the tolerance, unless one hardly needs it.
                    let left = |other: &[Row]| Some((tol - deviation(other)?).max(tol / 2.));
                    let (u_tol, v_tol) = (left(&vs)?, left(&us)?);
                    Some((divide(us, range.0, u_tol)?, divide(vs, range.1, v_tol)?))
                })
                .or_else(|| surface.try_parameter_division(range, tol)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Heights over nine evenly placed poles, with every bend before 0.5.
    fn wave(z: f64) -> BSplineCurve<Point3> {
        let heights = [0., 2., -1., 3., 0., 0., 0., 0., 0.];
        let poles = heights.iter().enumerate();
        let poles = poles.map(|(i, &y)| Point3::new(i as f64, y, z)).collect();
        let knots = [0., 0., 0., 0., 1., 2., 3., 4., 5., 6., 6., 6., 6.];
        BSplineCurve::new(knots.map(|t| t / 6.).to_vec().into(), poles)
    }

    fn weighted(curve: &BSplineCurve<Point3>, weights: [f64; 9]) -> NurbsCurve<Vector4> {
        let poles = curve.control_points().iter().zip(weights);
        let poles = poles.map(|(p, w)| (p.to_vec() * w).extend(w)).collect();
        NurbsCurve::new(BSplineCurve::new(curve.knot_vec().clone(), poles))
    }

    const WEIGHTS: [f64; 9] = [1., 4., 0.3, 2., 1., 5., 1., 0.5, 2.];

    fn wavy_surface() -> BSplineSurface<Point3> {
        let rows: Vec<_> = (0..4).map(|i| wave(i as f64 * i as f64)).collect();
        let points = rows.iter().enumerate().map(|(i, row)| {
            let lifted = row.control_points().iter();
            lifted
                .map(|p| p + Vector3::unit_y() * (i % 2) as f64)
                .collect()
        });
        let knots = (KnotVec::bezier_knot(3), rows[0].knot_vec().clone());
        BSplineSurface::new(knots, points.collect())
    }

    fn weighted_surface() -> NurbsSurface<Vector4> {
        let surface = wavy_surface();
        let row = |row: &Vec<Point3>| {
            let poles = row.iter().zip(WEIGHTS);
            poles.map(|(p, w)| (p.to_vec() * w).extend(w)).collect()
        };
        let poles = surface.control_points().iter().map(row).collect();
        NurbsSurface::new(BSplineSurface::new(surface.knot_vecs().clone(), poles))
    }

    fn placement() -> Matrix4 {
        Matrix4::from_translation(Vector3::new(7., -5., 3.))
            * Matrix4::from_axis_angle(Vector3::new(1., 2., -1.).normalize(), Rad(0.7))
            * Matrix4::from_nonuniform_scale(2., 0.5, 3.)
    }

    /// Checks that no point sticks out of the hull in any of many directions.
    fn assert_holds(hull: Option<Hull>, points: impl IntoIterator<Item = Point3>) {
        let (hull, points) = (hull.unwrap(), points.into_iter().collect::<Vec<_>>());
        let directions = (1..125).map(|i| [i % 5, i / 5 % 5, i / 25].map(|k| f64::from(k) - 2.));
        for direction in directions.map(Vector3::from) {
            let reach = |points: &[Point3]| {
                let heights = points.iter().map(|p| direction.dot(p.to_vec()));
                heights.fold(f64::NEG_INFINITY, f64::max)
            };
            assert!(reach(&points) < reach(&hull) + 1e-9, "{direction:?}");
        }
    }

    fn samples(curve: &Curve) -> Vec<Point3> {
        let (a, b) = curve.range_tuple();
        let at = |i: usize| curve.subs(a + (b - a) * i as f64 / 500.);
        (0..=500).map(at).collect()
    }

    #[test]
    fn boxes_hold_every_supported_curve() {
        let circle = Processor::new(TrimmedCurve::new(UnitCircle::new(), (0.3, 5.)));
        let path = |v: f64| {
            let poles = [(0.1, 0.), (0.4, v), (0.7, -v), (0.9, 0.5)];
            let poles = poles.map(|(x, y)| Point2::new(x, y)).to_vec();
            BSplineCurve::new(KnotVec::bezier_knot(3), poles)
        };
        let plane = Plane::new(
            Point3::new(1., 2., 3.),
            Point3::new(4., 2., 5.),
            Point3::new(0., 9., 3.),
        );
        let extruded = ExtrudedCurve::by_extrusion(
            Curve::from(weighted(&wave(0.), WEIGHTS)),
            Vector3::new(1., 2., 3.),
        );
        let curves: [Curve; 7] = [
            Line(Point3::new(1., 2., 3.), Point3::new(-4., 5., 0.)).into(),
            wave(1.).into(),
            weighted(&wave(1.), WEIGHTS).into(),
            circle.transformed(placement()).into(),
            Curve::PCurve(PCurve::new(path(2.), Box::new(plane.into()))),
            Curve::PCurve(PCurve::new(path(2.), Box::new(extruded.into()))),
            Curve::PCurve(PCurve::new(path(0.), Box::new(wavy_surface().into()))),
        ];
        for curve in curves {
            for curve in [curve.transformed(placement()), curve.inverse(), curve] {
                assert_holds(curve_hull(&curve), samples(&curve));
            }
        }
    }

    #[test]
    fn boxes_hold_curves_that_leave_the_domains_of_their_surfaces() {
        let mild = [1., 1.2, 0.9, 1.1, 1., 1.2, 1., 0.9, 1.];
        let wall = |profile| ExtrudedCurve::by_extrusion(profile, Vector3::new(1., 2., 3.));
        let row = |z: f64| weighted(&wave(z), mild).into_non_rationalized();
        let rows = [0., 1., 4.].map(row);
        let knots = (KnotVec::bezier_knot(2), rows[0].knot_vec().clone());
        let poles = rows.iter().map(|row| row.control_points().clone());
        let rational = NurbsSurface::new(BSplineSurface::new(knots, poles.collect()));
        let turned = RevolutedCurve::by_revolution(
            wave(1.).into(),
            Point3::new(1., 2., 0.),
            Vector3::new(1., -1., 2.),
        );
        let arc = |range| {
            let arc = TrimmedCurve::new(UnitCircle::new(), range);
            Curve::Conic(Processor::with_transform(arc, placement()))
        };
        let surfaces: [Surface; 9] = [
            wall(arc((0., 1.))).into(),
            wall(arc((0.1, 1.)).inverse()).into(),
            wall(arc((0.1, 6.))).into(),
            wall(Line(Point3::origin(), Point3::new(1., 2., 0.)).into()).into(),
            wall(wave(0.).into()).into(),
            wall(weighted(&wave(0.), mild).into()).into(),
            wavy_surface().into(),
            rational.into(),
            Processor::new(turned).into(),
        ];
        let paths = [
            [(-0.03, -0.02), (0.4, 0.3), (0.9, 0.6), (1.02, 1.03)],
            [(1.02, 0.5), (0.8, 1.01), (0.5, 1.03), (0.5, 0.9)],
        ];
        for (surface, path) in surfaces.iter().flat_map(|s| paths.map(|path| (s, path))) {
            let poles = path.map(|(u, v)| Point2::new(u, v)).to_vec();
            let path = BSplineCurve::new(KnotVec::bezier_knot(3), poles);
            let curve = Curve::PCurve(PCurve::new(path, Box::new(surface.clone())));
            for curve in [curve.transformed(placement()), curve] {
                assert_holds(curve_hull(&curve), samples(&curve));
            }
        }
    }

    fn supported_surfaces() -> [Surface; 7] {
        let turned = |profile: Curve| {
            let axis = Vector3::new(1., -1., 2.);
            let turned = RevolutedCurve::by_revolution(profile, Point3::new(1., 2., 0.), axis);
            Processor::new(turned)
        };
        // A fillet bends between a wavy wall and its flat end, whose contacts are both curves.
        let wall = ExtrudedCurve::by_extrusion(wave(0.).into(), Vector3::unit_z());
        let rolling = RbfSurface::new(
            Curve::from(wave(0.)),
            Surface::from(wall),
            Surface::from(Plane::xy()),
            0.05,
        );
        let fillet =
            ApproxFilletSurface::approx_rolling_ball_fillet(&rolling, (0., 1.), 0.01).unwrap();
        [
            ExtrudedCurve::by_extrusion(
                weighted(&wave(1.), WEIGHTS).into(),
                Vector3::new(1., 2., 3.),
            )
            .into(),
            Surface::Fillet(Processor::new(fillet.into())),
            wavy_surface().into(),
            weighted_surface().into(),
            Processor::new(Sphere::new(Point3::new(1., 2., 3.), 4.)).into(),
            turned(wave(1.).into()).into(),
            turned(weighted(&wave(1.), WEIGHTS).into()).into(),
        ]
    }

    #[test]
    fn boxes_hold_every_supported_surface() {
        for surface in supported_surfaces() {
            for surface in [surface.transformed(placement()), surface.inverse(), surface] {
                let (us, vs) = surface.try_range_tuple();
                let ((a, b), (c, d)) = (us.unwrap(), vs.unwrap());
                let at = |i: usize, n: usize| i as f64 / n as f64;
                let points = (0..=100 * 100).map(|i| {
                    let (u, v) = (at(i / 101, 99).min(1.), at(i % 101, 100));
                    surface.subs(a + (b - a) * u, c + (d - c) * v)
                });
                assert_holds(surface_hull(&surface, &Domain::new()), points);
            }
        }
    }

    #[test]
    fn pieces_hold_every_supported_surface() {
        for surface in supported_surfaces() {
            for surface in [surface.transformed(placement()), surface.inverse(), surface] {
                let (us, vs) = surface.try_range_tuple();
                let mut pieces = Pieces::Curved(
                    Box::new(ResolvedSurface(surface.clone())),
                    vec![(us.unwrap(), vs.unwrap())],
                );
                for tol in [3., 0.3, 0.03] {
                    let parts = pieces.divide(tol);
                    for (((a, b), (c, d)), extent) in &parts {
                        let (corners, _) = extent.hull.as_ref().unwrap();
                        for i in 0..=36 {
                            let [s, t] = [i / 7, i % 7].map(|k| f64::from(k).min(6.) / 6.);
                            let p = surface.subs(a + (b - a) * s, c + (d - c) * t);
                            assert!(!are_apart(&[p], corners, 2. * tol), "{tol} {p:?}");
                        }
                    }
                    // Later divisions start from the parts that are still close.
                    let close: Vec<_> = (0..parts.len()).map(|i| i % 3 == 0).collect();
                    pieces.keep(parts, close);
                }
            }
        }
    }

    #[test]
    fn divisions_report_a_missing_point_of_the_generating_intersection() {
        let at = |x: f64| Point3::new(x, 0., 2.);
        let level = Plane::new(at(0.), at(1.), at(0.) + Vector3::unit_y());
        for stop in [false, true] {
            let (start, end) = if stop { (1.5, 1.5) } else { (1.4, 1.7) };
            let knots = KnotVec::from(vec![0., 0., 0.4, 0.7, 1., 1.]);
            let leader = BSplineCurve::new(knots, vec![at(1.), at(start), at(end), at(2.)]);
            let profile = Curve::IntersectionCurve(IntersectionCurve::new(
                Box::new(level.into()),
                Box::new(Plane::zx().into()),
                Box::new(leader.into()),
            ));
            let is_missing = |curve: &Curve, range| {
                let division = ResolvedCurve(curve.clone()).try_parameter_division(range, 0.01);
                division.is_none()
            };
            assert_eq!(is_missing(&profile, (0., 1.)), stop);
            assert!(!is_missing(&profile, (0., 0.3)));

            let extruded = ExtrudedCurve::by_extrusion(profile.clone(), Vector3::unit_y());
            let turned =
                RevolutedCurve::by_revolution(profile, Point3::origin(), Vector3::unit_z());
            let turned = Surface::from(Processor::new(turned));
            let moved = turned.transformed(placement());
            for wall in [extruded.into(), moved, turned.inverse()] {
                assert_eq!(ResolvedSurface::new(&wall, 0.01).is_none(), stop);
                let surface = ResolvedSurface(wall.clone());
                let division = surface.try_parameter_division(((0., 1.), (0., 1.)), 0.01);
                assert_eq!(division.is_none(), stop);

                let poles = [(0.1, 0.1), (0.5, 0.9), (0.9, 0.1)]
                    .map(Point2::from)
                    .to_vec();
                let path = BSplineCurve::new(KnotVec::bezier_knot(2), poles);
                let on_wall = Curve::PCurve(PCurve::new(path, Box::new(wall)));
                assert_eq!(is_missing(&on_wall, (0., 1.)), stop);
            }
        }
    }

    #[test]
    fn hulls_are_apart_up_to_their_distance() {
        let block = |low: f64, high: f64| {
            let ends = [low, high].map(|t| Point3::new(t, t, t));
            corners(Bounds::from_iter(ends)).collect::<Hull>()
        };
        let place = |hull: Hull| -> Hull {
            let turn = Matrix4::from_axis_angle(Vector3::new(1., 2., -1.).normalize(), Rad(0.7));
            hull.iter().map(|&p| turn.transform_point(p)).collect()
        };
        let (a, b) = (place(block(0., 1.)), place(block(3., 7.)));
        let distance = 2. * f64::sqrt(3.);
        assert!(are_apart(&a, &b, 0.99 * distance) && are_apart(&b, &a, 0.99 * distance));
        assert!(!are_apart(&a, &b, 1.01 * distance) && !are_apart(&b, &a, 1.01 * distance));
        for other in [block(0.5, 7.), block(0.2, 0.4), block(1., 2.)] {
            assert!(!are_apart(&a, &place(other), 0.));
        }
    }

    #[test]
    fn a_box_around_the_edges_holds_a_trimmed_wall_and_its_flat_end() {
        let (low, high) = (Point3::new(0., -9., 0.), Point3::new(8., -9., 0.));
        let v = builder::vertices([low, high, wave(0.).back(), wave(0.).front()]);
        let wire = wire![
            builder::line(&v[0], &v[1]),
            builder::line(&v[1], &v[2]),
            Edge::new(&v[3], &v[2], wave(0.).into()).inverse(),
            builder::line(&v[3], &v[0]),
        ];
        let end = builder::try_attach_plane(&[wire]).unwrap();
        let solid: Solid = builder::tsweep(&end, Vector3::new(1., 0., 5.));
        let solid = builder::transformed(&solid, placement());
        for face in solid.face_iter() {
            let mesh = shell![face.clone()].triangulation(1e-2);
            let mesh = mesh[0].surface().unwrap();
            assert_holds(face_hull(face, |_| None), mesh.positions().iter().copied());
        }
    }

    /// The top and the pockets are bounded by intersection curves, which have no hull themselves.
    #[test]
    fn no_face_of_a_drilled_block_needs_a_mesh() {
        let corners = [Point3::origin(), Point3::new(9., 9., 2.)];
        let mut solid: Solid = primitive::cuboid(BoundingBox::from_iter(corners));
        for (x, y, z) in [(3., 3., -1.), (6., 3., 1.), (3., 6., 1.), (6., 6., -1.)] {
            let start = builder::vertex(Point3::new(x + 1., y, z));
            let center = Point3::new(x, y, z);
            let rim: Wire = builder::rsweep(&start, center, Vector3::unit_z(), Rad(7.), 2);
            let disc = builder::try_attach_plane(&[rim]).unwrap();
            let drill = builder::tsweep(&disc, Vector3::unit_z() * 4.);
            solid = crate::try_subtract(&solid, &drill, 0.01).unwrap();
        }
        // Cuts at other angles leave such edges.
        let round = |edge: &Edge| matches!(edge.curve(), Curve::Conic(_));
        let mut crossings = 0;
        for edge in solid.edge_iter().filter(round) {
            let shares = |face: &&Face| face.edge_iter().any(|e| e.id() == edge.id());
            let sides: Vec<_> = solid.face_iter().filter(shares).collect();
            let [a, b] = [0, 1].map(|i| Box::new(sides[i].surface()));
            let leader = Box::new(edge.curve());
            edge.set_curve(Curve::IntersectionCurve(IntersectionCurve::new(
                a, b, leader,
            )));
            crossings += 1;
        }
        assert!(crossings > 0);
        for motion in [Matrix4::identity(), placement()] {
            let solid = builder::transformed(&solid, motion);
            let sharp = |e: &Edge| matches!(e.curve(), Curve::Line(_));
            let edge = solid.edge_iter().find(sharp).unwrap().id();
            let result = crate::fillet::try_chamfer_solid_edge(&solid, edge, 0.1, 0.1, 1e-3);
            let result = result.unwrap();
            assert_eq!(result.generated_faces.len(), 1);
            let faces: Vec<_> = result.solid.face_iter().collect();
            assert_eq!(close_pairs(&faces, faces.len() - 1, 2e-3), []);
        }
    }

    #[test]
    fn poles_that_do_not_bound_give_no_box() {
        let mut negative = WEIGHTS;
        negative[3] = -0.05;
        let curve = weighted(&wave(0.), negative);
        // Why: this curve really leaves the box of its projected poles.
        let poles = curve.roughly_bounding_box();
        let curve = Curve::from(curve);
        assert!(samples(&curve).iter().any(|p| !poles.contains(*p)));
        assert!(curve_hull(&curve).is_none());
        let extruded = ExtrudedCurve::by_extrusion(curve.clone(), Vector3::unit_z());
        let path = BSplineCurve::from(Line(Point2::new(0., 0.), Point2::new(1., 0.)));
        let on_wall = PCurve::new(path, Box::new(Surface::from(extruded)));
        assert!(curve_hull(&Curve::PCurve(on_wall)).is_none());
        let turned = RevolutedCurve::by_revolution(curve, Point3::origin(), Vector3::unit_x());
        assert!(surface_hull(&Processor::new(turned).into(), &Domain::new()).is_none());

        let lifted = weighted(&wave(0.), WEIGHTS).into_non_rationalized();
        assert!(continued(&lifted, (-0.3, 1.)).is_some_and(|row| hull([&row]).is_none()));

        let poles = wave(3.).control_points()[..6].to_vec();
        let unclamped = BSplineCurve::new(KnotVec::uniform_knot(2, 3), poles.clone());
        assert!(curve_hull(&unclamped.into()).is_some());
        let knots: Vec<f64> = (0..9).map(f64::from).collect();
        let unclamped = Curve::from(BSplineCurve::new(knots.into(), poles.clone()));
        assert!(curve_hull(&unclamped).is_none());
        let rows = vec![poles.clone(), poles];
        let knots = (
            KnotVec::bezier_knot(1),
            KnotVec::from(vec![0., 1., 2., 3., 4., 5., 6., 7., 8.]),
        );
        let surface = BSplineSurface::new(knots, rows).into();
        assert!(surface_hull(&surface, &Domain::new()).is_none());
    }

    #[test]
    fn divisions_keep_splines_within_the_tolerance_of_their_chords() {
        let curves: [Curve; 2] = [wave(0.).into(), weighted(&wave(0.), WEIGHTS).into()];
        for (curve, scale) in curves.iter().flat_map(|c| [1e-3, 1., 1e3].map(|s| (c, s))) {
            let curve = curve.transformed(Matrix4::from_scale(scale));
            for tol in [0.1, 1e-3].map(|t| t * scale) {
                let whole = curve.range_tuple();
                for range in [whole, (0.21, 0.4)] {
                    let division = divide_curve(&curve, range, tol).unwrap();
                    assert_eq!((division[0], *division.last().unwrap()), range);
                    assert!(division.windows(2).all(|t| t[0] < t[1]));
                    let mut worst = 0_f64;
                    for t in division.windows(2) {
                        let (a, b) = (curve.subs(t[0]), curve.subs(t[1]));
                        for i in 0..=20 {
                            let p = curve.subs(t[0] + (t[1] - t[0]) * i as f64 / 20.);
                            let along = (p - a).dot(b - a) / (b - a).magnitude2();
                            worst = worst.max(p.distance(a + (b - a) * along.clamp(0., 1.)));
                        }
                    }
                    assert!(worst <= tol, "{worst} {tol}");
                    // The bound is not wasteful either.
                    assert!(worst > 0.1 * tol, "{worst} {tol}");
                }
            }
        }
    }

    #[test]
    fn divisions_keep_surfaces_within_the_tolerance_of_their_cells() {
        for surface in [
            Surface::from(wavy_surface()),
            Surface::from(weighted_surface()),
        ] {
            let tol = 0.05;
            let (us, vs) = surface.try_range_tuple();
            let range = (us.unwrap(), vs.unwrap());
            let (us, vs) = ResolvedSurface(surface.clone()).parameter_division(range, tol);
            for u in us.windows(2) {
                for v in vs.windows(2) {
                    let corner = |i: usize, j: usize| surface.subs(u[i], v[j]);
                    let twist = (corner(0, 0) - corner(0, 1)) - (corner(1, 0) - corner(1, 1));
                    let normal = (corner(1, 0) - corner(0, 0)).cross(corner(0, 1) - corner(0, 0));
                    for (s, t) in [(0.5, 0.5), (0.3, 0.6), (0.8, 0.1)] {
                        let p = surface.subs(u[0] + (u[1] - u[0]) * s, v[0] + (v[1] - v[0]) * t);
                        let gap = (p - corner(0, 0)).dot(normal.normalize()).abs();
                        assert!(gap <= tol + twist.magnitude(), "{gap}");
                    }
                }
            }
        }
    }
}
