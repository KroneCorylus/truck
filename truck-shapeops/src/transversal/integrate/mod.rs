mod sweep;
pub use sweep::{try_sweep_along_wire, SweepFace, SweepResult};
mod partition;
pub use partition::{
    try_split_shell, try_split_shell_by_plane, try_trim_shell, FaceOrigin, ShellPartition,
};
mod analytic;
mod components;
mod spherical_pocket;
mod through_hole;
pub use components::{solid_components, try_solid_components};
use rustc_hash::FxHashMap as HashMap;
use std::result::Result;
use truck_base::diagnostics::{Code, Diagnostic};

use crate::alternative::Alternative;
use crate::profile::{self, Stage};

use super::*;
use truck_geometry::prelude::*;
use truck_meshalgo::{prelude::*, tessellation::try_triangulation};
use truck_topology::*;

/// Only solids consisting of faces whose surface is implemented this trait can be used for set operations.
pub trait ShapeOpsSurface:
    ParametricSurface3D
    + ParameterDivision2D
    + SearchParameter<D2, Point = Point3>
    + SearchNearestParameter<D2, Point = Point3>
    + Invertible
    + Send
    + Sync
    + 'static {
}
impl<S> ShapeOpsSurface for S where S: ParametricSurface3D
        + ParameterDivision2D
        + SearchParameter<D2, Point = Point3>
        + SearchNearestParameter<D2, Point = Point3>
        + Invertible
        + Send
        + Sync
        + 'static
{
}

/// Only solids consisting of edges whose curve is implemented this trait can be used for set operations.
pub trait ShapeOpsCurve<S: ShapeOpsSurface>:
    ParametricCurve3D
    + ParameterDivision1D<Point = Point3>
    + Cut
    + Invertible
    + From<IntersectionCurve<BSplineCurve<Point3>, S, S>>
    + SearchParameter<D1, Point = Point3>
    + SearchNearestParameter<D1, Point = Point3>
    + Send
    + Sync
    + 'static {
}
impl<C, S: ShapeOpsSurface> ShapeOpsCurve<S> for C where C: ParametricCurve3D
        + ParameterDivision1D<Point = Point3>
        + Cut
        + Invertible
        + From<IntersectionCurve<BSplineCurve<Point3>, S, S>>
        + SearchParameter<D1, Point = Point3>
        + SearchNearestParameter<D1, Point = Point3>
        + Send
        + Sync
        + 'static
{
}

type AltCurveShell<C, S> =
    Shell<Point3, Alternative<C, IntersectionCurve<PolylineCurve<Point3>, S, S>>, S>;
type AltCurveFace<C, S> =
    Face<Point3, Alternative<C, IntersectionCurve<PolylineCurve<Point3>, S, S>>, S>;

type AltEdgeID<C, S> = EdgeID<Alternative<C, IntersectionCurve<PolylineCurve<Point3>, S, S>>>;

struct OriginalTopology<C, S> {
    vertices: HashMap<VertexID<Point3>, Vertex<Point3>>,
    edges: HashMap<AltEdgeID<C, S>, Edge<Point3, C>>,
    faces: HashMap<FaceID<S>, Face<Point3, C, S>>,
}

impl<C, S> Default for OriginalTopology<C, S> {
    fn default() -> Self {
        Self {
            vertices: HashMap::default(),
            edges: HashMap::default(),
            faces: HashMap::default(),
        }
    }
}

impl<C, S> OriginalTopology<C, S> {
    fn insert(&mut self, original: &Shell<Point3, C, S>, mapped: &AltCurveShell<C, S>) {
        for (original, mapped) in original.iter().zip(mapped) {
            self.faces.insert(original.id(), original.clone());
            for (a, b) in original
                .absolute_boundaries()
                .iter()
                .flatten()
                .zip(mapped.absolute_boundaries().iter().flatten())
            {
                self.edges.insert(b.id(), a.absolute_clone());
                self.vertices
                    .insert(b.absolute_front().id(), a.absolute_front().clone());
                self.vertices
                    .insert(b.absolute_back().id(), a.absolute_back().clone());
            }
        }
    }
}

// A fitted leader may still cross a singularity between the solved samples.
// Check new implicit cuts at the requested resolution and cache the division.
fn validate_cut(curve: &dyn std::any::Any, tol: f64) -> Result<(), Diagnostic> {
    if let Some(truck_modeling::Curve::IntersectionCurve(c)) = curve.downcast_ref() {
        let (a, b) = c.range_tuple();
        // Use the same stations as surface inclusion, then the adaptive mesh samples.
        if (1..32).any(|i| c.try_subs(a + (b - a) * i as f64 / 32.).is_none())
            || c.try_parameter_division((a, b), tol).is_none()
        {
            return Err(Diagnostic::new(
                Code::ProjectionFailed,
                "boolean",
                "fit_curves",
            ));
        }
    }
    Ok(())
}

fn convert_shell<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    altshell: &AltCurveShell<C, S>,
    mut original: OriginalTopology<C, S>,
    sources: &HashMap<FaceID<S>, FaceID<S>>,
    tol: f64,
) -> Result<Shell<Point3, C, S>, Diagnostic> {
    // A coincident-face cut and a transverse cut can name the same seam independently.
    // Only sew opposite open edges with identical vertices and numerically identical curves.
    let mut seams: HashMap<_, Vec<_>> = HashMap::default();
    for edge in altshell.extract_boundaries().iter().flatten() {
        let ends = (edge.front().id(), edge.back().id());
        let reverse = (ends.1, ends.0);
        let key = if seams.contains_key(&reverse) {
            reverse
        } else {
            ends
        };
        seams.entry(key).or_default().push(edge.clone());
    }
    let mut aliases = HashMap::default();
    for edges in seams.values_mut().filter(|edges| edges.len() == 2) {
        if edges[0].front() != edges[1].back() || edges[0].back() != edges[1].front() {
            continue;
        }
        edges.sort_by_key(|edge| {
            (
                !original.edges.contains_key(&edge.id()),
                matches!(edge.curve(), Alternative::SecondType(_)),
            )
        });
        let source = edges[0].curve();
        let other = edges[1].curve();
        let (a, b) = other.range_tuple();
        if [0., 0.25, 0.5, 0.75, 1.].into_iter().all(|f| {
            let Some(p) = other.try_subs(a + (b - a) * f) else {
                return false;
            };
            loops_store::curve_parameter_with_tolerance(
                &source,
                p,
                BOOLEAN_IDENTITY * (1. + p.to_vec().magnitude()),
            )
            .is_some()
        }) {
            aliases.insert(edges[1].id(), edges[0].absolute_clone());
        }
    }
    altshell
        .iter()
        .map(|face| {
            let wires = face
                .absolute_boundaries()
                .iter()
                .map(|wire| {
                    wire.iter()
                        .map(|edge| {
                            let canonical = aliases.get(&edge.id()).map(|canonical| {
                                if edge.orientation()
                                    == (edge.absolute_front() == canonical.absolute_front())
                                {
                                    canonical.clone()
                                } else {
                                    canonical.inverse()
                                }
                            });
                            let edge = canonical.as_ref().unwrap_or(edge);
                            let mapped = if let Some(mapped) = original.edges.get(&edge.id()) {
                                mapped.clone()
                            } else {
                                let ends = [edge.absolute_front(), edge.absolute_back()].map(|v| {
                                    original
                                        .vertices
                                        .entry(v.id())
                                        .or_insert_with(|| Vertex::new(v.point()))
                                        .clone()
                                });
                                let curve = match edge.curve() {
                                    Alternative::FirstType(curve) => curve,
                                    Alternative::SecondType(ic) => {
                                        let leader = try_smooth_leader(&ic)?;
                                        let fitted = C::from(IntersectionCurve::new(
                                            ic.surface0().clone(),
                                            ic.surface1().clone(),
                                            leader,
                                        ));
                                        validate_cut(&fitted, tol)?;
                                        fitted
                                    }
                                };
                                let mapped = Edge::debug_new(&ends[0], &ends[1], curve);
                                original.edges.insert(edge.id(), mapped.clone());
                                mapped
                            };
                            Ok(if edge.orientation() {
                                mapped
                            } else {
                                mapped.inverse()
                            })
                        })
                        .collect::<Result<Wire<_, _>, Diagnostic>>()
                })
                .collect::<Result<Vec<_>, _>>()?;
            if let Some(source) = sources
                .get(&face.id())
                .and_then(|id| original.faces.get(id))
            {
                if source.absolute_boundaries() == &wires
                    && source.orientation() == face.orientation()
                {
                    return Ok(source.clone());
                }
            }
            let mut mapped = Face::debug_new(wires, face.surface());
            if !face.orientation() {
                mapped.invert();
            }
            Ok(mapped)
        })
        .collect()
}

/// A cubic B-spline through the exact intersection points at the vertices of the leading
/// polyline of `ic`, parametrized by chord length.
///
/// The final curve projects this leader onto the intersection inside the plane normal to the
/// leader's tangent, so the leader must follow the intersection smoothly: a wiggle of the size
/// of the tolerance makes the projected points zigzag, or the projection fail.
pub(crate) fn try_smooth_leader<S: ShapeOpsSurface>(
    ic: &IntersectionCurve<PolylineCurve<Point3>, S, S>,
) -> Result<BSplineCurve<Point3>, Diagnostic> {
    let (t0, t1) = ic.range_tuple();
    let mut params = vec![t0];
    let mut t = t0.floor() + 1.0;
    while t < t1 && !t.near(&t1) {
        if !t.near(&t0) {
            params.push(t);
        }
        t += 1.0;
    }
    params.push(t1);
    let point_at = |t| {
        ic.search_triple(t, 100).map(|(p, _, _)| p).ok_or_else(|| {
            let mut e = Diagnostic::new(Code::ProjectionFailed, "boolean", "fit_curves");
            e.context.station = Some(t);
            e
        })
    };
    let mut points: Vec<Point3> = Vec::with_capacity(params.len());
    for &t in &params {
        let p = point_at(t)?;
        if points.last().is_none_or(|q| !q.near(&p)) {
            points.push(p);
        }
    }
    // Model-space sample thinning must not erase an entire short cut edge.
    if points.len() < 2 {
        points.clear();
        for t in params {
            let p = point_at(t)?;
            if points.last().is_none_or(|q| !q.near2(&p)) {
                points.push(p);
            }
        }
    }
    let n = points.len();
    if n < 2 {
        return Err(Diagnostic::new(
            Code::DegenerateCurve,
            "boolean",
            "fit_curves",
        ));
    }
    let mut chord = vec![0.0];
    for w in points.windows(2) {
        chord.push(chord[chord.len() - 1] + w[0].distance(w[1]));
    }
    let singular_end = [t0, t1].into_iter().any(|t| {
        ic.search_triple(t, 100).is_some_and(|(_, a, b)| {
            ic.surface0()
                .normal(a.x, a.y)
                .cross(ic.surface1().normal(b.x, b.y))
                .so_small()
        })
    });
    // A cubic leader can overshoot a tangent crossing and put its projection plane
    // beyond both supports. Chord planes stay between the verified branch samples.
    let degree = if singular_end { 1 } else { 3.min(n - 1) };
    let mut knots = vec![chord[0]; degree + 1];
    knots.extend((1..n - degree).map(|j| chord[j..j + degree].iter().sum::<f64>() / degree as f64));
    knots.extend(vec![chord[n - 1]; degree + 1]);
    let parameter_points: Vec<_> = chord.into_iter().zip(points).collect();
    BSplineCurve::try_interpole(KnotVec::from(knots), parameter_points).map_err(|e| {
        Diagnostic::new(Code::CurveFittingFailed, "boolean", "fit_curves").with_coded_source(e)
    })
}

/// A point inside `face`, away from its boundary: the centroid of a triangle of its mesh.
///
/// Boundary vertices are unusable for inside-outside tests since they lie on the other shell
/// whenever a cut ran through them.
fn interior_point<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    face: &AltCurveFace<C, S>,
    tol: f64,
) -> Option<Point3> {
    let shell: AltCurveShell<C, S> = vec![face.clone()].into();
    let mesh = shell.triangulation(tol)[0].surface()?;
    let positions = mesh.positions();
    let triangle = mesh.faces().tri_faces().first()?;
    let sum = triangle
        .iter()
        .fold(Vector3::zero(), |sum, v| sum + positions[v.pos].to_vec());
    Some(Point3::from_vec(sum / 3.0))
}

/// Sorts the faces whose status the cuts left undecided into `and` (inside the other solid) or
/// `or` (outside), by ray casting from an interior point against the meshes of the other
/// solid's boundary shells.
///
/// The signed crossing count of a ray from a point inside a closed mesh is 1. An inverted mesh,
/// the complement of a solid, has its interior where the count is 0, and −1 inside the
/// original solid. The nesting of the operand boundaries determines which case applies.
fn classify_unknown<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    unknown: AltCurveShell<C, S>,
    other: &[PolygonMesh],
    and: &mut AltCurveShell<C, S>,
    or: &mut AltCurveShell<C, S>,
    tol: f64,
    inverted: bool,
) -> Option<()> {
    let inside_count = if inverted { 0 } else { 1 };
    unknown.into_iter().try_for_each(|face| {
        let pt = interior_point(&face, tol)?;
        let dir = hash::take_one_unit(pt);
        let crossings: isize = other
            .iter()
            .map(|mesh| mesh.signed_crossing_faces(pt, dir))
            .sum();
        if crossings >= inside_count {
            and.push(face);
        } else {
            or.push(face);
        }
        Some(())
    })
}

type AltClassification<C, S> = faces_classification::FacesClassification<
    Point3,
    Alternative<C, IntersectionCurve<PolylineCurve<Point3>, S, S>>,
    S,
>;

struct DividedBoundaries<C, S> {
    classes: [AltClassification<C, S>; 2],
    sources: HashMap<FaceID<S>, FaceID<S>>,
    original: OriginalTopology<C, S>,
}

fn divide_boundaries<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shells: [&Shell<Point3, C, S>; 2],
    poly_shells: [&Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>; 2],
    tol: f64,
    divide_cutter: bool,
) -> Result<DividedBoundaries<C, S>, Diagnostic> {
    let [shell0, shell1] = shells;
    let [poly_shell0, poly_shell1] = poly_shells;
    let altshell0: AltCurveShell<C, S> =
        shell0.mapped(|x| *x, |c| Alternative::FirstType(c.clone()), Clone::clone);
    let altshell1: AltCurveShell<C, S> =
        shell1.mapped(|x| *x, |c| Alternative::FirstType(c.clone()), Clone::clone);
    let mut original = OriginalTopology::default();
    original.insert(shell0, &altshell0);
    original.insert(shell1, &altshell1);
    let start = profile::now();
    let quadruple =
        loops_store::try_create_loops_stores(&altshell0, poly_shell0, &altshell1, poly_shell1, tol);
    profile::lap(Stage::LoopsStore, start);
    let loops_store::LoopsStoreQuadruple {
        geom_loops_store0: loops_store0,
        geom_loops_store1: loops_store1,
        crosses_seam,
        ..
    } = quadruple?;
    let start = profile::now();
    let mut sources = HashMap::default();
    let mut cls0 = divide_face::try_divide_faces(&altshell0, &loops_store0, tol, |id, i| {
        sources.insert(id, shell0[i].id());
    })
    .map_err(|e| e.operand(0))?;
    if !crosses_seam {
        cls0.integrate_by_component();
    }
    let mut cls1 = if divide_cutter {
        divide_face::try_divide_faces(&altshell1, &loops_store1, tol, |id, i| {
            sources.insert(id, shell1[i].id());
        })
        .map_err(|e| e.operand(1))?
    } else {
        faces_classification::FacesClassification::default()
    };
    if !crosses_seam {
        cls1.integrate_by_component();
    }
    profile::lap(Stage::Division, start);
    Ok(DividedBoundaries {
        classes: [cls0, cls1],
        sources,
        original,
    })
}

struct FaceHistory<'a, S> {
    faces: &'a mut HashMap<FaceID<S>, FaceID<S>>,
    replace_unchanged: bool,
}

/// Cuts the complete boundaries `shell0` and `shell1` against each other and sorts the pieces into those inside the
/// other solid (`[0]`) and those outside (`[1]`).
///
/// `tol` does two jobs: both shells are triangulated at `tol`, which seeds the face pairing
/// and the interference polylines, and the edges are sampled at `tol` when the faces are
/// divided and the leftover pieces classified. Division traces the new cut edges through the
/// intersection points their polylines already hold instead. Coincidence of points, vertex
/// snapping and the bounding-box slack in `loops_store` and `polyline_construction` use the
/// global `TOLERANCE`.
fn process_boundaries<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shells: [&Shell<Point3, C, S>; 2],
    tol: f64,
    poly_shells: [&Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>; 2],
    meshes: [&[PolygonMesh]; 2],
    inverted: [bool; 2],
    intersection: bool,
    history: &mut Option<FaceHistory<'_, S>>,
) -> Result<(Shell<Point3, C, S>, bool), Diagnostic> {
    let [meshes0, meshes1] = meshes;
    let DividedBoundaries {
        classes: [cls0, cls1],
        sources,
        original,
    } = divide_boundaries(shells, poly_shells, tol, true)?;
    let start = profile::now();
    let [mut and0, mut or0, unknown0] = cls0.and_or_unknown();
    let outside0 = or0.len();
    classify_unknown(unknown0, meshes1, &mut and0, &mut or0, tol, inverted[1]).ok_or_else(
        || Diagnostic::new(Code::ClassificationFailed, "boolean", "classify_faces").operand(0),
    )?;
    let [mut and1, mut or1, unknown1] = cls1.and_or_unknown();
    classify_unknown(unknown1, meshes0, &mut and1, &mut or1, tol, inverted[0]).ok_or_else(
        || Diagnostic::new(Code::ClassificationFailed, "boolean", "classify_faces").operand(1),
    )?;
    profile::lap(Stage::Classification, start);
    // Against a complemented cutter, excluded target faces and cutter faces inside
    // the target witness material removal. A same-normal contact is `Both` on the
    // target and its duplicate is `Neither` on the cutter, so neither counts here.
    let removed_material =
        cls0.excludes_first_material() || or0.len() > outside0 || !and1.is_empty();
    let shell = if intersection {
        and0.append(&mut and1);
        and0
    } else {
        or0.append(&mut or1);
        or0
    };
    let start = profile::now();
    let mut original = original;
    // Blend history records a replacement for every surviving operand face.
    if history
        .as_ref()
        .is_some_and(|history| history.replace_unchanged)
    {
        original.faces.clear();
    }
    let converted = convert_shell(&shell, original, &sources, tol)?;
    if let Some(history) = history {
        history.faces.extend(
            shell
                .iter()
                .zip(&converted)
                .map(|(old, new)| (new.id(), sources[&old.id()])),
        );
    }
    let shell = converted;
    profile::lap(Stage::Fitting, start);
    Ok((shell, removed_material))
}

/// Intersection of two solids.
///
/// Each operand is a set of oriented, embedded boundary shells. Disconnected exteriors point
/// outward, cavity boundaries point inward, and orientation alternates at each nesting level.
/// Shell order is immaterial. Inverting every shell represents the complement of a nonempty
/// bounded solid. See [`solid_components`] for the supported separation between shells and for
/// grouping a result into bodies with their cavities before STEP export.
///
/// Zero shells always represent the empty set. Intersection with empty is empty, and union
/// with empty is the other operand. The whole space has no representation: an operation that
/// would produce it returns `None`. Use [`subtract`] for subtraction with possibly empty cutters.
///
/// Returns `None` for detected invalid shell nesting or topology, failed tessellation, or
/// unsupported division/fitting. In particular, an invalid result is not constructed as a
/// successful `Solid`. Inputs must satisfy the geometric contracts of their curves and
/// surfaces; tessellation is not an exact check for arbitrary self-intersections.
///
/// `tol` is the chord error of the tessellation that seeds the operation, and does two jobs:
/// the shells are meshed at `tol` to find which faces meet and where, and the edges are sampled
/// at `tol` for dividing the faces and for the inside tests. The cut edges themselves are exact,
/// interpolated through points on both surfaces, so `tol` does not enter the geometry of the
/// result. Geometry searches use the global [`TOLERANCE`](truck_base::tolerance::TOLERANCE).
/// Planar support coincidence and cut topology use numerical identity below that tolerance,
/// preserving a `TOLERANCE`-wide gap or overlap. Curved support coincidence retains the
/// geometry-search allowance. These identities are not parameters of this function.
///
/// Loosening `tol` makes the operation faster and leaves the result unchanged as long as `tol`
/// stays below the features of the faces: a `tol` above the radius of a circular edge collapses
/// each of its arcs to one chord, the mesh degenerates, and the operation returns `None`.
/// Tightening `tol` only adds triangles and time. `tol` must be finite and positive; invalid
/// tolerances return `None`. So does one below `TOLERANCE` where the operation needs a mesh.
/// It must also resolve gaps used to classify nested shells.
pub fn and<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Option<Solid<Point3, C, S>> {
    try_and(solid0, solid1, tol).ok()
}

type PolyShell = Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

/// Meshes a shell for an operation. A positive tolerance can be too small for the mesher. It is
/// still a valid one, since empty solids and exact solutions need no mesh.
fn try_mesh<C: PolylineableCurve, S: MeshableSurface>(
    shell: &Shell<Point3, C, S>,
    tol: f64,
) -> Result<PolyShell, Diagnostic> {
    if tol < TOLERANCE {
        let mut error = Diagnostic::new(Code::InvalidParameter, "triangulation", "tessellate")
            .parameter("tol", tol);
        error.message =
            format!("A shell needs a tolerance of at least {TOLERANCE:e} to be meshed.");
        return Err(error);
    }
    try_triangulation(shell, tol)
}

/// Union of two solids.
///
/// Uses the same shell representation, failure contract, and tolerance as [`and`].
pub fn or<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Option<Solid<Point3, C, S>> {
    try_or(solid0, solid1, tol).ok()
}

fn boolean<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
    intersection: bool,
    mut history: Option<FaceHistory<'_, S>>,
) -> Result<(Solid<Point3, C, S>, bool), Diagnostic> {
    let start = profile::now();
    let (poly0, meshes0, nesting0) =
        components::triangulate_boundaries(solid0, tol).map_err(|e| e.operand(0))?;
    let (poly1, meshes1, nesting1) =
        components::triangulate_boundaries(solid1, tol).map_err(|e| e.operand(1))?;
    profile::lap(Stage::Triangulation, start);
    if solid0.boundaries().is_empty() || solid1.boundaries().is_empty() {
        let solid = if intersection {
            Solid::new(Vec::new())
        } else if solid0.boundaries().is_empty() {
            solid1.clone()
        } else {
            solid0.clone()
        };
        if let Some(history) = &mut history {
            history
                .faces
                .extend(solid.face_iter().map(|face| (face.id(), face.id())));
        }
        return Ok((solid, false));
    }
    let direct = |fallback: bool| -> Option<SubtractionResult<C, S>> {
        let a: &dyn std::any::Any = solid0;
        let b: &dyn std::any::Any = solid1;
        let solution = analytic::solve(
            a.downcast_ref()?,
            b.downcast_ref()?,
            intersection,
            tol,
            fallback,
        )?;
        let result: Box<dyn std::any::Any> = Box::new(solution);
        result.downcast().ok().map(|x| *x)
    };
    if let Some(result) = direct(false) {
        if let Some(history) = &mut history {
            history.faces.extend(result.face_sources);
        }
        return Ok((result.solid, result.removed_material));
    }
    let shell0 = solid0.face_iter().cloned().collect();
    let shell1 = solid1.face_iter().cloned().collect();
    let processed = process_boundaries(
        [&shell0, &shell1],
        tol,
        [&poly0, &poly1],
        [meshes0.as_slice(), meshes1.as_slice()],
        [nesting0.inverted, nesting1.inverted],
        intersection,
        &mut history,
    );
    let finish = || {
        let (shell, removed_material) = processed?;
        let unbounded = if intersection {
            nesting0.inverted && nesting1.inverted
        } else {
            nesting0.inverted || nesting1.inverted
        };
        if shell.is_empty() && unbounded {
            return Err(Diagnostic::new(
                Code::UnboundedResult,
                "boolean",
                "validate_output",
            ));
        }

        Ok((
            Solid::try_new(shell.connected_components()).map_err(|e| {
                Diagnostic::new(Code::InvalidOutputTopology, "boolean", "validate_output")
                    .with_coded_source(e)
            })?,
            removed_material,
        ))
    };
    finish().or_else(|error| {
        let Some(result) = direct(true) else {
            return Err(error);
        };
        if let Some(history) = &mut history {
            history.faces.clear();
            history.faces.extend(result.face_sources);
        }
        Ok((result.solid, result.removed_material))
    })
}

/// Subtracts `solid1` from `solid0`, including empty operands.
///
/// Uses the same shell contract and tolerance as [`and`]. Prefer this over manually inverting
/// the cutter: `Solid::not` cannot distinguish the complement of an empty solid from empty.
/// Modeling solids use exact circular sections for isolated cylindrical through-holes in
/// prismatic bodies, including batches of disjoint parallel cutters, retaining unaffected
/// faces. Isolated hemispherical cuts on planar faces and matching blind-bore
/// floors also use exact circles. Other cuts use the general Boolean solver.
/// Geometry types must own their data (`'static`); the solid references may be borrowed.
pub fn subtract<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Option<Solid<Point3, C, S>> {
    try_subtract(solid0, solid1, tol).ok()
}

/// A subtraction and whether the cutter removed any material.
#[derive(Clone, Debug)]
pub struct SubtractionResult<C, S> {
    /// The target after subtraction.
    pub solid: Solid<Point3, C, S>,
    /// True for partial cuts, complete consumption, and newly created cavities.
    /// False for disjoint or contact-only cutters and either empty operand.
    pub removed_material: bool,
    /// Exact output-face to operand-face correspondence. All general-solver faces are
    /// included. Analytic cuts include target faces but omit generated bore walls and
    /// spherical patches, which can span several cutter-face domains.
    pub face_sources: HashMap<FaceID<S>, FaceID<S>>,
}

/// Subtracts and reports material removal using the same face classification.
///
/// Uses the same tolerance, nonmutation, and failure contract as [`subtract`]. No
/// second boolean or mesh-volume comparison is performed. Shells may be disconnected
/// or nested, including cavity boundaries, as described in [`and`].
pub fn subtract_with_effect<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Option<SubtractionResult<C, S>> {
    try_subtract_with_effect(solid0, solid1, tol).ok()
}

/// Intersection with stable diagnostics. Empty intersections are successful solids.
pub fn try_and<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    boolean(solid0, solid1, tol, true, None)
        .map(|(solid, _)| solid)
        .map_err(|e| e.operation("and"))
}

/// Union with stable diagnostics.
pub fn try_or<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    boolean(solid0, solid1, tol, false, None)
        .map(|(solid, _)| solid)
        .map_err(|e| e.operation("or"))
}

/// Intersection with exact output-face to operand-face correspondence.
///
/// Unchanged faces keep their IDs. Split faces map to the operand face they were cut from,
/// including complemented operands. Coincident regions follow the solver's retained face.
/// New analytic patches spanning multiple input faces have no single source
/// and are omitted from the map.
/// Clears `face_sources` on entry; its contents describe the result only on success.
/// Uses the same tolerance and failure contract as [`try_and`].
pub fn try_and_with_history<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
    face_sources: &mut HashMap<FaceID<S>, FaceID<S>>,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    face_sources.clear();
    boolean(
        solid0,
        solid1,
        tol,
        true,
        Some(FaceHistory {
            faces: face_sources,
            replace_unchanged: false,
        }),
    )
    .map(|(solid, _)| solid)
    .map_err(|e| e.operation("and"))
}

/// Union with exact face correspondence, as in [`try_and_with_history`].
pub fn try_or_with_history<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
    face_sources: &mut HashMap<FaceID<S>, FaceID<S>>,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    face_sources.clear();
    boolean(
        solid0,
        solid1,
        tol,
        false,
        Some(FaceHistory {
            faces: face_sources,
            replace_unchanged: false,
        }),
    )
    .map(|(solid, _)| solid)
    .map_err(|e| e.operation("or"))
}

/// Subtraction with stable diagnostics, including empty operands.
pub fn try_subtract<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    try_subtract_with_effect(solid0, solid1, tol)
        .map(|result| result.solid)
        .map_err(|e| e.operation("subtract"))
}

/// Subtraction with diagnostics and material-removal information from the same operation.
pub fn try_subtract_with_effect<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<SubtractionResult<C, S>, Diagnostic> {
    subtraction(solid0, solid1, tol).map_err(|e| e.operation("subtract_with_effect"))
}

fn subtraction<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    solid0: &Solid<Point3, C, S>,
    solid1: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<SubtractionResult<C, S>, Diagnostic> {
    truck_base::diagnostics::validate_tolerance(tol, "boolean")?;
    let (target, tool): (&dyn std::any::Any, &dyn std::any::Any) = (solid0, solid1);
    if let (Some(target), Some(tool)) = (
        target.downcast_ref::<truck_modeling::Solid>(),
        tool.downcast_ref::<truck_modeling::Solid>(),
    ) {
        if let Some(result) = through_hole::subtract(target, tool, tol)
            .or_else(|| analytic::subtract(target, tool, tol))
        {
            // The input downcasts establish C and S; custom geometry uses the generic solver.
            let result: Box<dyn std::any::Any> = Box::new(result);
            return Ok(*result.downcast::<SubtractionResult<C, S>>().unwrap());
        }
    }
    if solid1.boundaries().is_empty() {
        return Ok(SubtractionResult {
            solid: try_or(solid0, solid1, tol)?,
            face_sources: solid0
                .face_iter()
                .map(|face| (face.id(), face.id()))
                .collect(),
            removed_material: false,
        });
    }
    let mut complement = solid1.clone();
    complement.not();
    let mut face_sources = HashMap::default();
    let (solid, removed_material) = boolean(
        solid0,
        &complement,
        tol,
        true,
        Some(FaceHistory {
            faces: &mut face_sources,
            replace_unchanged: false,
        }),
    )?;
    Ok(SubtractionResult {
        solid,
        removed_material,
        face_sources,
    })
}

/// Retain exact face ancestry while assembling additive local blends.
pub(crate) fn union_with_history<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    a: &Solid<Point3, C, S>,
    b: &Solid<Point3, C, S>,
    tol: f64,
    history: &mut HashMap<FaceID<S>, FaceID<S>>,
) -> Result<Solid<Point3, C, S>, Diagnostic> {
    boolean(
        a,
        b,
        tol,
        false,
        Some(FaceHistory {
            faces: history,
            replace_unchanged: true,
        }),
    )
    .map(|(solid, _)| solid)
}
