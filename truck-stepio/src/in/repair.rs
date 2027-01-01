//! Opt-in reconstruction of imported solids and shells whose vertices or edges miss their
//! supports.
//!
//! STEP files may carry vertices and edges that are only accurate to a tolerance the file does
//! not record per entity. Strict conversion rejects or preserves them. This module instead solves
//! each loose vertex from the surfaces that meet there, trims every incident curve again, and
//! rebuilds edges that leave their surfaces as the intersection of those two surfaces.
//! The equations of the supports never change. Finite spline patches may be continued by their
//! own boundary polynomial, and never farther than the budget.
//!
//! Supports that touch without crossing determine neither the edge between them nor its vertices.
//! The imported curve then takes their place, if it lies on both within [`TOLERANCE`]. A spline
//! that ends short of its vertex is continued like the patches. An edge whose supports touch
//! along only a part of it cannot be rebuilt.
//!
//! The result passes the same checks as a consistent strict import; anything else is an error.

use super::convert::{ref_id, Skipped};
use super::*;
use std::{borrow::Cow, fmt};
use truck_base::{
    cgmath64::control_point::ControlPoint,
    diagnostics::{Code, CodedError},
};
use truck_modeling::{Curve as ModelingCurve, Surface as ModelingSurface};

/// Least number of samples along an edge for its support, displacement and domain checks.
const SAMPLES: usize = 128;
/// Residual accepted from a reconstructed point or curve, far below [`TOLERANCE`].
const RESIDUAL: f64 = TOLERANCE * 1e-2;
/// Longest step that ends the iteration for a point.
const LAST_STEP: f64 = RESIDUAL * 1e-2;
/// Smallest singular value of the unit normals that still determines a point. A smaller one
/// would amplify the uncertainty of the supports more than twentyfold.
const TRANSVERSALITY: f64 = 0.05;
/// Largest sine of the angle between two supports that touch. They cross at any larger angle,
/// even if too flat to determine a point.
const CONTACT: f64 = 1e-3;
const ORIGIN: Point3 = Point3::new(0., 0., 0.);

/// How far a repair may move imported geometry, in the length unit of the file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RepairBudget {
    /// Largest distance between an imported vertex and its reconstruction.
    pub vertex: f64,
    /// Largest distance between a reconstructed edge and the imported curve, whose continuation
    /// counts where the supports only touch.
    pub edge: f64,
}

/// One entity changed by a repair.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Repaired {
    /// the id of the STEP entity
    pub id: u64,
    /// `VERTEX_POINT` or `EDGE_CURVE` for moved geometry, `FACE_SURFACE` for a continued support
    pub entity: &'static str,
    /// how far it moved, or how far its finite support was continued
    pub displacement: f64,
}

/// Why a solid could not be repaired. The table is never modified.
#[derive(Debug)]
#[non_exhaustive]
pub enum RepairError {
    /// The budget is negative or not finite.
    InvalidBudget,
    /// The solid could not be converted for a reason that repair does not address.
    Conversion(StepConvertingError),
    /// Entities that repair does not address were left out of the solid.
    Skipped(Vec<Skipped>),
    /// The reconstruction is farther from the imported geometry than the budget allows.
    ExceedsBudget {
        /// the reconstruction and the displacement it needs
        required: Repaired,
        /// the displacement allowed by the caller
        budget: f64,
    },
    /// The supports do not determine a unique reconstruction.
    Ambiguous {
        id: u64,
        entity: &'static str,
        reason: &'static str,
    },
    /// The reconstruction does not pass the strict geometry checks.
    Inconsistent {
        id: u64,
        entity: &'static str,
        reason: &'static str,
    },
}

impl fmt::Display for RepairError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBudget => f.write_str("a repair budget must be finite and nonnegative"),
            Self::Conversion(e) => write!(f, "STEP conversion failed before repair: {e}"),
            Self::Skipped(skipped) => {
                f.write_str("entities outside the scope of repair were skipped")?;
                skipped.iter().try_for_each(|s| write!(f, "; {s}"))
            }
            Self::ExceedsBudget { required, budget } => write!(
                f,
                "#{} {} needs a displacement of {:e}, beyond the budget {budget:e}",
                required.id, required.entity, required.displacement
            ),
            Self::Ambiguous { id, entity, reason } | Self::Inconsistent { id, entity, reason } => {
                write!(f, "#{id} {entity}: {reason}")
            }
        }
    }
}
impl std::error::Error for RepairError {}
impl CodedError for RepairError {
    fn code(&self) -> &'static str { Code::StepConversionFailed.as_str() }
}

type Shell = CompressedShell<Point3, Curve3D, Surface>;
type Solid = CompressedSolid<Point3, Curve3D, Surface>;
type Uv = (f64, f64);

impl Table {
    /// Converts a solid, reconstructing vertices and edges that miss their supports by no more
    /// than `budget`. Returns the solid with every change made to it.
    ///
    /// Geometry that is already consistent is converted exactly as by
    /// [`Self::to_compressed_solid`], and [`Self::edge_tolerance`] is ignored. The repair is
    /// refused when a displacement exceeds the budget, when the supports do not determine one
    /// reconstruction, or when the result is still inconsistent. Between two supports that touch
    /// without crossing, only an imported curve that lies on both determines the edge.
    pub fn to_repaired_solid(
        &self,
        solid: &ManifoldSolidBrepHolder,
        budget: RepairBudget,
    ) -> Result<(Solid, Vec<Repaired>), RepairError> {
        let shells = std::iter::once(&solid.outer).map(ref_id);
        let shells = shells.chain(solid.voids.iter().map(ref_id));
        let (boundaries, repaired) = self.repaired_shells(shells, budget, false)?;
        Ok((CompressedSolid { boundaries }, repaired))
    }

    /// Converts the shells of a surface model, which may be open, as [`Self::to_repaired_solid`]
    /// converts those of a solid.
    ///
    /// Vertices and edges of a shell often have too few supports to determine them. Such a vertex
    /// moves to the nearest point that lies on all its supports, and a free edge is projected onto
    /// its only one, within the same budget.
    pub fn to_repaired_shells(
        &self,
        shells: &ShellBasedSurfaceModelHolder,
        budget: RepairBudget,
    ) -> Result<(Vec<Shell>, Vec<Repaired>), RepairError> {
        self.repaired_shells(shells.sbsm_boundary.iter().map(ref_id), budget, true)
    }

    fn repaired_shells(
        &self,
        ids: impl Iterator<Item = u64>,
        budget: RepairBudget,
        nearest: bool,
    ) -> Result<(Vec<Shell>, Vec<Repaired>), RepairError> {
        if ![budget.vertex, budget.edge]
            .iter()
            .all(|b| b.is_finite() && *b >= 0.)
        {
            return Err(RepairError::InvalidBudget);
        }
        let mut repaired = Vec::new();
        let shells = ids
            .map(|id| {
                let (holder, forward) = self.oriented_shell_holder(id)?;
                let mut repair = ShellRepair::new(self, holder, budget)?;
                repair.nearest = nearest;
                let mut shell = repair.run(&mut repaired)?;
                if !forward {
                    shell
                        .faces
                        .iter_mut()
                        .for_each(|face| face.orientation = !face.orientation);
                }
                Ok(shell)
            })
            .collect::<Result<_, RepairError>>()?;
        Ok((shells, repaired))
    }

    fn oriented_shell_holder(&self, id: u64) -> Result<(&ShellHolder, bool), RepairError> {
        let (id, forward) = match self.oriented_shell.get(&id) {
            Some(oriented) => (ref_id(&oriented.shell_element), oriented.orientation),
            None => (id, true),
        };
        self.shell
            .get(&id)
            .map(|shell| (shell, forward))
            .ok_or_else(|| {
                RepairError::Conversion(diagnostics::ConversionError::Missing { id }.into())
            })
    }
}

/// An imported edge with everything needed to trim or rebuild it.
struct EdgeSource {
    id: u64,
    vertices: (usize, usize),
    source: EdgeCurve,
    /// The strictly trimmed curve, when it reaches both vertices.
    strict: Option<Curve3D>,
    /// The imported curve in edge direction. Lines stay as written, because strict trimming
    /// joins the vertices instead. Splines keep their full extent, because trimming next to a
    /// knot leaves a span too short to differentiate.
    guide: Curve3D,
    faces: Vec<usize>,
}

impl EdgeSource {
    fn touches(&self, vertex: usize) -> bool {
        self.vertices.0 == vertex || self.vertices.1 == vertex
    }
}

struct ShellRepair<'a> {
    table: &'a Table,
    shell: &'a ShellHolder,
    budget: RepairBudget,
    /// Whether vertices that their supports do not determine move to the nearest common point.
    nearest: bool,
    vertex_ids: Vec<u64>,
    vertices: Vec<Point3>,
    edges: Vec<EdgeSource>,
    edge_indices: HashMap<u64, usize>,
    face_ids: Vec<u64>,
    supports: Vec<ModelingSurface>,
}

fn point3(point: Point3) -> CartesianPoint {
    CartesianPoint {
        label: String::new(),
        coordinates: vec![point.x, point.y, point.z],
    }
}

fn modeling_surface(surface: &Surface, id: u64) -> Result<ModelingSurface, RepairError> {
    surface.try_into().map_err(|_| RepairError::Inconsistent {
        id,
        entity: "FACE_SURFACE",
        reason: "the support has no modeling form",
    })
}

fn spline_knots(curve: &Curve3D) -> Option<(&KnotVec, usize)> {
    match curve {
        Curve3D::BSplineCurve(curve) => Some((curve.knot_vec(), curve.degree())),
        Curve3D::NurbsCurve(curve) => Some((curve.knot_vec(), curve.degree())),
        _ => None,
    }
}

/// Samples that resolve one polynomial span of `curve`. Imported approximations oscillate
/// inside their spans, so uniform samples would underestimate their deviation.
fn span_samples(curve: &Curve3D) -> usize {
    spline_knots(curve).map_or(SAMPLES, |(_, degree)| degree * 6)
}

/// Parameters that resolve every polynomial span of `curve`.
fn samples(curve: &Curve3D) -> Vec<f64> { samples_within(curve, curve.range_tuple()) }

/// As [`samples`], for a range that may leave that of `curve`.
fn samples_within(curve: &Curve3D, (a, b): (f64, f64)) -> Vec<f64> {
    let mut breaks = spline_knots(curve).map_or(Vec::new(), |(knots, _)| knots.to_single_multi().0);
    breaks.retain(|&t| t > a && t < b);
    breaks.insert(0, a);
    breaks.push(b);
    let division = (SAMPLES / (breaks.len() - 1)).max(span_samples(curve));
    breaks
        .windows(2)
        .flat_map(|span| {
            let (a, b) = (span[0], span[1]);
            (0..division).map(move |i| a + (b - a) * i as f64 / division as f64)
        })
        .chain([b])
        .collect()
}

impl<'a> ShellRepair<'a> {
    fn new(
        table: &'a Table,
        shell: &'a ShellHolder,
        budget: RepairBudget,
    ) -> Result<Self, RepairError> {
        let mut skipped = Vec::new();
        let (vertices, vertex_indices) = table.shell_vertices(shell, &mut skipped);
        let mut vertex_ids = vec![0; vertices.len()];
        for (&id, &index) in &vertex_indices {
            vertex_ids[index] = id;
        }
        let mut edges = Vec::<EdgeSource>::new();
        let mut edge_indices = HashMap::new();
        for (id, holder) in table.shell_edge_curves(shell) {
            if edge_indices.contains_key(&id) || skipped.iter().any(|s| s.id == id) {
                continue;
            }
            let index = |v| vertex_indices.get(&ref_id(v)).copied();
            let (Some(front), Some(back)) = (index(&holder.edge_start), index(&holder.edge_end))
            else {
                continue;
            };
            let guide = table.edge_curve_owned(&holder).and_then(|source| {
                let strict = source.parse_curve3d().ok();
                let mut guide = match &source.edge_geometry {
                    CurveAny::IntersectionCurve(curve) => (&curve.surface_curve).try_into(),
                    curve => Curve3D::try_from(curve),
                };
                if let (Ok(curve), false) = (&mut guide, source.same_sense) {
                    curve.invert();
                }
                let guide = match (&strict, guide) {
                    (
                        _,
                        Ok(
                            curve @ (Curve3D::Line(_)
                            | Curve3D::BSplineCurve(_)
                            | Curve3D::NurbsCurve(_)),
                        ),
                    ) => curve,
                    (Some(curve), _) => curve.clone(),
                    (None, guide) => guide?,
                };
                Ok((source, strict, guide))
            });
            match guide {
                Ok((source, strict, guide)) => {
                    edge_indices.insert(id, edges.len());
                    edges.push(EdgeSource {
                        id,
                        vertices: (front, back),
                        source,
                        strict,
                        guide,
                        faces: Vec::new(),
                    });
                }
                Err(reason) => skipped.push(Skipped {
                    id,
                    entity: "EDGE_CURVE",
                    reason,
                }),
            }
        }
        let guides: Vec<_> = edges
            .iter()
            .map(|edge| CompressedEdge {
                vertices: edge.vertices,
                curve: edge.strict.as_ref().unwrap_or(&edge.guide).clone(),
            })
            .collect();
        let faces = table.shell_faces(shell, &edge_indices, &guides, &mut skipped);
        if !skipped.is_empty() {
            return Err(RepairError::Skipped(skipped));
        }
        let face_ids: Vec<_> = shell.cfs_faces.iter().map(ref_id).collect();
        for (i, face) in faces.iter().enumerate() {
            for edge in face.boundaries.iter().flatten() {
                edges[edge.index].faces.push(i);
            }
        }
        let supports = faces
            .iter()
            .zip(&face_ids)
            .map(|(face, &id)| modeling_surface(&face.surface, id))
            .collect::<Result<_, _>>()?;
        Ok(Self {
            table,
            shell,
            budget,
            nearest: false,
            vertex_ids,
            vertices,
            edges,
            edge_indices,
            face_ids,
            supports,
        })
    }

    fn run(mut self, repaired: &mut Vec<Repaired>) -> Result<Shell, RepairError> {
        let (moved, trims) = self.settle_vertices(repaired)?;
        let mut edges = Vec::with_capacity(self.edges.len());
        for (edge, trim) in self.edges.iter().zip(trims) {
            let curve = self.repair_edge(edge, trim, &moved, repaired)?;
            edges.push(CompressedEdge {
                vertices: edge.vertices,
                curve,
            });
        }
        let mut skipped = Vec::new();
        let mut faces =
            self.table
                .shell_faces(self.shell, &self.edge_indices, &edges, &mut skipped);
        if !skipped.is_empty() {
            return Err(RepairError::Skipped(skipped));
        }
        for (face, &id) in faces.iter_mut().zip(&self.face_ids) {
            self.verify_face(face, id, &edges, repaired)?;
        }
        Ok(CompressedShell {
            vertices: self.vertices,
            edges,
            faces,
        })
    }

    /// Moves vertices onto the supports that meet there until every edge either has a trim of
    /// its imported curve or can be rebuilt between exact vertices. Returns the moved vertices
    /// and the trims.
    fn settle_vertices(
        &mut self,
        repaired: &mut Vec<Repaired>,
    ) -> Result<(Vec<bool>, Vec<Option<Curve3D>>), RepairError> {
        let mut moved = vec![false; self.vertices.len()];
        let mut settled = moved.clone();
        let mut trims: Vec<_> = self
            .edges
            .iter()
            .map(|edge| {
                edge.strict
                    .clone()
                    .filter(|curve| self.is_consistent(edge, curve))
            })
            .collect();
        loop {
            let pending: Vec<_> = (0..self.vertices.len())
                .filter(|&vertex| {
                    !settled[vertex]
                        && self
                            .edges
                            .iter()
                            .zip(&trims)
                            .any(|(edge, trim)| trim.is_none() && edge.touches(vertex))
                })
                .collect();
            if pending.is_empty() {
                return Ok((moved, trims));
            }
            for vertex in pending {
                settled[vertex] = true;
                let Some(solved) = self.solve_vertex(vertex)? else {
                    continue;
                };
                repaired.push(Repaired {
                    id: self.vertex_ids[vertex],
                    entity: "VERTEX_POINT",
                    displacement: solved.distance(self.vertices[vertex]),
                });
                self.vertices[vertex] = solved;
                moved[vertex] = true;
            }
            for (edge, trim) in self.edges.iter().zip(&mut trims) {
                if moved[edge.vertices.0] || moved[edge.vertices.1] {
                    *trim = self.trim(edge);
                }
            }
        }
    }

    fn ends(&self, edge: &EdgeSource) -> (Point3, Point3) {
        (
            self.vertices[edge.vertices.0],
            self.vertices[edge.vertices.1],
        )
    }

    /// The imported curve trimmed to the current vertices, when it reaches them and stays on
    /// both supports.
    fn trim(&self, edge: &EdgeSource) -> Option<Curve3D> {
        let (front, back) = self.ends(edge);
        let mut source = edge.source.clone();
        source.edge_start.vertex_geometry = point3(front);
        source.edge_end.vertex_geometry = point3(back);
        source
            .parse_curve3d()
            .ok()
            .filter(|curve| self.is_consistent(edge, curve))
    }

    /// Whether `curve` joins the vertices of `edge` along both supports. Leaving the domain of a
    /// finite support is allowed here, because the support can be continued.
    fn is_consistent(&self, edge: &EdgeSource, curve: &Curve3D) -> bool {
        let (front, back) = self.ends(edge);
        let Ok(modeling) = ModelingCurve::try_from(curve) else {
            return false;
        };
        modeling.front().near(&front)
            && modeling.back().near(&back)
            && edge.faces.iter().all(|&face| {
                let support = &self.supports[face];
                includes(support, &modeling)
                    || follow(support, curve)
                        .is_some_and(|points| points.iter().all(|(p, foot, _)| p.near(foot)))
            })
    }

    /// Whether the two supports of an edge touch at every one of these `points` of its curve
    /// instead of crossing there. Only the imported curve tells where such an edge runs, and only
    /// if it lies on both.
    fn touch(&self, edge: &EdgeSource, points: impl IntoIterator<Item = Point3>) -> bool {
        let &[a, b] = &edge.faces[..] else {
            return false;
        };
        let foot = |face: usize, point, hint: &mut Option<Uv>| {
            let support = &self.supports[face];
            let (u, v) = nearest(support, point, *hint)?;
            *hint = Some((u, v));
            Some((support.subs(u, v), support.normal(u, v)))
        };
        let (mut first, mut second) = (None, None);
        points.into_iter().all(|point| {
            let feet = foot(a, point, &mut first).zip(foot(b, point, &mut second));
            feet.is_some_and(|((p, n), (q, m))| {
                n.cross(m).magnitude() <= CONTACT && p.near(&point) && q.near(&point)
            })
        })
    }

    /// The edges at a vertex whose supports touch there.
    fn contacts(&self, vertex: usize) -> Vec<&EdgeSource> {
        let point = self.vertices[vertex];
        self.edges
            .iter()
            .filter(|edge| edge.touches(vertex))
            .filter(|edge| {
                let foot = Locus::contact(&edge.guide).foot(point, &mut None);
                foot.is_some_and(|foot| self.touch(edge, [foot]))
            })
            .collect()
    }

    /// The reconstruction of a vertex, or `None` when it already lies on its supports.
    fn solve_vertex(&self, index: usize) -> Result<Option<Point3>, RepairError> {
        let (id, point, budget) = (
            self.vertex_ids[index],
            self.vertices[index],
            self.budget.vertex,
        );
        let mut faces: Vec<_> = self
            .edges
            .iter()
            .filter(|edge| edge.touches(index))
            .flat_map(|edge| edge.faces.iter().copied())
            .collect();
        faces.sort_unstable();
        faces.dedup();
        let supports = |faces: &[usize]| -> Vec<_> {
            let support = |&face: &usize| Locus::support(&self.supports[face]);
            faces.iter().map(support).collect()
        };
        let meet = |loci: &[Locus<'_>], plane, start| {
            meet(loci, &mut vec![None; loci.len()], plane, start)
        };
        let mut loci = supports(&faces);
        let mut met = meet(&loci, None, point);
        // Two supports leave a vertex of a solid open, whatever curves end there.
        if met.is_none() && (self.nearest || faces.len() >= 3) {
            let contacts = self.contacts(index);
            if !contacts.is_empty() {
                let mut others = faces.clone();
                others.retain(|face| !contacts.iter().any(|edge| edge.faces.contains(face)));
                loci = supports(&others);
                loci.extend(contacts.iter().map(|edge| Locus::contact(&edge.guide)));
                met = meet(&loci, None, point);
            }
        }
        // A point within the tolerance of a contact can be twice as far from the supports.
        let near = |support: Locus<'_>| {
            let foot = support.seen_from(point);
            foot.is_some_and(|foot| foot.near(&ORIGIN))
        };
        if loci.iter().all(|locus| locus.holds(point)) && supports(&faces).into_iter().all(near) {
            return Ok(None);
        }
        let ambiguous = |reason| RepairError::Ambiguous {
            id,
            entity: "VERTEX_POINT",
            reason,
        };
        if faces.len() < 3 && !self.nearest {
            return Err(ambiguous("fewer than three supports meet at the vertex"));
        }
        let open = match met {
            None if self.nearest => undetermined(&loci, point),
            _ => None,
        };
        let solve = |start| match open {
            None => meet(&loci, None, start),
            Some(Undetermined::Direction(axis)) => meet(&loci, Some((point, axis)), start),
            Some(Undetermined::Plane) => common_foot(&loci, point),
        };
        let solved = open
            .map_or(met, |_| solve(point))
            .ok_or_else(|| ambiguous("the supports do not meet transversally near the vertex"))?;
        let displacement = solved.distance(point);
        if displacement > budget {
            return Err(RepairError::ExceedsBudget {
                required: Repaired {
                    id,
                    entity: "VERTEX_POINT",
                    displacement,
                },
                budget,
            });
        }
        // Overlapping budgets would leave open which vertex an intersection belongs to.
        if self
            .vertices
            .iter()
            .enumerate()
            .any(|(i, other)| i != index && other.distance(point) <= 2. * budget)
        {
            return Err(ambiguous("another vertex lies within twice the budget"));
        }
        let axes = [Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z()];
        let elsewhere = axes
            .into_iter()
            .flat_map(|axis| [point + axis * budget, point - axis * budget])
            .filter_map(solve)
            .any(|other| other.distance(point) <= budget && other.distance(solved) > TOLERANCE);
        if elsewhere {
            return Err(ambiguous("the supports meet more than once in the budget"));
        }
        Ok(Some(solved))
    }

    /// Keeps a consistent edge, trims the imported curve to moved vertices, or rebuilds the edge.
    fn repair_edge(
        &self,
        edge: &EdgeSource,
        trim: Option<Curve3D>,
        moved: &[bool],
        repaired: &mut Vec<Repaired>,
    ) -> Result<Curve3D, RepairError> {
        let retrimmed = moved[edge.vertices.0] || moved[edge.vertices.1];
        // A trim within the kernel tolerance leaves the imported curve in place.
        let allowed = match trim {
            Some(_) => self.budget.edge.max(TOLERANCE),
            None => self.budget.edge,
        };
        let (curve, displacement) = match trim {
            Some(curve) if !retrimmed => return Ok(curve),
            // Lines and conics follow their vertices, so a trim alone can also move them.
            Some(curve) => {
                let distance = |t| {
                    let feet = feet(&edge.guide, curve.subs(t)).into_iter();
                    feet.map(|(_, distance)| distance).min_by(f64::total_cmp)
                };
                let displacement = samples(&curve)
                    .into_iter()
                    .try_fold(0., |largest: f64, t| Some(largest.max(distance(t)?)))
                    .ok_or(RepairError::Ambiguous {
                        id: edge.id,
                        entity: "EDGE_CURVE",
                        reason: "the trimmed curve has no nearest point on the imported curve",
                    })?;
                (curve, displacement)
            }
            None => self.rebuild_edge(edge)?,
        };
        if displacement > allowed {
            return Err(RepairError::ExceedsBudget {
                required: Repaired {
                    id: edge.id,
                    entity: "EDGE_CURVE",
                    displacement,
                },
                budget: self.budget.edge,
            });
        }
        repaired.push(Repaired {
            id: edge.id,
            entity: "EDGE_CURVE",
            displacement,
        });
        Ok(curve)
    }

    /// The intersection of the two supports of `edge` that follows the imported curve, the
    /// projection of that curve onto the only support, or the curve itself where two supports
    /// touch along it, and its largest distance to the imported curve.
    fn rebuild_edge(&self, edge: &EdgeSource) -> Result<(Curve3D, f64), RepairError> {
        let ends = self.ends(edge);
        let ambiguous = |reason| RepairError::Ambiguous {
            id: edge.id,
            entity: "EDGE_CURVE",
            reason,
        };
        let radius = self.budget.vertex.max(self.budget.edge).max(TOLERANCE);
        let locate = |point| {
            let feet = feet(&edge.guide, point);
            let distances = feet.iter().map(|(_, distance)| *distance);
            let displacement = distances.fold(f64::INFINITY, f64::min);
            if displacement > radius && displacement.is_finite() {
                return Err(RepairError::ExceedsBudget {
                    required: Repaired {
                        id: edge.id,
                        entity: "EDGE_CURVE",
                        displacement,
                    },
                    budget: self.budget.edge,
                });
            }
            unique(&edge.guide, feet, radius)
                .ok_or_else(|| ambiguous("a vertex has no unique place on the imported curve"))
        };
        let range = (locate(ends.0)?, locate(ends.1)?);
        if range.0 >= range.1 {
            return Err(ambiguous("the vertices do not follow the imported curve"));
        }
        let points = samples_within(&edge.guide, range).into_iter();
        let touch = self.touch(edge, points.map(|t| edge.guide.subs(t)));
        let supports = match edge.faces[..] {
            _ if touch => Vec::new(),
            [a, b] if a != b => vec![&self.supports[a], &self.supports[b]],
            [a] => vec![&self.supports[a]],
            _ => return Err(ambiguous("the edge does not separate two faces")),
        };
        let mut crossing = Crossing {
            guide: &edge.guide,
            hints: vec![None; supports.len()],
            supports,
            range,
            shifts: [
                ends.0 - edge.guide.subs(range.0),
                ends.1 - edge.guide.subs(range.1),
            ],
            displacement: 0.,
        };
        let failed = || {
            ambiguous(match touch {
                true => "the curve along which the two supports touch has no tangent",
                false => "the two supports do not cross transversally along the edge",
            })
        };
        let (mut front, mut back) = (
            crossing.station(range.0).ok_or_else(failed)?,
            crossing.station(range.1).ok_or_else(failed)?,
        );
        if !front.point.near(&ends.0) || !back.point.near(&ends.1) {
            return Err(RepairError::Inconsistent {
                id: edge.id,
                entity: "EDGE_CURVE",
                reason: "the supports do not cross at the vertices of the edge",
            });
        }
        // Where a third support touches one of the two, a vertex only lies on the crossing within
        // the tolerance, like the vertices of an edge that needs no repair.
        if front.point.distance(ends.0) <= RESIDUAL && back.point.distance(ends.1) <= RESIDUAL {
            (front.point, back.point) = (ends.0, ends.1);
        }
        let curve = crossing.trace(front, back).ok_or_else(failed)?;
        Ok((curve, crossing.displacement))
    }

    /// Accepts a face whose surface strictly includes its edges, continuing a finite spline
    /// support when edges leave its domain.
    fn verify_face(
        &self,
        face: &mut CompressedFace<Surface>,
        id: u64,
        edges: &[CompressedEdge<Curve3D>],
        repaired: &mut Vec<Repaired>,
    ) -> Result<(), RepairError> {
        let inconsistent = |id, entity, reason| RepairError::Inconsistent { id, entity, reason };
        let indices: Vec<_> = face.boundaries.iter().flatten().map(|e| e.index).collect();
        let mut curves = Vec::with_capacity(indices.len());
        for &index in &indices {
            let curve = ModelingCurve::try_from(&edges[index].curve).map_err(|_| {
                inconsistent(
                    self.edges[index].id,
                    "EDGE_CURVE",
                    "the edge has no modeling form",
                )
            })?;
            let (front, back) = edges[index].vertices;
            if !curve.front().near(&self.vertices[front])
                || !curve.back().near(&self.vertices[back])
            {
                return Err(inconsistent(
                    self.edges[index].id,
                    "EDGE_CURVE",
                    "the edge does not end at its vertices",
                ));
            }
            curves.push(curve);
        }
        let outside = |support: &ModelingSurface| {
            let position = curves.iter().position(|curve| !includes(support, curve))?;
            Some(self.edges[indices[position]].id)
        };
        let support = modeling_surface(&face.surface, id)?;
        let Some(edge) = outside(&support) else {
            return Ok(());
        };
        let off_support = || inconsistent(edge, "EDGE_CURVE", "the edge leaves its support");
        let (Some(u), Some(v)) = support.try_range_tuple() else {
            return Err(off_support());
        };
        let (mut used, mut displacement) = ([u, v], 0_f64);
        for &index in &indices {
            for (point, _, uv) in follow(&support, &edges[index].curve).ok_or_else(off_support)? {
                for (range, t) in used.iter_mut().zip([uv.0, uv.1]) {
                    *range = (range.0.min(t), range.1.max(t));
                }
                let inside = support.subs(uv.0.clamp(u.0, u.1), uv.1.clamp(v.0, v.1));
                displacement = displacement.max(inside.distance(point));
            }
        }
        let continued = continued(&face.surface, [u, v], used).ok_or_else(off_support)?;
        let budget = self.budget.vertex.max(self.budget.edge);
        let required = Repaired {
            id,
            entity: "FACE_SURFACE",
            displacement,
        };
        if displacement > budget {
            return Err(RepairError::ExceedsBudget { required, budget });
        }
        if outside(&modeling_surface(&continued, id)?).is_some() {
            return Err(off_support());
        }
        face.surface = continued;
        repaired.push(required);
        Ok(())
    }
}

/// Whether `surface` includes `curve`. Like a failed [`search_near`], a failed check is repeated
/// at the origin.
fn includes(surface: &ModelingSurface, curve: &ModelingCurve) -> bool {
    surface.include(curve) || {
        let point = curve.front();
        surface
            .centered(point)
            .include(&curve.transformed(centering(point)))
    }
}

fn curve_foot(curve: &Curve3D, point: Point3, hint: f64) -> Option<f64> {
    search_near(curve, point, |curve, point| {
        truck_geotrait::algo::curve::search_nearest_parameter(curve, point, hint, 100)
    })
}

fn nearest(surface: &ModelingSurface, point: Point3, hint: Option<Uv>) -> Option<Uv> {
    // Farther away, a hinted search may have left the sheet it was following.
    let near = |uv: &Uv| surface.subs(uv.0, uv.1).distance(point) <= 100. * TOLERANCE;
    let followed = hint.and_then(|uv| surface_foot(surface, point, Some(uv)));
    if followed.as_ref().is_some_and(near) {
        return followed;
    }
    // An unhinted search stays inside a finite patch; searching again from its result does not.
    surface_foot(surface, point, None)
        .and_then(|uv| surface_foot(surface, point, Some(uv)))
        .or(followed)
}

/// Points of `curve` with their nearest points and parameters on `surface`.
fn follow(surface: &ModelingSurface, curve: &Curve3D) -> Option<Vec<(Point3, Point3, Uv)>> {
    let mut hint = None;
    samples(curve)
        .into_iter()
        .map(|t| {
            let point = curve.subs(t);
            let uv = nearest(surface, point, hint)?;
            hint = Some(uv);
            Some((point, surface.subs(uv.0, uv.1), uv))
        })
        .collect()
}

/// Local minima of the distance from `point` to `curve`, within or just beyond its ends.
fn feet(curve: &Curve3D, point: Point3) -> Vec<(f64, f64)> {
    let stations: Vec<_> = samples(curve)
        .into_iter()
        .map(|t| (t, curve.subs(t).distance2(point)))
        .collect();
    (0..stations.len())
        .filter(|&i| {
            (i == 0 || stations[i].1 <= stations[i - 1].1)
                && (i + 1 == stations.len() || stations[i].1 <= stations[i + 1].1)
        })
        .filter_map(|i| {
            let hint = stations[i].0;
            curve_foot(curve, point, hint)
                // The search cannot start where the curve stops, but the distance is stationary.
                .or_else(|| tangent(curve, hint).is_none().then_some(hint))
        })
        .map(|t| (t, curve.subs(t).distance(point)))
        .filter(|(t, distance)| t.is_finite() && distance.is_finite())
        .collect()
}

/// The only one of the `feet` of a point on `curve` within `radius`.
fn unique(curve: &Curve3D, feet: Vec<(f64, f64)>, radius: f64) -> Option<f64> {
    let mut found = feet
        .into_iter()
        .filter(|(_, distance)| *distance <= radius)
        .map(|(t, _)| t);
    let first = found.next()?;
    let (a, b) = curve.range_tuple();
    found
        .all(|t| (t - first).abs() <= (b - a) * 1e-6)
        .then_some(first)
}

/// What a vertex has to lie on.
#[derive(Clone)]
enum Locus<'a> {
    Support(Cow<'a, ModelingSurface>),
    /// The imported curve along which two supports touch.
    Contact(Cow<'a, Curve3D>),
}

impl<'a> Locus<'a> {
    fn support(surface: &'a ModelingSurface) -> Self { Self::Support(Cow::Borrowed(surface)) }

    fn contact(curve: &'a Curve3D) -> Self { Self::Contact(Cow::Borrowed(curve)) }

    fn centered(&self, point: Point3) -> Locus<'static> {
        match self {
            Self::Support(surface) => Locus::Support(Cow::Owned(surface.centered(point))),
            Self::Contact(curve) => Locus::Contact(Cow::Owned(curve.centered(point))),
        }
    }

    /// The nearest point. Its parameters replace the hint.
    fn foot(&self, point: Point3, hint: &mut Option<Uv>) -> Option<Point3> {
        match self {
            Self::Support(surface) => {
                let (u, v) = nearest(surface, point, *hint)?;
                *hint = Some((u, v));
                Some(surface.subs(u, v))
            }
            Self::Contact(curve) => {
                let t = match hint {
                    Some((t, _)) => curve_foot(curve, point, *t),
                    None => feet(curve, point)
                        .into_iter()
                        .min_by(|(_, a), (_, b)| a.total_cmp(b))
                        .map(|(t, _)| t),
                }?;
                *hint = Some((t, 0.));
                Some(curve.subs(t))
            }
        }
    }

    /// The point nearest `point`, relative to it. Far from the origin the difference of their
    /// coordinates would round by a good part of the limits.
    fn seen_from(&self, point: Point3) -> Option<Point3> {
        self.centered(point).foot(ORIGIN, &mut None)
    }

    /// The unit normals at the parameters of a foot. A surface has one, and zero in place of the
    /// second. A curve has none where it has no tangent.
    fn normals(&self, (u, v): Uv) -> Option<[Vector3; 2]> {
        match self {
            Self::Support(surface) => Some([surface.normal(u, v), Vector3::zero()]),
            Self::Contact(curve) => {
                let tangent = tangent(curve, u)?;
                let least =
                    (0..3).min_by(|&i, &j| tangent[i].abs().total_cmp(&tangent[j].abs()))?;
                let mut axis = Vector3::zero();
                axis[least] = 1.;
                let normal = tangent.cross(axis).normalize();
                Some([normal, tangent.cross(normal)])
            }
        }
    }

    /// Whether `point` needs no repair. An edge only has to end within the tolerance of its
    /// vertices.
    fn holds(&self, point: Point3) -> bool {
        let tolerance = match self {
            Self::Support(_) => RESIDUAL,
            Self::Contact(_) => TOLERANCE,
        };
        self.seen_from(point)
            .is_some_and(|foot| foot.distance(ORIGIN) <= tolerance)
    }
}

/// The unit tangent of `curve`, unless the curve is so slow there that its whole range would not
/// take it farther than the tolerance.
fn tangent(curve: &Curve3D, t: f64) -> Option<Vector3> {
    let ((a, b), der) = (curve.range_tuple(), curve.der(t));
    (der.magnitude() * (b - a) > TOLERANCE).then(|| der.normalize())
}

/// The point nearest `start` where all `loci`, and `plane` when given, meet.
/// `None` unless their normals determine it. Like a failed [`search_near`], a failed iteration is
/// repeated at the origin.
fn meet(
    loci: &[Locus<'_>],
    hints: &mut [Option<Uv>],
    plane: Option<(Point3, Vector3)>,
    start: Point3,
) -> Option<Point3> {
    // Coordinates this large round by more than that step, so the iteration would not end.
    let coarse = (start - ORIGIN).magnitude() * f64::EPSILON > LAST_STEP;
    let found = (!coarse)
        .then(|| iterate(loci, hints, plane, start))
        .flatten();
    found.or_else(|| {
        let shift = start - ORIGIN;
        let loci: Vec<_> = loci.iter().map(|locus| locus.centered(start)).collect();
        let plane = plane.map(|(point, normal)| (point - shift, normal));
        Some(iterate(&loci, hints, plane, ORIGIN)? + shift)
    })
}

fn iterate(
    loci: &[Locus<'_>],
    hints: &mut [Option<Uv>],
    plane: Option<(Point3, Vector3)>,
    start: Point3,
) -> Option<Point3> {
    let mut point = start;
    for _ in 0..32 {
        let (mut matrix, mut rhs, mut residual) = (Matrix3::zero(), Vector3::zero(), 0_f64);
        let mut constrain = |foot: Point3, normals: [Vector3; 2]| {
            let distances = normals.map(|normal| normal.dot(foot - point));
            for (n, distance) in normals.into_iter().zip(distances) {
                matrix += Matrix3::from_cols(n * n.x, n * n.y, n * n.z);
                rhs += n * distance;
            }
            residual = residual.max(distances[0].hypot(distances[1]));
        };
        for (locus, hint) in loci.iter().zip(&mut *hints) {
            let foot = locus.foot(point, hint)?;
            constrain(foot, locus.normals((*hint)?)?);
        }
        if let Some((origin, normal)) = plane {
            constrain(origin, [normal.normalize(), Vector3::zero()]);
        }
        // For eigenvalues a <= b <= c of the normal matrix, abc / ((b + c) / 2)^2 <= a.
        let trace = matrix.x.x + matrix.y.y + matrix.z.z;
        let smallest = matrix.determinant() / (trace / 2.).powi(2);
        // The comparison also rejects NaN.
        if !matches!(
            smallest.partial_cmp(&(TRANSVERSALITY * TRANSVERSALITY)),
            Some(std::cmp::Ordering::Greater)
        ) {
            return None;
        }
        let step = matrix.invert()? * rhs;
        point += step;
        if step.magnitude() <= LAST_STEP {
            // A contact only lies on its supports within the tolerance, so it is no more exact.
            let contact = |locus: &Locus<'_>| matches!(locus, Locus::Contact(_));
            let accepted = match loci.iter().any(contact) {
                true => TOLERANCE,
                false => RESIDUAL,
            };
            return (residual <= accepted).then_some(point);
        }
    }
    None
}

#[derive(Clone, Copy, Debug)]
struct Station {
    t: f64,
    point: Point3,
    derivative: Vector3,
}

impl Station {
    /// Bezier controls of the cubic from `self` to `other`.
    fn controls(&self, other: &Self) -> [Point3; 4] {
        let h = (other.t - self.t) / 3.;
        [
            self.point,
            self.point + self.derivative * h,
            other.point - other.derivative * h,
            other.point,
        ]
    }
}

/// What the supports of a vertex leave open.
#[derive(Clone, Copy)]
enum Undetermined {
    /// The supports cross along this direction.
    Direction(Vector3),
    /// The supports share their tangent plane.
    Plane,
}

fn undetermined(loci: &[Locus<'_>], point: Point3) -> Option<Undetermined> {
    let normals = loci
        .iter()
        .map(|locus| {
            let mut parameters = None;
            locus.foot(point, &mut parameters)?;
            locus.normals(parameters?)
        })
        .collect::<Option<Vec<_>>>()?
        .concat();
    let pairs = (1..normals.len()).flat_map(|i| (0..i).map(move |j| (i, j)));
    let axis = pairs
        .map(|(i, j)| normals[i].cross(normals[j]))
        .max_by(|a, b| a.magnitude2().total_cmp(&b.magnitude2()))
        .filter(|axis| axis.magnitude() > TRANSVERSALITY);
    let Some(axis) = axis.map(InnerSpace::normalize) else {
        return Some(Undetermined::Plane);
    };
    normals
        .iter()
        .all(|normal| normal.dot(axis).abs() <= TRANSVERSALITY)
        .then_some(Undetermined::Direction(axis))
}

/// The point of the first locus nearest `point`, if it lies on all `loci`.
fn common_foot(loci: &[Locus<'_>], point: Point3) -> Option<Point3> {
    let common = loci.first()?.foot(point, &mut None)?;
    loci.iter()
        .all(|locus| locus.holds(common))
        .then_some(common)
}

/// `curve` if it lies on all `supports` within `tolerance`, and otherwise the intersection of two
/// supports that follows it.
pub(super) fn on_supports(
    curve: Curve3D,
    supports: &[ModelingSurface],
    tolerance: f64,
) -> Result<Curve3D, &'static str> {
    let reaches = |support| {
        follow(support, &curve).is_some_and(|points| {
            points
                .iter()
                .all(|(p, foot, _)| p.distance(*foot) <= tolerance)
        })
    };
    if supports.iter().all(reaches) {
        return Ok(curve);
    }
    let [a, b] = supports else {
        return Err("the curve misses its only readable surface");
    };
    let range = curve.range_tuple();
    let mut crossing = Crossing {
        guide: &curve,
        supports: vec![a, b],
        hints: vec![None; 2],
        range,
        shifts: [Vector3::zero(); 2],
        displacement: 0.,
    };
    crossing
        .station(range.0)
        .zip(crossing.station(range.1))
        .and_then(|(front, back)| crossing.trace(front, back))
        .ok_or("the curve misses its surfaces, which do not cross transversally along it")
}

/// Two supports crossed by the normal planes of a guide curve, one support below the guide, or
/// only the guide, continued to its vertices, when the supports touch along it.
struct Crossing<'a> {
    guide: &'a Curve3D,
    supports: Vec<&'a ModelingSurface>,
    hints: Vec<Option<Uv>>,
    /// where the guide passes the vertices of the edge, and the vectors from it to them
    range: (f64, f64),
    shifts: [Vector3; 2],
    displacement: f64,
}

impl Crossing<'_> {
    /// The foot on a single support. Nothing but the vertices tells where a free edge runs on it,
    /// so the guide is shifted to end there.
    fn foot(&mut self, support: &ModelingSurface, t: f64) -> Option<Station> {
        let ((a, b), [front, back]) = (self.range, self.shifts);
        let s = (t - a) / (b - a);
        let origin = self.guide.subs(t);
        let target = origin + front * (1. - s) + back * s;
        let der = self.guide.der(t) + (back - front) / (b - a);
        let (u, v) = nearest(support, target, self.hints[0])?;
        self.hints[0] = Some((u, v));
        let point = support.subs(u, v);
        self.displacement = self.displacement.max(point.distance(origin));
        let (du, dv, offset) = (support.uder(u, v), support.vder(u, v), target - point);
        // The offset stays normal to the surface: (T(t) - S(u, v)) . S_u = (T - S) . S_v = 0.
        let normal = Matrix2::new(
            du.magnitude2() - offset.dot(support.uuder(u, v)),
            du.dot(dv) - offset.dot(support.uvder(u, v)),
            du.dot(dv) - offset.dot(support.uvder(u, v)),
            dv.magnitude2() - offset.dot(support.vvder(u, v)),
        );
        let speed = normal.invert()? * Vector2::new(du.dot(der), dv.dot(der));
        Some(Station {
            t,
            point,
            derivative: du * speed.x + dv * speed.y,
        })
    }

    /// A point of the guide itself. Lines and conics go on past their range.
    fn contact(&mut self, t: f64) -> Option<Station> {
        tangent(self.guide, t)?;
        let point = self.guide.subs(t);
        if !matches!(self.guide, Curve3D::Line(_) | Curve3D::Conic(_)) {
            let (a, b) = self.guide.range_tuple();
            let end = self.guide.subs(t.clamp(a, b));
            self.displacement = self.displacement.max(point.distance(end));
        }
        Some(Station {
            t,
            point,
            derivative: self.guide.der(t),
        })
    }

    fn station(&mut self, t: f64) -> Option<Station> {
        let supports = match self.supports[..] {
            [] => return self.contact(t),
            [support] => return self.foot(support, t),
            [a, b, ..] => [a, b].map(Locus::support),
        };
        let (origin, der, der2) = (self.guide.subs(t), self.guide.der(t), self.guide.der2(t));
        let point = meet(&supports, &mut self.hints, Some((origin, der)), origin)?;
        self.displacement = self.displacement.max(point.distance(origin));
        let normal = |i: usize| {
            let (u, v) = self.hints[i]?;
            Some(self.supports[i].normal(u, v))
        };
        let tangent = normal(0)?.cross(normal(1)?);
        // The point stays in the moving plane: (P(t) - G(t)) . G'(t) = 0.
        let speed = (der.magnitude2() - (point - origin).dot(der2)) / tangent.dot(der);
        Some(Station {
            t,
            point,
            derivative: tangent * speed,
        })
    }

    /// The crossing from `front` to `back`, the stations at the ends of the range.
    fn trace(&mut self, front: Station, back: Station) -> Option<Curve3D> {
        let mut stations = vec![front];
        // The guide may only be once differentiable at its knots.
        let knots = interior_knots(self.guide, self.range);
        for t in knots.into_iter().chain([back.t]) {
            let to = match t == back.t {
                true => back,
                false => self.station(t)?,
            };
            let spacing = (t - stations.last()?.t) / span_samples(self.guide) as f64;
            self.refine(&mut stations, to, spacing, 12)?;
        }
        Some(hermite_spline(&stations))
    }

    /// Appends stations up to `to` until the cubics between them follow the crossing. The
    /// deviation is checked at least once per `spacing`, however long the cubics are.
    fn refine(
        &mut self,
        stations: &mut Vec<Station>,
        to: Station,
        spacing: f64,
        depth: usize,
    ) -> Option<()> {
        let from = *stations.last()?;
        let bezier = BSplineCurve::new(KnotVec::bezier_knot(3), from.controls(&to).to_vec());
        let checks = (((to.t - from.t) / spacing).ceil() as usize).max(4);
        let mut close = true;
        for i in 1..checks {
            let s = i as f64 / checks as f64;
            let station = self.station(from.t + (to.t - from.t) * s)?;
            close = station.point.distance(bezier.subs(s)) <= RESIDUAL;
            if !close {
                break;
            }
        }
        if close {
            stations.push(to);
            return Some(());
        }
        let depth = depth.checked_sub(1)?;
        let middle = self.station((from.t + to.t) / 2.)?;
        self.refine(stations, middle, spacing, depth)?;
        self.refine(stations, to, spacing, depth)
    }
}

/// Knots of a spline guide that split `range` into spans of useful length.
fn interior_knots(guide: &Curve3D, (a, b): (f64, f64)) -> Vec<f64> {
    let Some((knots, _)) = spline_knots(guide) else {
        return Vec::new();
    };
    let gap = (b - a) * 1e-6;
    let mut interior = knots.to_single_multi().0;
    interior.retain(|&t| t > a + gap && t < b - gap);
    interior.dedup_by(|t, s| *t - *s <= gap);
    interior
}

fn hermite_spline(stations: &[Station]) -> Curve3D {
    let last = stations.len() - 1;
    let mut knots = vec![stations[0].t; 4];
    let mut points = vec![stations[0].point];
    for (i, pair) in stations.windows(2).enumerate() {
        let controls = pair[0].controls(&pair[1]);
        points.extend([controls[1], controls[2]]);
        // Equal derivatives on both sides leave the joint itself redundant.
        let multiplicity = if i + 1 == last { 4 } else { 2 };
        knots.extend(vec![pair[1].t; multiplicity]);
    }
    points.push(stations[last].point);
    Curve3D::BSplineCurve(BSplineCurve::new(KnotVec::from(knots), points))
}

/// Widens a finite spline support from `domain` to `used` with its own boundary polynomials.
fn continued(surface: &Surface, domain: [Uv; 2], used: [Uv; 2]) -> Option<Surface> {
    let widen = |axis: usize| {
        let ((a, b), (lo, hi)) = (domain[axis], used[axis]);
        // Edges can peak slightly beyond their samples; roundoff is no reason to continue.
        let widened = |excess: f64| match excess > (b - a) * 1e-9 {
            true => excess * 1.01,
            false => 0.,
        };
        (a - widened(a - lo), b + widened(hi - b))
    };
    let (u, v) = (widen(0), widen(1));
    Some(match surface {
        Surface::BSplineSurface(surface) => {
            Surface::BSplineSurface(continued_surface(surface, u, v)?)
        }
        Surface::NurbsSurface(surface) => Surface::NurbsSurface(NurbsSurface::new(
            continued_surface(surface.non_rationalized(), u, v)?,
        )),
        // The sweep direction already covers the edges, so only the profile can end too early.
        Surface::SweptCurve(SweptCurve::ExtrudedCurve(extruded)) => {
            let profile = match extruded.entity_curve() {
                Curve3D::BSplineCurve(curve) => {
                    let (knots, points) =
                        continued_spline(curve.knot_vec(), curve.control_points(), u)?;
                    Curve3D::BSplineCurve(BSplineCurve::try_new(knots, points).ok()?)
                }
                Curve3D::NurbsCurve(curve) => {
                    let curve = curve.non_rationalized();
                    let (knots, points) =
                        continued_spline(curve.knot_vec(), curve.control_points(), u)?;
                    Curve3D::NurbsCurve(NurbsCurve::new(BSplineCurve::try_new(knots, points).ok()?))
                }
                _ => return None,
            };
            Surface::SweptCurve(SweptCurve::ExtrudedCurve(ExtrudedCurve::by_extrusion(
                profile,
                extruded.extruding_vector(),
            )))
        }
        _ => return None,
    })
}

fn continued_surface<P: ControlPoint<f64> + Tolerance>(
    surface: &BSplineSurface<P>,
    u: Uv,
    v: Uv,
) -> Option<BSplineSurface<P>> {
    let (mut uknots, mut vknots) = (surface.uknot_vec().clone(), surface.vknot_vec().clone());
    let mut rows = Vec::with_capacity(surface.control_points().len());
    for row in surface.control_points() {
        let (knots, row) = continued_spline(surface.vknot_vec(), row, v)?;
        vknots = knots;
        rows.push(row);
    }
    for j in 0..rows[0].len() {
        let column: Vec<_> = rows.iter().map(|row| row[j]).collect();
        let (knots, column) = continued_spline(surface.uknot_vec(), &column, u)?;
        uknots = knots;
        rows.iter_mut().zip(column).for_each(|(row, p)| row[j] = p);
    }
    BSplineSurface::try_new((uknots, vknots), rows).ok()
}

/// Moves the ends of a clamped spline outward to `(lo, hi)`. Every polynomial piece is kept.
fn continued_spline<P: ControlPoint<f64>>(
    knots: &KnotVec,
    points: &[P],
    (lo, hi): Uv,
) -> Option<(KnotVec, Vec<P>)> {
    let degree = knots.len().checked_sub(points.len() + 1)?;
    if !knots.is_clamped(degree) {
        return None;
    }
    let reversed = |knots: &[f64], points: &[P]| -> (Vec<f64>, Vec<P>) {
        (
            knots.iter().rev().map(|t| -t).collect(),
            points.iter().rev().copied().collect(),
        )
    };
    let (knots, points) = continued_end(knots, points, degree, hi);
    let (knots, points) = reversed(&knots, &points);
    let (knots, points) = continued_end(&knots, &points, degree, -lo);
    let (knots, points) = reversed(&knots, &points);
    Some((KnotVec::from(knots), points))
}

fn continued_end<P: ControlPoint<f64>>(
    knots: &[f64],
    points: &[P],
    degree: usize,
    end: f64,
) -> (Vec<f64>, Vec<P>) {
    let n = points.len();
    let (mut new_knots, mut new_points) = (knots.to_vec(), points.to_vec());
    if end <= knots[n] {
        return (new_knots, new_points);
    }
    new_knots[n..].fill(end);
    // Control i is the blossom of the last polynomial piece at the knots i + 1 ..= i + degree.
    for i in n - degree..n {
        let mut blossom = points[n - 1 - degree..].to_vec();
        for r in 1..=degree {
            let x = new_knots[i + r];
            for j in (r..=degree).rev() {
                let k = n - 1 - degree + j;
                let (a, b) = (knots[k], knots[k + degree + 1 - r]);
                let s = (x - a) / (b - a);
                blossom[j] = blossom[j - 1] + (blossom[j] - blossom[j - 1]) * s;
            }
        }
        new_points[i] = blossom[degree];
    }
    (new_knots, new_points)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn continued_supports_keep_their_polynomial_pieces() {
        let knots = |a: f64, b: f64| KnotVec::from(vec![a, a, a, 0.3, 0.3, 0.7, b, b, b]);
        let controls: Vec<Vec<_>> = (0..6)
            .map(|i| {
                (0..6)
                    .map(|j| {
                        let (x, y) = (i as f64, j as f64);
                        let weight = 1. + 0.1 * ((i * j) % 3) as f64;
                        Vector4::new(x, y, (x * 1.3).sin() + (y * 0.7).cos(), 1.) * weight
                    })
                    .collect()
            })
            .collect();
        let nurbs = NurbsSurface::new(BSplineSurface::new(
            (knots(0., 1.), knots(-1., 1.)),
            controls,
        ));
        let row = nurbs.non_rationalized().control_points()[2].clone();
        let profile = NurbsCurve::new(BSplineCurve::new(knots(0., 1.), row));
        let extruded =
            ExtrudedCurve::by_extrusion(Curve3D::NurbsCurve(profile), Vector3::new(0., 1., 5.));
        for (surface, v) in [
            (Surface::NurbsSurface(nurbs), (-1., 1.)),
            (
                Surface::SweptCurve(SweptCurve::ExtrudedCurve(extruded)),
                (0., 1.),
            ),
        ] {
            let used = [(-0.01, 1.02), (v.0 - 1e-15, v.1)];
            let wider = continued(&surface, [(0., 1.), v], used).unwrap();
            let (u, range) = ModelingSurface::try_from(&wider).unwrap().try_range_tuple();
            let u = u.unwrap();
            assert!((u.0 + 0.0101).abs() < 1e-12 && (u.1 - 1.0202).abs() < 1e-12);
            assert_eq!(range, Some(v), "roundoff does not continue a support");
            for i in 0..=60 {
                for j in 0..=20 {
                    let s = u.0 + (u.1 - u.0) * i as f64 / 60.;
                    let t = v.0 + (v.1 - v.0) * j as f64 / 20.;
                    // Evaluation beyond the last knot follows the boundary polynomial.
                    assert!(wider.subs(s, t).distance(surface.subs(s, t)) < 1e-11);
                }
            }
        }
    }

    #[test]
    fn only_contacts_with_ends_are_continued() {
        let [p, q] = [0., 1.].map(|y| Point3::new(0., y, 0.));
        let spline = BSplineCurve::new(KnotVec::bezier_knot(1), vec![p, q]);
        for (guide, continued) in [
            (Curve3D::Line(Line(p, q)), 0.),
            (Curve3D::BSplineCurve(spline), 2.),
        ] {
            let mut crossing = Crossing {
                guide: &guide,
                supports: Vec::new(),
                hints: Vec::new(),
                range: (0., 3.),
                shifts: [Vector3::zero(); 2],
                displacement: 0.,
            };
            let station = crossing.station(3.).unwrap();
            assert!(station.point.distance(Point3::new(0., 3., 0.)) < 1e-12);
            assert!((crossing.displacement - continued).abs() < 1e-12);
        }
    }

    #[test]
    fn crossings_need_transversal_supports() {
        let plane = |normal: Vector3| {
            let u = normal.cross(Vector3::new(0.3, 0.5, 0.7)).normalize();
            let v = normal.cross(u);
            ModelingSurface::Plane(truck_modeling::Plane::new(ORIGIN, ORIGIN + u, ORIGIN + v))
        };
        let floor = plane(Vector3::unit_z());
        let wall = plane(Vector3::unit_x());
        let start = Point3::new(1e-5, 2e-5, -3e-5);
        for (degrees, crosses) in [(90_f64, true), (10., true), (1., false), (0., false)] {
            let (sin, cos) = degrees.to_radians().sin_cos();
            let other = plane(Vector3::new(cos, sin, 0.));
            let planes = [&floor, &wall, &other].map(Locus::support);
            let point = meet(&planes, &mut [None; 3], None, start);
            assert_eq!(point.is_some(), crosses, "{degrees}");
            assert!(point.is_none_or(|p| p.distance(ORIGIN) < 1e-10));
        }
    }

    /// A support decides at the same distance wherever it is. The plane and the patch below lie
    /// in `2x + 3y + 6z = 0`, and every coordinate is exact in both places.
    #[test]
    fn acceptance_does_not_depend_on_the_position() {
        let grid = 2_f64.powi(-32);
        let (u, v) = (Vector3::new(3., -2., 0.), Vector3::new(12., 18., -13.));
        let normal = Vector3::new(2., 3., 6.) / 7.;
        for shift in [Vector3::zero(), Vector3::new(1e6, -1.5e6, 5e5)] {
            let corner = |i: usize, j: usize| ORIGIN + shift + u * i as f64 + v * j as f64;
            let plane = truck_modeling::Plane::new(corner(0, 0), corner(1, 0), corner(0, 1));
            let patch = truck_modeling::BSplineSurface::new(
                (KnotVec::bezier_knot(3), KnotVec::bezier_knot(3)),
                (0..4)
                    .map(|i| (0..4).map(|j| corner(i, j)).collect())
                    .collect(),
            );
            let supports = [
                ModelingSurface::Plane(plane),
                ModelingSurface::BSplineSurface(patch),
            ];
            for i in 0..200 {
                let s = i as f64 / 200.;
                let point = u * (3. * s) + v * (1. + s) + normal * (0.9e-8 + 0.2e-8 * s);
                let point = point.map(|x| (x / grid).round() * grid);
                let accepted = point.dot(normal).abs() <= RESIDUAL;
                for support in &supports {
                    let holds = Locus::support(support).holds(ORIGIN + shift + point);
                    assert_eq!(holds, accepted, "{i} {shift:?}");
                }
            }
        }
    }
}
