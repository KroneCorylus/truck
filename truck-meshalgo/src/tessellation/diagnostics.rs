//! Tessellation APIs that expose omitted faces.
use super::*;
use std::result::Result;
use truck_base::diagnostics::{validate_tolerance, Code, Diagnostic, Report};

/// Identifies faces omitted from a tessellated shape, in input traversal order.
pub trait MeshingDiagnostics {
    /// `(shell_index, face_index)` for every face without a mesh.
    fn missing_faces(&self) -> Vec<(usize, usize)>;
    /// Whether a curve around this missing face could not be sampled.
    fn is_unsampled(&self, _face: (usize, usize)) -> bool { false }
}
impl MeshingDiagnostics for Shell<Point3, PolylineCurve, Option<PolygonMesh>> {
    fn missing_faces(&self) -> Vec<(usize, usize)> {
        self.iter()
            .enumerate()
            .filter(|(_, f)| f.surface().is_none())
            .map(|(i, _)| (0, i))
            .collect()
    }
    fn is_unsampled(&self, (_, face): (usize, usize)) -> bool {
        let mut edges = self.get(face).into_iter().flat_map(Face::edge_iter);
        edges.any(|edge| edge.curve().is_empty())
    }
}
impl MeshingDiagnostics for CompressedShell<Point3, PolylineCurve, Option<PolygonMesh>> {
    fn missing_faces(&self) -> Vec<(usize, usize)> {
        self.faces
            .iter()
            .enumerate()
            .filter(|(_, f)| f.surface.is_none())
            .map(|(i, _)| (0, i))
            .collect()
    }
    fn is_unsampled(&self, (_, face): (usize, usize)) -> bool {
        let boundaries = self.faces.get(face).map(|face| &face.boundaries);
        let mut indices = boundaries.into_iter().flatten().flatten();
        indices.any(|i| (self.edges.get(i.index)).is_some_and(|edge| edge.curve.is_empty()))
    }
}
impl<P, C, S> MeshingDiagnostics for Solid<P, C, S>
where Shell<P, C, S>: MeshingDiagnostics
{
    fn missing_faces(&self) -> Vec<(usize, usize)> {
        self.boundaries()
            .iter()
            .enumerate()
            .flat_map(|(i, s)| s.missing_faces().into_iter().map(move |(_, j)| (i, j)))
            .collect()
    }
    fn is_unsampled(&self, (shell, face): (usize, usize)) -> bool {
        let shell = self.boundaries().get(shell);
        shell.is_some_and(|shell| shell.is_unsampled((0, face)))
    }
}
impl<P, C, S> MeshingDiagnostics for CompressedSolid<P, C, S>
where CompressedShell<P, C, S>: MeshingDiagnostics
{
    fn missing_faces(&self) -> Vec<(usize, usize)> {
        self.boundaries
            .iter()
            .enumerate()
            .flat_map(|(i, s)| s.missing_faces().into_iter().map(move |(_, j)| (i, j)))
            .collect()
    }
    fn is_unsampled(&self, (shell, face): (usize, usize)) -> bool {
        let shell = self.boundaries.get(shell);
        shell.is_some_and(|shell| shell.is_unsampled((0, face)))
    }
}
fn report<T: MeshingDiagnostics>(value: T, operation: &'static str) -> Report<T> {
    let diagnostics = value
        .missing_faces()
        .into_iter()
        .map(|face| {
            let (code, stage) = match value.is_unsampled(face) {
                true => (Code::ProjectionFailed, "sample_boundary"),
                false => (Code::TessellationFailed, "tessellate"),
            };
            Diagnostic::new(code, operation, stage)
                .shell(face.0)
                .face(face.1)
        })
        .collect();
    Report { value, diagnostics }
}

/// Tessellates and reports every omitted face. Completeness does not certify mesh closure.
pub fn triangulation_with_diagnostics<T: MeshableShape>(
    shape: &T,
    tol: f64,
) -> Result<Report<T::MeshedShape>, Diagnostic>
where
    T::MeshedShape: MeshingDiagnostics,
{
    validate_tolerance(tol, "triangulation")?;
    Ok(report(shape.triangulation(tol), "triangulation"))
}

/// Robust tessellation with every omitted face reported.
pub fn robust_triangulation_with_diagnostics<T: RobustMeshableShape>(
    shape: &T,
    tol: f64,
) -> Result<Report<T::MeshedShape>, Diagnostic>
where
    T::MeshedShape: MeshingDiagnostics,
{
    validate_tolerance(tol, "robust_triangulation")?;
    Ok(report(
        shape.robust_triangulation(tol),
        "robust_triangulation",
    ))
}

/// Strict tessellation: returns the first omitted face as an error instead of a partial mesh.
/// Use [`triangulation_with_diagnostics`] to inspect all omissions.
pub fn try_triangulation<T: MeshableShape>(
    shape: &T,
    tol: f64,
) -> Result<T::MeshedShape, Diagnostic>
where
    T::MeshedShape: MeshingDiagnostics,
{
    let report = triangulation_with_diagnostics(shape, tol)?;
    match report.diagnostics.into_iter().next() {
        Some(error) => Err(error),
        None => Ok(report.value),
    }
}
