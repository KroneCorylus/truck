// Spatial identity for Boolean topology, below the general geometry search tolerance.
const BOOLEAN_IDENTITY: f64 = truck_base::tolerance::TOLERANCE2;

mod divide_face;
mod faces_classification;
mod integrate;
pub(crate) mod intersection_curve;
mod loops_store;
mod polyline_construction;
pub use integrate::{
    and, or, solid_components, subtract, subtract_with_effect, try_and, try_and_with_history,
    try_or, try_or_with_history, try_solid_components, try_split_shell, try_split_shell_by_plane,
    try_subtract, try_subtract_with_effect, try_sweep_along_wire, try_trim_shell, FaceOrigin,
    ShapeOpsCurve, ShapeOpsSurface, ShellPartition, SubtractionResult, SweepFace, SweepResult,
};
pub(crate) use integrate::{try_smooth_leader, union_with_history};
