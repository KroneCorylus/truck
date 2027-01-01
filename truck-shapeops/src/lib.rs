//! Crate for operation shapes. Provides boolean operations to Solid, and shape healing for importing shapes from other CAD systems.
//!
//! # Current Status
//!
//! ## Boolean Operation
//!
//! Boolean operations are supported for shapes where faces intersect transversally or lie on the same surface.
//! Faces that only touch, along a curve, along a common edge or at a point, are not cut; the result then keeps
//! one shell per solid. Coincident faces are cut along each other's boundaries; their overlap is kept once when
//! the outward normals agree and dropped when they oppose. Pieces of boundary that two coincident faces share
//! must be discretized identically, which holds for planar faces and for shared curves.
//! Tangent crossings sampled by the interference mesh are split into branches with shared
//! singular vertices, with curvature distinguishing crossings from contact. Equal-radius
//! perpendicular cylinders (Steinmetz intersection and union), a sphere subtracted from an
//! equal-radius blind bore, and a rod subtracted through an equal-width slot are supported.
//! Singularities missed by the mesh and higher-order contacts remain outside this support.
//!
//! A solid may contain disconnected exteriors, cavities, and islands inside cavities. Shell
//! orientation and nesting define material; shell order does not. [`solid_components`] groups
//! bounded results into bodies, each with its exterior first and its cavities afterward for
//! STEP export. [`subtract`] handles empty cutters; empty inputs also compose with [`and`] and
//! [`or`]. Detected invalid shell sets and invalid result topology return `None`.
//!
//! The kernel works in absolute units: two points closer than the `TOLERANCE` of `truck-base`,
//! `1e-6`, are the same point, and the `tol` of `and` and `or` is a chord error in the same
//! units. Choose the units of a model so that its features are large against `TOLERANCE`, and
//! `tol` below its smallest feature.
//!
//! Intersection-curve samples are reused across unchanged clones and boolean calls. On the
//! 100-hole plate benchmark (release, `tol = 0.01`), this reduces total time from 81.0 s to
//! 11.3 s and face division from 71.1 s to 3.8 s; face pairing remains about 15 ms. Whole-shell
//! meshes are retained because inside/outside ray classification needs the remote faces too.
//!
//! ## Path sweeps
//!
//! [`try_sweep_along_wire`] sweeps smooth runs on their original curves and trims
//! non-tangent corners by their extended surface intersections. Line-only paths use
//! exact planar bisector miters; symmetric curved sections also retain planar miters.
//! [`SweepResult`] retains input profile/path indices on every trimmed face.
//!
//! ## Shell partitions
//!
//! [`try_split_shell`] partitions open or closed shells with a trimmed open cutter;
//! [`try_split_shell_by_plane`] uses an unbounded oriented plane. Closed targets
//! receive caps from the cutter. [`try_trim_shell`] keeps both the inside and outside
//! portions of an open shell against a solid, without caps. [`ShellPartition`] records
//! every output face's input origin for stable application names.
//!
//! ## Fillet and Chamfer
//!
//! Fillets and chamfers can be applied to a single edge whose end vertices are each adjacent to exactly three faces.
//! Fillets with a constant or varying radius and chamfers can also follow a tangent-continuous chain of edges, of a solid with
//! `try_fillet_solid_along_wire` and `try_chamfer_solid_along_wire`, and of a shell that may be open with
//! `try_fillet_shell_along_wire` and `try_chamfer_shell_along_wire`. The chain may end at vertices with any number of faces,
//! and on the free boundary of a shell. Results that cut into a hole or another face are refused, within the limits that
//! the `fillet` module names.
//! `fillet_edges` blends equal-radius straight-edge chains on closed convex planar shells, with exact spherical patches at three-edge corners.
//! Two selected edges at an orthogonal corner meet along an elliptical miter seam.
//! `fillet::chamfer_solid_edges` constructs equal-distance corner chamfers with intersecting
//! bevel planes, including two- and three-edge selections, and returns modeling face history.
//!
//! ## Local Operations
//!
//! `local::move_faces` moves a group of faces, rigidly with their edges when their boundary stays on the neighbouring
//! surfaces, such as a hole through a plate, and by re-intersection otherwise. `local::offset_faces` offsets faces
//! along their normals.
//! `local::intersect_surfaces` gives the curves where two surfaces meet over given parameter rectangles, exact for
//! a plane against a plane, a cylinder or a cone normal to it, and lifted from the tessellations otherwise.
//! `local::replace_surfaces` gives faces new surfaces and re-intersects them with their neighbours: planes, cylinders and cones.
//! `local::delete_face` removes a four-edged face between planes, such as the fillet or chamfer of one edge, and
//! restores the sharp edge.
//! `local::draft` tilts planar and cylindrical faces about a neutral plane, cylinders becoming cones.
//! `local::shell` hollows a convex-edged solid to walls of a thickness, with chosen faces opened.
//! `local::thicken` thickens an open planar, cylindrical or spherical support exactly;
//! `local::try_thicken_between` selects signed distances on either side.

#![cfg_attr(not(debug_assertions), deny(warnings))]
#![deny(clippy::all, rust_2018_idioms)]
#![warn(
    missing_docs,
    missing_debug_implementations,
    trivial_casts,
    trivial_numeric_casts,
    unsafe_code,
    unstable_features,
    unused_import_braces,
    unused_qualifications
)]

mod sewing;
pub mod thread;
pub use sewing::sew_shell;
mod healing;
#[doc(hidden)]
pub mod profile;
pub use healing::{RobustSplitClosedEdgesAndFaces, SplitClosedEdgesAndFaces};
mod transversal;
pub use transversal::{
    and, or, solid_components, subtract, subtract_with_effect, try_and, try_and_with_history,
    try_or, try_or_with_history, try_solid_components, try_split_shell, try_split_shell_by_plane,
    try_subtract, try_subtract_with_effect, try_sweep_along_wire, try_trim_shell, FaceOrigin,
    ShapeOpsCurve, ShapeOpsSurface, ShellPartition, SubtractionResult, SweepFace, SweepResult,
};
mod alternative;
pub mod local;

/// Attaching fillets and chamfers
///
/// # Current Status
/// Fillets and chamfers can be applied to a single edge whose end vertices are each adjacent to exactly three faces.
/// Fillets with a constant or varying radius and chamfers can also follow a tangent-continuous chain of edges, of a solid with
/// [`fillet::try_fillet_solid_along_wire`] and [`fillet::try_chamfer_solid_along_wire`], and of a shell that may be open with
/// [`fillet::try_fillet_shell_along_wire`] and [`fillet::try_chamfer_shell_along_wire`]. `fillet_edges` adds equal-radius spherical
/// corners where three selected edges of a closed convex planar shell meet.
/// Two-edge orthogonal corners use elliptical miters. `chamfer_solid_edges` adds equal-distance
/// planar corner chamfers to modeling solids, preserving unselected edges along their remaining length.
pub mod fillet;
