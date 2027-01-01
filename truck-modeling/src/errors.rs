use thiserror::Error;

/// Modeling errors
#[derive(Debug, PartialEq, Eq, Error)]
pub enum Error {
    /// An unsupported or inconsistent G0 Boundary curve network.
    #[error("Boundary: {0}")]
    InvalidBoundary(String),
    /// An unsupported or inconsistent G0 Fill boundary.
    #[error("Fill: {0}")]
    InvalidFill(&'static str),
    /// Sweep tolerance must be finite and at least the kernel coincidence tolerance.
    #[error("sweep tolerance must be finite and at least 1e-6")]
    InvalidSweepTolerance,
    /// A fixed-normal sweep path stops advancing along the profile normal.
    #[error("fixed-normal sweep folds or becomes tangent to the profile at path edge {0}")]
    FixedSweepFold(usize),
    /// wrapper of topological error
    #[error(transparent)]
    FromTopology(#[from] truck_topology::errors::Error),
    /// tried to attach a plane to a wire that was not on one plane.
    /// cf. [`builder::try_attach_plane`](../builder/fn.try_attach_plane.html)
    #[error("cannot attach a plane to a wire that is not on one plane.")]
    WireNotInOnePlane,
    /// a curve has no point at a parameter the operation needs, as an intersection curve where
    /// its surfaces cannot be solved together.
    #[error("a curve has no point at a parameter the operation needs.")]
    UnresolvedCurve,
    /// tried to create homotopy for two wires with different numbers of edges.
    /// cf. [`builder::try_wire_homotopy`](../builder/fn.try_wire_homotopy.html)
    #[error("The wires must contain the same number of edges to create a homotopy.")]
    NotSameNumberOfEdges,
    /// a loft needs at least two sections.
    /// cf. [`builder::try_loft_shell`](../builder/fn.try_loft_shell.html)
    #[error("a loft needs at least two sections.")]
    TooFewLoftSections,
    /// the sections of a loft must have the same number of edges.
    /// cf. [`builder::try_loft_shell`](../builder/fn.try_loft_shell.html)
    #[error("sections {0} and {1} of the loft have different numbers of edges.")]
    LoftSectionsMismatch(usize, usize),
    /// two sections of a loft are the same wire, or lie on each other.
    /// cf. [`builder::try_loft_shell`](../builder/fn.try_loft_shell.html)
    #[error("sections {0} and {1} of the loft coincide; closed lofts and repeated sections are not supported.")]
    LoftSectionsCoincide(usize, usize),
    /// a curve that cannot be lofted: an intersection curve or a curve on a surface, which has no
    /// exact NURBS form, or a NURBS curve whose end weights differ.
    #[error("the curve has no NURBS form usable for lofting: an intersection curve, a curve on a surface, or unequal weights at its ends.")]
    NoNurbsForm,
    /// a sweep path with a gap or a corner at a vertex.
    /// cf. [`builder::sweep_along_wire`](../builder/fn.sweep_along_wire.html)
    #[error("the path is not continuous and tangent continuous at vertex {0}.")]
    PathNotSmooth(usize),
    /// an edge of a sweep path that bends more tightly than the profile is wide, so the sweep
    /// would fold over.
    /// cf. [`builder::sweep_along_wire`](../builder/fn.sweep_along_wire.html)
    #[error("edge {0} of the path bends more tightly than the profile is wide.")]
    PathTooTight(usize),
    /// a closed sweep path around which the profile does not return to where it started.
    /// cf. [`builder::sweep_along_wire`](../builder/fn.sweep_along_wire.html)
    #[error("the profile does not return to its start around the closed path; only planar closed paths are supported.")]
    ClosedPathNotPlanar,
    /// an offset that would make a radius of the surface vanish.
    /// cf. [`Surface::offset`](../enum.Surface.html#method.offset)
    #[error("the offset would make a radius of the surface non-positive.")]
    OffsetRadiusNotPositive,
    /// a surface that has no offset of its own kind.
    /// cf. [`Surface::offset`](../enum.Surface.html#method.offset)
    #[error("the surface has no offset of its own kind: supported analytic surfaces require planes, spheres, extruded lines/circles or revolved lines/circles under similarity transforms.")]
    NoTypedOffset,
}

#[test]
fn print_messages() {
    use std::io::Write;
    writeln!(
        &mut std::io::stderr(),
        "****** test of the expressions of error messages ******\n"
    )
    .unwrap();
    writeln!(
        &mut std::io::stderr(),
        "{}\n",
        Error::FromTopology(truck_topology::errors::Error::SameVertex)
    )
    .unwrap();
    writeln!(&mut std::io::stderr(), "{}\n", Error::WireNotInOnePlane).unwrap();
    writeln!(
        &mut std::io::stderr(),
        "*******************************************************"
    )
    .unwrap();
}

impl Error {
    /// Stable external error code. Display messages are not a machine-readable contract.
    pub fn code(&self) -> &'static str {
        match self {
            Self::InvalidBoundary(..) => "TRUCK_MODELING_INVALID_BOUNDARY",
            Self::InvalidFill(..) => "TRUCK_MODELING_INVALID_FILL",
            Self::InvalidSweepTolerance => "TRUCK_MODELING_INVALID_SWEEP_TOLERANCE",
            Self::FixedSweepFold(..) => "TRUCK_MODELING_FIXED_SWEEP_FOLD",
            Self::FromTopology(error) => error.code(),
            Self::WireNotInOnePlane => "TRUCK_MODELING_WIRE_NOT_IN_ONE_PLANE",
            Self::UnresolvedCurve => "TRUCK_MODELING_UNRESOLVED_CURVE",
            Self::NotSameNumberOfEdges => "TRUCK_MODELING_NOT_SAME_NUMBER_OF_EDGES",
            Self::TooFewLoftSections => "TRUCK_MODELING_TOO_FEW_LOFT_SECTIONS",
            Self::LoftSectionsMismatch(..) => "TRUCK_MODELING_LOFT_SECTIONS_MISMATCH",
            Self::LoftSectionsCoincide(..) => "TRUCK_MODELING_LOFT_SECTIONS_COINCIDE",
            Self::NoNurbsForm => "TRUCK_MODELING_NO_NURBS_FORM",
            Self::PathNotSmooth(..) => "TRUCK_MODELING_PATH_NOT_SMOOTH",
            Self::PathTooTight(..) => "TRUCK_MODELING_PATH_TOO_TIGHT",
            Self::ClosedPathNotPlanar => "TRUCK_MODELING_CLOSED_PATH_NOT_PLANAR",
            Self::OffsetRadiusNotPositive => "TRUCK_MODELING_OFFSET_RADIUS_NOT_POSITIVE",
            Self::NoTypedOffset => "TRUCK_MODELING_NO_TYPED_OFFSET",
        }
    }
}

impl truck_base::diagnostics::CodedError for Error {
    fn code(&self) -> &'static str { self.code() }
}
