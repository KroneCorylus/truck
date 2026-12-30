use super::*;
use rustc_hash::FxHashSet as HashSet;
use truck_topology::shell::ShellCondition;

/// The input face supporting an output face. Orientation changes retain the same origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceOrigin<S> {
    /// A face in the target shell.
    Shell(FaceID<S>),
    /// A face in the trimmed cutting shell (including caps on closed targets).
    Cutter(FaceID<S>),
    /// A cap on the unbounded plane supplied to [`try_split_shell_by_plane`].
    Plane,
}

/// Both sides of a shell partition, with an origin for every output face ID.
#[derive(Clone, Debug)]
pub struct ShellPartition<C, S> {
    /// Connected pieces behind the oriented cutter; inside for [`try_trim_shell`].
    pub negative: Vec<Shell<Point3, C, S>>,
    /// Connected pieces in front of the oriented cutter; outside for [`try_trim_shell`].
    pub positive: Vec<Shell<Point3, C, S>>,
    /// Output face ID to input face. Opposite cap orientations retain the same cutter origin.
    pub ancestry: HashMap<FaceID<S>, FaceOrigin<S>>,
}

type PolyShell = Shell<Point3, PolylineCurve<Point3>, Option<PolygonMesh>>;

fn triangulate<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shell: &Shell<Point3, C, S>,
    tol: f64,
) -> Result<PolyShell, Diagnostic> {
    truck_base::diagnostics::validate_tolerance(tol, "split_shell")?;
    if shell.is_empty()
        || !matches!(
            shell.shell_condition(),
            ShellCondition::Oriented | ShellCondition::Closed
        )
        || shell
            .iter()
            .any(|f| f.absolute_boundaries().iter().any(|w| !w.is_closed()))
    {
        return Err(Diagnostic::new(
            Code::InvalidInputTopology,
            "split_shell",
            "validate_input",
        ));
    }
    let poly = shell.triangulation(tol);
    if let Some(i) = poly.iter().position(|f| f.surface().is_none()) {
        return Err(Diagnostic::new(Code::TessellationFailed, "split_shell", "tessellate").face(i));
    }
    Ok(poly)
}

fn separation_error() -> Diagnostic {
    Diagnostic::new(
        Code::CutterDoesNotSeparate,
        "split_shell",
        "validate_partition",
    )
}

fn finish<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    sides: [AltCurveShell<C, S>; 2],
    sources: &HashMap<FaceID<S>, FaceID<S>>,
    cutter: &Shell<Point3, C, S>,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic> {
    // Map both sides together so cut and cap edges share identity.
    let joined: AltCurveShell<C, S> = sides.iter().flatten().cloned().collect();
    let converted = convert_shell(
        &joined,
        OriginalTopology::default(),
        &HashMap::default(),
        tol,
    )?;
    let cutter_ids: HashSet<_> = cutter.iter().map(Face::id).collect();
    let ancestry = joined
        .iter()
        .zip(&converted)
        .map(|(old, new)| {
            let id = sources[&old.id()];
            let source = if cutter_ids.contains(&id) {
                FaceOrigin::Cutter(id)
            } else {
                FaceOrigin::Shell(id)
            };
            (new.id(), source)
        })
        .collect();
    let negative: Shell<_, _, _> = converted.iter().take(sides[0].len()).cloned().collect();
    let positive: Shell<_, _, _> = converted.iter().skip(sides[0].len()).cloned().collect();
    Ok(ShellPartition {
        negative: negative.connected_components(),
        positive: positive.connected_components(),
        ancestry,
    })
}

/// Splits an oriented open or closed shell by an oriented, trimmed open cutting shell.
///
/// The cutter must fully separate the target. Its normals point from `negative` to
/// `positive`; reversing the cutter exchanges the sides. Closed targets receive cutter
/// caps and every returned component is checked for closure. Open targets receive only
/// portions of their own faces. A slit ending inside the target, a disjoint cutter, or
/// contact without separation returns [`Code::CutterDoesNotSeparate`]. Coincident regions
/// are unsupported. Every target component must be reached by the cutter; uncut
/// disconnected components are rejected rather than assigned an extrapolated side. The cutter must be embedded and consistently oriented; arbitrary
/// self-intersections are not certified. `tol` has the same chord-error role as in [`and`].
///
/// For a solid with multiple boundary shells, use a single shell containing all its faces;
/// group each resulting side with [`try_solid_components`] to retain cavities and bodies.
/// The inputs and their IDs are unchanged, and ancestry includes cap faces from the cutter.
pub fn try_split_shell<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shell: &Shell<Point3, C, S>,
    cutter: &Shell<Point3, C, S>,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic> {
    split(shell, cutter, tol).map_err(|e| e.operation("split_shell"))
}

fn split<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shell: &Shell<Point3, C, S>,
    cutter: &Shell<Point3, C, S>,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic> {
    let poly0 = if shell.shell_condition() == ShellCondition::Closed {
        let solid = Solid::new_unchecked(shell.connected_components());
        let (poly, _, nesting) =
            components::triangulate_boundaries(&solid, tol).map_err(|e| e.operand(0))?;
        if nesting.inverted {
            return Err(
                Diagnostic::new(Code::UnboundedResult, "split_shell", "validate_input").operand(0),
            );
        }
        let by_id: HashMap<_, _> = solid
            .face_iter()
            .zip(poly)
            .map(|(face, poly)| (face.id(), poly))
            .collect();
        shell.iter().map(|face| by_id[&face.id()].clone()).collect()
    } else {
        triangulate(shell, tol).map_err(|e| e.operand(0))?
    };
    let poly1 = triangulate(cutter, tol).map_err(|e| e.operand(1))?;
    if cutter.shell_condition() == ShellCondition::Closed {
        return Err(
            Diagnostic::new(Code::UnsupportedTopology, "split_shell", "validate_input").operand(1),
        );
    }
    let DividedBoundaries {
        classes: [cls0, cls1],
        sources,
        ..
    } = divide_boundaries(
        [shell, cutter],
        [&poly0, &poly1],
        tol,
        shell.shell_condition() == ShellCondition::Closed,
    )
    .map_err(|e| {
        if e.stage == "divide_faces"
            && e.cause
                .as_ref()
                .is_some_and(|cause| cause.code == "TRUCK_TOPOLOGY_NOT_SIMPLE_WIRE")
        {
            separation_error().with_coded_source(e)
        } else {
            e
        }
    })?;
    if cls0.has_coincident_faces() {
        return Err(Diagnostic::new(
            Code::UnsupportedGeometry,
            "split_shell",
            "coincident_faces",
        ));
    }
    let [mut negative, mut positive, unknown] = cls0.and_or_unknown();
    // An undecided component has not been separated by this finite cutter. Guessing a
    // side from an untrimmed support could silently extend the cutter beyond its edges.
    if !unknown.is_empty() || negative.is_empty() || positive.is_empty() {
        return Err(separation_error());
    }
    if shell.shell_condition() == ShellCondition::Closed {
        let [mut caps, mut outside, unknown] = cls1.and_or_unknown();
        classify_unknown(
            unknown,
            &[poly0.to_polygon()],
            &mut caps,
            &mut outside,
            tol,
            false,
        )
        .ok_or_else(|| {
            Diagnostic::new(Code::ClassificationFailed, "split_shell", "classify_caps")
        })?;
        positive.extend(caps.iter().map(Face::inverse));
        negative.append(&mut caps);
        if negative.shell_condition() != ShellCondition::Closed
            || positive.shell_condition() != ShellCondition::Closed
        {
            return Err(separation_error());
        }
    } else {
        // A partial cut leaves a retraced edge in a face rather than two regions.
        for face in negative.iter().chain(&positive) {
            let mut edges = HashSet::default();
            if face.edge_iter().any(|e| !edges.insert(e.id())) {
                return Err(separation_error());
            }
        }
    }
    finish([negative, positive], &sources, cutter, tol)
}

/// Partitions a shell into portions inside (`negative`) and outside (`positive`) a solid.
///
/// This trims the target faces without adding cutter faces, even for closed targets.
/// Empty sides are successful. The solid uses the same oriented nesting/complement
/// contract as [`and`]. Disconnected open targets are supported. Every output face has
/// a [`FaceOrigin::Shell`]. Portions coincident with the solid boundary belong to
/// `negative` (inside), regardless of the target orientation. The tolerance and failure contract follow [`try_split_shell`].
pub fn try_trim_shell<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shell: &Shell<Point3, C, S>,
    solid: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic> {
    trim(shell, solid, tol).map_err(|e| e.operation("trim_shell"))
}

fn trim<C: ShapeOpsCurve<S>, S: ShapeOpsSurface>(
    shell: &Shell<Point3, C, S>,
    solid: &Solid<Point3, C, S>,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic> {
    let poly0 = triangulate(shell, tol).map_err(|e| e.operand(0))?;
    let (poly1, meshes, nesting) =
        components::triangulate_boundaries(solid, tol).map_err(|e| e.operand(1))?;
    let cutter = solid.face_iter().cloned().collect();
    let DividedBoundaries {
        classes: [cls0, _],
        sources,
        ..
    } = divide_boundaries([shell, &cutter], [&poly0, &poly1], tol, false)?;
    let [mut inside, mut outside, unknown] = cls0.trimmed_shells();
    classify_unknown(
        unknown,
        &meshes,
        &mut inside,
        &mut outside,
        tol,
        nesting.inverted,
    )
    .ok_or_else(|| Diagnostic::new(Code::ClassificationFailed, "trim_shell", "classify_faces"))?;
    finish([inside, outside], &sources, &Shell::default(), tol)
}

/// Splits by an unbounded oriented plane, constructing its trim beyond the target's mesh.
///
/// Plane caps are recorded as [`FaceOrigin::Plane`]. Other faces retain target ancestry.
/// A degenerate or nonfinite plane returns [`Code::InvalidParameter`].
pub fn try_split_shell_by_plane<C, S>(
    shell: &Shell<Point3, C, S>,
    plane: Plane,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic>
where
    C: ShapeOpsCurve<S> + From<Line<Point3>>,
    S: ShapeOpsSurface + From<Plane>,
{
    split_by_plane(shell, plane, tol).map_err(|e| e.operation("split_shell_by_plane"))
}

fn split_by_plane<C, S>(
    shell: &Shell<Point3, C, S>,
    plane: Plane,
    tol: f64,
) -> Result<ShellPartition<C, S>, Diagnostic>
where
    C: ShapeOpsCurve<S> + From<Line<Point3>>,
    S: ShapeOpsSurface + From<Plane>,
{
    let cross = plane.u_axis().cross(plane.v_axis());
    if !plane.origin().to_vec().is_finite() || !cross.is_finite() || cross.magnitude2() == 0.0 {
        return Err(Diagnostic::new(
            Code::InvalidParameter,
            "split_shell_by_plane",
            "validate_input",
        ));
    }
    let matrix = Matrix3::from_cols(plane.u_axis(), plane.v_axis(), cross.normalize());
    let inverse = matrix
        .invert()
        .filter(|m| m.x.is_finite() && m.y.is_finite() && m.z.is_finite())
        .ok_or_else(|| {
            Diagnostic::new(
                Code::InvalidParameter,
                "split_shell_by_plane",
                "validate_input",
            )
        })?;
    let poly = triangulate(shell, tol).map_err(|e| e.operand(0))?;
    let bbox = poly.to_polygon().bounding_box();
    let corners = [bbox.min(), bbox.max()];
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for i in 0..8 {
        let p = Point3::new(
            corners[i & 1].x,
            corners[(i >> 1) & 1].y,
            corners[(i >> 2) & 1].z,
        );
        let uv = inverse * (p - plane.origin());
        if !uv.is_finite() {
            return Err(Diagnostic::new(
                Code::InvalidParameter,
                "split_shell_by_plane",
                "construct_plane",
            ));
        }
        for j in 0..2 {
            min[j] = min[j].min(uv[j]);
            max[j] = max[j].max(uv[j]);
        }
    }
    for j in 0..2 {
        let margin = (max[j] - min[j]).max(1.0);
        min[j] -= margin;
        max[j] += margin;
        if !min[j].is_finite() || !max[j].is_finite() {
            return Err(Diagnostic::new(
                Code::InvalidParameter,
                "split_shell_by_plane",
                "construct_plane",
            ));
        }
    }
    let vertices = [
        (min[0], min[1]),
        (max[0], min[1]),
        (max[0], max[1]),
        (min[0], max[1]),
    ]
    .map(|(u, v)| Vertex::new(plane.subs(u, v)));
    if vertices.iter().any(|v| !v.point().to_vec().is_finite()) {
        return Err(Diagnostic::new(
            Code::InvalidParameter,
            "split_shell_by_plane",
            "construct_plane",
        ));
    }
    let wire = (0..4)
        .map(|i| {
            let a = &vertices[i];
            let b = &vertices[(i + 1) % 4];
            Edge::new(a, b, Line(a.point(), b.point()).into())
        })
        .collect();
    let face = Face::try_new(vec![wire], plane.into()).map_err(|e| {
        Diagnostic::new(
            Code::InvalidInputTopology,
            "split_shell_by_plane",
            "construct_plane",
        )
        .with_coded_source(e)
    })?;
    let mut result = split(shell, &vec![face].into(), tol)?;
    for source in result.ancestry.values_mut() {
        if matches!(source, FaceOrigin::Cutter(_)) {
            *source = FaceOrigin::Plane;
        }
    }
    Ok(result)
}
