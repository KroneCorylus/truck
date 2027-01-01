# Operation diagnostics

Use the diagnostic APIs when a caller needs to distinguish failure conditions. Most
operations also have a form without `try_` that returns `Option` and discards the
diagnostic. The modeling, topology, geometry, drafting and mesh error enums expose `code()`.
Import `truck_base::diagnostics::CodedError` for a common error-code interface.

`try_sweep_along_wire` reports the zero-based path vertex of a failing corner in
`context.selection_index` and in its message. Extension, frame closure, intersection,
sewing and output validation failures retain their stage; run construction retains
its modeling error as the cause.

## Rust

```rust
use truck_base::diagnostics::Code;
use truck_shapeops::try_subtract;

// target, cutter and tolerance are supplied by the application.
match try_subtract(&target, &cutter, tolerance) {
    Ok(solid) => accept(solid),
    Err(error) => match error.code {
        Code::InvalidTolerance => request_valid_tolerance(error.context.value.as_deref()),
        Code::InvalidInputTopology => reject_operand(error.context.operand),
        _ => report_error(error),
    },
}
```

`Diagnostic` implements `std::error::Error` and `serde::Serialize`. Its fields are:

| Field | Meaning |
| --- | --- |
| `code` | Typed `Code` in Rust; stable `TRUCK_...` string when serialized |
| `operation` | Public operation, such as `subtract` or `fillet_solid_along_wire` |
| `stage` | Where the failure was observed, such as `validate_input`, `find_contact`, or `trim_faces` |
| `message` | Human explanation; never parse it for application logic |
| `context` | Optional operand, shell, face, edge, selection, dependency and parameter locations |
| `cause` | Optional immediate underlying error code and message |

Original underlying Rust errors are retained through `Error::source()` where available.
Third-party errors without a stable code still retain their explanation and Rust source.

Codes are explicit constants, independent of enum ordinals, display text and debug output.
The app matches on them, so changing what a code means is a breaking change (see
[AGENTS.md](AGENTS.md)). New codes and context fields can be added;
`Code` is non-exhaustive, and consumers must provide a fallback. Stages describe implementation
progress and may become more precise; branch on codes and relevant typed context instead.

Locations are zero-based and refer to the current invocation, not persistent topology names.
`face_index` is within `shell_index` when supplied; otherwise it is in the flattened face
traversal. Face-pair errors identify `operand`, `face_index`, `related_operand` and
`related_index`. Generated topology errors describe the failed construction stage; they do
not invent an input face when correspondence is unavailable. STEP entity IDs serialize as
decimal **strings** to preserve all 64 bits in JavaScript. Parameter values serialize as text
so that `NaN` and infinities survive reporting. Raw pointer-based topology IDs are not used
as serialized entity references.

Geometry reports `TRUCK_GEOMETRY_NON_FINITE_KNOT_ARITHMETIC` when knot domains,
span reciprocals, first/second derivative coefficient bounds, or calculated basis
coefficients are non-finite. Use a representable parameter chart; `KnotVec::try_normalize` can normalize tiny finite domains before
spline construction. `TRUCK_GEOMETRY_COLLAPSED_KNOT_SPAN` reports normalization
that would merge distinct knots; failed normalization leaves its input unchanged.
`TRUCK_GEOMETRY_ZERO_RANGE` remains the zero-range condition.
The fallible basis API rejects non-finite parameters and computed basis coefficients.
The infallible basis evaluator preserves IEEE arithmetic results, including NaN or infinity
from non-finite parameters or overflowing extrapolation; it still panics on zero-range or
insufficient-knot structural errors. It does not convert arithmetic overflow into a new
exception inside generic infallible curve/surface evaluation. Call the fallible basis API
when arithmetic diagnostics are required, and validate computed geometry at solver or
operation boundaries. Curve and surface `least_square` report the zero-range and arithmetic
conditions too, and `TRUCK_GEOMETRY_GAUSSIAN_ELIMINATION_FAILURE` when no finite fit is
found. Constructor derivative bounds use degree-wide supports
and define a conservative supported-domain policy; a failed bound is not proof that
an exact derivative is unrepresentable. Cuts, insertion, unchecked construction and
parameter transforms do not revalidate these constructor bounds. This does not provide
universal panic-free spline evaluation or finite arbitrary-order derivatives and
computations with extreme control point values.

## APIs

| Area | Diagnostic API |
| --- | --- |
| Shell partitions | `try_split_shell`, `try_split_shell_by_plane`, `try_trim_shell` |
| Booleans | `try_and`, `try_or`, `try_subtract`, `try_subtract_with_effect`, `try_solid_components` |
| Modeling blends | `try_fillet_solid_edges`, `try_fillet_solid_edges_with_history`, `try_fillet_solid_edges_with_sources`, `try_fillet_solid_edges_with_radii`, `try_fillet_solid_along_wire`, `try_chamfer_solid_edge`, `try_chamfer_solid_edges`, `try_chamfer_solid_edges_with_distances`, `try_chamfer_solid_edges_with_history`, `try_chamfer_solid_along_wire`, `try_chamfer_solid_along_wire_chord`, `try_chamfer_solid_along_wire_angle` |
| Shell blends | `try_fillet_edges`, `try_fillet_shell_along_wire`, `try_fillet_shell_edges`, `try_chamfer_shell_along_wire`, `try_chamfer_shell_edges` |
| Local operations | `try_move_faces`, `try_offset_faces`, `try_replace_surfaces`, `try_delete_face`, `try_draft`, `try_shell`, `try_thicken`, `try_thicken_between`, `try_intersect_surfaces` |
| Meshing | `triangulation_with_diagnostics`, `robust_triangulation_with_diagnostics`, `try_triangulation` |
| STEP | `Table::from_step_with_diagnostics`, `record_diagnostics`, `to_compressed_shell_with_diagnostics`, `to_compressed_solid_with_diagnostics` |

Meshing and STEP use `Report<T> { value, diagnostics }`. `is_complete()` means no omissions
were reported, not that geometry is globally valid or a mesh is watertight.
`into_complete()` returns the value only when there are no omissions; otherwise it returns
all diagnostics. `try_triangulation` is a convenience that rejects incomplete tessellation
with the first failed face. Use the report API to inspect all omitted faces.

An intersection curve can lack a point where its two surfaces have none in common. When a mesh
needs such a point, the edge gets no polyline and the faces beside it no mesh. They are
reported as `TRUCK_PROJECTION_FAILED` at `sample_boundary`, and every other omitted face as
`TRUCK_TESSELLATION_FAILED` at `tessellate`. Partitions, Booleans and `try_solid_components`
return the same errors when they mesh their input, with the shell and face index, and with the
operand where there are two. Only points that are sampled at the given tolerance are checked. A
cut that meets a gap between the samples fails at `intersect_faces`, `divide_faces` or
`fit_curves`. A gap that nothing meets stays in the result.

A face that is extruded, revolved or blended from such a curve has no points across the gap
either. If its boundary can be sampled but its inside needs one, it is omitted as
`TRUCK_TESSELLATION_FAILED` at `tessellate`, without naming the gap. `try_sweep_along_wire` returns
`TRUCK_INTERSECTION_FAILED` at `refine_profile` where the profile lacks a point at a curved corner,
or at `sew_corner_seams`, which has other causes too, if only the seam there needs it.
`builder::sweep_along_wire` and `builder::sweep_along_wire_fixed` return
`TRUCK_MODELING_UNRESOLVED_CURVE` for a gap in the path or the profile that they sample.

Shells are meshed at tolerances of 1e-6 and more. Below that, partitions, Booleans,
`try_solid_components` and the curved corners of `try_sweep_along_wire` return
`TRUCK_INVALID_PARAMETER` at `tessellate`, with `tol` as the parameter. Operations on empty solids
alone and subtractions with an exact solution need no mesh, so they take any positive tolerance. If
only one of two solids is empty, the other is still meshed. A tolerance that is not finite and
positive is always `TRUCK_INVALID_TOLERANCE`.

Curves and surfaces answer `is_resolved`, `try_subs`, `try_ders` and `try_parameter_division`.
`subs`, the derivatives, `normal` and `parameter_division` panic in a gap. `is_resolved` says
nothing about regularity, such as at a pole.

Keep STEP parsing diagnostics and conversion diagnostics: an unreadable record anywhere in
the table and an omitted face in a selected shell are different observations. Unsupported
entity counts remain available through `Table::unsupported()`. `Table::errors`,
`Converted<T>` and `Skipped` carry the same observations without codes; `Skipped::code()` and
`into_diagnostic()` expose coded reasons without matching text.

An `INTERSECTION_CURVE` whose 3D curve misses its surfaces is replaced by their intersection
without a diagnostic. If there is none along the curve, or it misses the vertices, the edge is
skipped as `TRUCK_STEP_CONVERSION_FAILED`. So is a face or an edge if its placement, line or sweep
has a zero direction, or if the reference direction of the placement is parallel to its axis.
`Table::step_assy` does not check where components are placed: `Matrix4::try_from(edge.matrix())`
returns an error for a degenerate placement.

An empty intersection is success. A disjoint or contact-only subtraction can succeed with
`removed_material: false`. An empty surface-intersection list is also success. Calculation
failure is a separate error. No diagnostic API silently changes tolerance, retries an
operation, repairs geometry, or replaces a failed result with the input.

## JavaScript / WebAssembly

The `try_*` bindings return the usual value on success and throw a native JavaScript `Error`
with the diagnostic fields on failure.

```js
try {
  const result = Truck.try_subtract(target, cutter, tolerance);
  useSolid(result);
} catch (error) {
  switch (error.code) {
    case "TRUCK_INVALID_TOLERANCE":
      showParameterError(error.context.parameter, error.context.value);
      break;
    default:
      showOperationError(error.code, error.message);
  }
}

const table = Truck.Table.try_from_step(stepText);
const recordIssues = table.diagnostics();
const imported = table.get_shape_with_diagnostics(table.shell_indices()[0]);
if (!imported.is_complete()) showImportIssues(imported.diagnostics());
```

Available diagnostic bindings include booleans; `try_line`, `try_circle_arc`, `try_bezier`,
validated transforms and sweeps; `attach_plane_with_diagnostics`; shape `try_from_json`,
`try_into_solid`, `try_to_polygon`, `to_polygon_with_diagnostics`; OBJ/STL `try_*` codecs;
and STEP parsing/conversion reports. `MeshReport.mesh()` and `StepShapeReport.shape()` expose
the partial or complete value. The report's `diagnostics()` method returns plain objects.

Run the Node integration tests against generated Node bindings:

```sh
RUSTFLAGS='--cfg=getrandom_backend="wasm_js"' cargo build -p truck-js --target wasm32-unknown-unknown
wasm-bindgen target/wasm32-unknown-unknown/debug/truck_js.wasm --target nodejs --out-dir /tmp/truck-wasm-pkg
TRUCK_WASM_PKG=/tmp/truck-wasm-pkg/truck_js.js node --test truck-js/tests/diagnostics.test.mjs
```

`local::try_thicken_between(shell, lower, upper)` takes finite signed distances with
`lower < upper`. All faces must share a planar, cylindrical, conical, spherical or
ring-toroidal support and normal orientation. Cone and torus boundaries must be exact
isoparametric lines or round circles. General splines, other curved trim curves and joins
between different supports return `TRUCK_UNSUPPORTED_GEOMETRY`. A collapsed radius,
a conical generator crossing its axis, a cone patch touching its apex, or a torus reaching
its axis (horn/spindle) returns `TRUCK_NO_OFFSET` at `offset_surface`, with the input face
index and cause `TRUCK_MODELING_OFFSET_RADIUS_NOT_POSITIVE`. Torus rejection is conservative
on the whole support, including when a trimmed outer patch avoids the axis. These are
analytic fold tests, not a general curvature bound for splines.

Shelling retains exact sphere/sphere and isoparametric torus/torus seams and tangent
sphere/cylinder equators. Other concave curved joins still return `TRUCK_CONCAVE_EDGE`;
topology-changing trim reconstruction is unsupported. An inside fillet whose radius
collapses is rejected with the same `TRUCK_NO_OFFSET` cause instead of being dropped.

## Scope and interpretation

These diagnostics preserve observed failures. They do not add an exact geometric validity
checker or expand the supported geometry of an operation. Some numerical helpers still
return only `Option`; their callers report a construction/projection/division failure and
its stage rather than claiming an unproven mathematical cause. For example, failure to lift
an intersection is not reported as proof that surfaces do not meet. Only diagnostics with
an identified source include a `cause`.

Every public solid fillet and chamfer compares its new faces with the faces of the solid that
share no vertex with them, including those of other shells. A new face that cuts into one, or
that cannot be told apart from it, returns `TRUCK_OUTSIDE_NEIGHBOUR` at `validate_clearance`. So
does a blend that takes away all the material around a cavity, or that fills the space around
an island inside one. The check compares meshes at the requested tolerance. A face that has no
mesh is replaced by its whole surface. If the new face comes within a few tolerances of that,
the result is `TRUCK_PROJECTION_FAILED` at `sample_boundary` where a boundary could not be
sampled, and `TRUCK_TESSELLATION_FAILED` at `validate_clearance` otherwise. Faces that share a
vertex with the new one are not covered. `try_fillet_shell_along_wire`,
`try_fillet_shell_edges`, `try_chamfer_shell_along_wire` and `try_chamfer_shell_edges` make the
same comparison within their shell. `try_fillet_edges` does not, and only accepts closed convex
planar shells.

`try_fillet_shell_edges` and `try_chamfer_shell_edges` refuse a corner at one of these stages:

| Stage | Meaning |
| --- | --- |
| `validate_corner` | The edges at a vertex do not form a corner of three, run on smoothly, or are two that bend opposite ways. A chamfer also stops here if the face that fills the corner folds or leaves its boundary. |
| `select_corner` | No edge comes first: two bevels reach equally far, or the radii leave no order of the rounds. |
| `trim_corner` | A contact misses the edge or the other contact that should end it. |

A blend that trims a planar or curved face past one of its holes returns
`TRUCK_OUTSIDE_NEIGHBOUR` at `validate_trims`. On curved faces this needs an outer loop that
closes in the parameters of the surface, unlike the rims of an unsplit cylinder.

Every fillet and chamfer of a solid, and of a wire or edges of a shell, first checks the faces
with several boundaries. If these disagree about the side of the face, for example because a hole
runs the same way round as the outer loop, it returns `TRUCK_INVALID_INPUT_TOPOLOGY` at
`validate_trims` with the index of the face. In a solid this covers every shell, including
cavities that the blend does not touch, and the error has the index of the shell. Errors in the
selection come first. Meshes of shells and of compressed shells leave such a face out. Two rims of
a cylinder, cone or sphere with the face beyond them also disagree, as nothing closes it there. On
a torus they bound the rest of the surface, which is accepted. A face with a boundary that cannot
be followed on its surface is not refused.

A chamfer that trims a planar face returns `TRUCK_PROJECTION_FAILED` at `sample_boundary` when
an intersection curve in the boundary has no point at some parameter. So does
`try_fillet_solid_edges_with_radii` when such a curve bounds a round of a selection with a
crease, because it cannot tell whether the ends of that round cross. Ends that do cross return
`TRUCK_OUTSIDE_NEIGHBOUR` at `separate_ends`. Fillets along a wire return the same
`sample_boundary` error, with the index of the face, when a contact runs off a planar support
onto a face with such a boundary, and when they need that boundary to tell the two sides of the
seam of a closed spline support apart.

Every fillet and chamfer of a solid first samples the selected edges that are intersection curves,
and those that end on them, because it has to cut them. One without a point at a sampled
parameter returns `TRUCK_PROJECTION_FAILED` at `sample_boundary` with the index of the selection
or of a face beside it. Errors in the selection and the sizes come first. A gap between the
samples for the given tolerance is not found.

`try_fillet_solid_edges_with_history` and `try_chamfer_solid_edges_with_history` map each round
or bevel to its selected edge. Faces that only fill a corner have no entry.
`try_fillet_solid_edges_with_sources` returns the map as `FilletSources::edges`, with
`consumed_supports` set when rounds that meet exactly cut away the faces between them. These
maps describe the result only on success. `try_fillet_solid_edges_with_radii` and the wire APIs
do not return one, and `BlendResult` has no such field.

Draft, shell, and moving, offsetting, replacing or deleting faces sample the boundaries of the
faces they rebuild. An intersection curve without a point at a sampled parameter returns
`TRUCK_PROJECTION_FAILED`, at `sample_boundary` with the index of the face, or at
`parameterize_boundary` when the extent of a surface depends on that boundary. An edit that
shrinks an edge to a point returns an error at `trim_edges`, also where a body without that edge
exists.

`builder::try_attach_plane` returns `TRUCK_MODELING_UNRESOLVED_CURVE` when a curve has no point at
its middle parameter; gaps elsewhere are not found. `builder::try_wire_homotopy` returns
`TRUCK_MODELING_NO_NURBS_FORM` for an intersection curve or a curve on a surface.
`truck_hlr::project` has its own `ProjectionError`, without a code. It returns a complete view or
none, and only checks the parameters that it samples at the given tolerance.

Low-level optional queries, explicitly panicking constructors and the `Option` forms of
operations have their own documented contracts. Application callbacks and custom curve/surface implementations
must still satisfy their documented contracts; diagnostic APIs do not catch arbitrary panics.

## Operation code catalog

| Code | Observed condition |
| --- | --- |
| `TRUCK_INVALID_TOLERANCE` | The tolerance must be finite and positive. |
| `TRUCK_INVALID_PARAMETER` | The parameter is invalid. |
| `TRUCK_SELECTION_UNKNOWN_EDGE` | The selected edge does not belong to the input. |
| `TRUCK_SELECTION_UNKNOWN_FACE` | The selected face does not belong to the input. |
| `TRUCK_SELECTION_EMPTY` | This operation requires a nonempty selection. |
| `TRUCK_SELECTION_DUPLICATE` | The selection contains duplicate entities. |
| `TRUCK_SELECTION_MULTIPLE_SHELLS` | The selected edges must belong to one shell. |
| `TRUCK_INVALID_INPUT_TOPOLOGY` | The input topology is invalid. |
| `TRUCK_INVALID_OUTPUT_TOPOLOGY` | The constructed topology is invalid. |
| `TRUCK_TESSELLATION_FAILED` | A face could not be tessellated. |
| `TRUCK_DEGENERATE_MESH` | The tessellation has zero or nonfinite signed volume. |
| `TRUCK_SHELLS_INTERSECT` | The sampled shell boundaries intersect or touch. |
| `TRUCK_INCONSISTENT_SHELL_NESTING` | The sampled shell containment is inconsistent. |
| `TRUCK_INCONSISTENT_SHELL_ORIENTATION` | Shell orientation does not alternate with nesting. |
| `TRUCK_CLASSIFICATION_FAILED` | The sampled geometry could not be classified. |
| `TRUCK_UNBOUNDED_RESULT` | The requested result has no supported bounded representation. |
| `TRUCK_INTERSECTION_FAILED` | Intersection construction failed. |
| `TRUCK_FACE_DIVISION_FAILED` | A face could not be divided along its intersection loops. |
| `TRUCK_CURVE_FITTING_FAILED` | An intersection curve could not be fitted. |
| `TRUCK_PROJECTION_FAILED` | A point could not be projected onto the required geometry. |
| `TRUCK_DEGENERATE_CURVE` | The constructed curve has too few distinct points. |
| `TRUCK_FILLET_NON_PLANAR_FACE` | This fillet operation requires planar faces. |
| `TRUCK_UNSUPPORTED_GEOMETRY` | The geometry is outside the supported scope of this operation. |
| `TRUCK_UNSUPPORTED_TOPOLOGY` | The topology is outside the supported scope of this operation. |
| `TRUCK_BLEND_CONSTRUCTION_FAILED` | Blend construction failed; the numerical or geometric constraint could not be resolved. |
| `TRUCK_NO_INTERSECTION` | No usable intersection was found in the sampled domains. |
| `TRUCK_OUTSIDE_NEIGHBOUR` | The moved boundary leaves its neighbouring face. |
| `TRUCK_NO_OFFSET` | The requested surface offset cannot be constructed. |
| `TRUCK_CONCAVE_EDGE` | This operation does not support crossing a concave edge. |
| `TRUCK_STEP_SYNTAX` | The STEP exchange structure could not be parsed. |
| `TRUCK_STEP_NO_DATA` | The STEP file has no DATA section. |
| `TRUCK_STEP_UNSUPPORTED_ENTITY` | The STEP entity type is not implemented. |
| `TRUCK_STEP_UNREADABLE_ENTITY` | The STEP entity could not be deserialized. |
| `TRUCK_STEP_MISSING_REFERENCE` | A referenced STEP entity could not be resolved. |
| `TRUCK_STEP_SKIPPED_DEPENDENCY` | A required STEP entity was skipped. |
| `TRUCK_STEP_CONVERSION_FAILED` | STEP geometry conversion failed. |
| `TRUCK_INCOMPLETE_RESULT` | The operation omitted geometry; inspect the reported diagnostics. |
| `TRUCK_INVALID_JSON` | The shape JSON could not be read. |
| `TRUCK_MESH_IO` | Mesh input or output failed. |

Crate-specific causes use the `TRUCK_TOPOLOGY_`, `TRUCK_GEOMETRY_`, `TRUCK_MODELING_`,
`TRUCK_DRAFTING_` and `TRUCK_MESH_` namespaces. Transparent wrappers preserve the underlying
code. Their `code()` methods are the authoritative mappings.

Explicit chamfer corner preferences are passed as the third argument of
`try_chamfer_solid_edges_with_distances`; pass `&[]` for the existing policy.
`ChamferCornerPreference { vertex, edge }` names original topology, with one
selected incident cap edge per tied vertex. The bounded fully selected convex
one-cylinder family requires orthogonal planar trihedra and equal cap setbacks
`d = 2h`, where `h` is the equal axis setback. Opposite cap choices are independent.
Selection and preference order do not choose the pivot. Missing preferences retain
rejection. Uniform and wire APIs retain their existing behavior.

Invalid, duplicate (including identical), stale, unselected, nonincident, axis,
non-tied or unused preferences return `InvalidParameter` at
`validate_corner_preference`, `corner_preference_network`,
`nonplanar_corner_preference`, `select_corner_preference` or
`unused_corner_preference`. Preference-bearing calls
never retry through a route that ignores the preference. Geometry/extent failures
from the simultaneous construction retain their diagnostic and leave input unchanged.

`replay_occt_blend captured-prefix [preference-file]` optionally takes an explicit
JSON record containing `input_step` (the exact STEP input text), `input_json` (the
exact captured input JSON text), and `preferences`. Each preference contains a `vertex`
coordinate triple and an `edge` descriptor with `points`, using the existing
geometric selection matcher. Both descriptors must resolve uniquely. The input
identity must match; there is no implicit annotation lookup. Reports mark annotated
calls with `explicit_corner_preferences`; compare these separately from unannotated
baseline runs.

Shell splitting reports `TRUCK_CUTTER_DOES_NOT_SEPARATE` when a trimmed cutter
leaves undecided target regions, makes only a slit/contact, or fails to close both
sides of a closed target. Extend the cutter across the entire target. Coincident
split regions return `TRUCK_UNSUPPORTED_GEOMETRY`. Split normals point from the
negative side to the positive side. Trim returns inside/outside portions without
caps, using the closed cutter's nesting and orientation; an empty side is success.
Coincident trim regions belong to the inside result once, independent of target
orientation. Uncut disconnected components are rejected by Split rather than
classified against an extension of a finite cutter.

`builder::try_fill` reports `TRUCK_MODELING_INVALID_FILL` for unsupported side
counts (only three or four), invalid tolerances, inconsistent/collapsed boundary
geometry, curves without an exact NURBS form, non-positive rational weights, or
a singular interior detected by sampling. Topological wire errors keep their
topology codes. Fill preserves G0 boundaries; it does not certify injectivity or
repair self-intersecting input.
