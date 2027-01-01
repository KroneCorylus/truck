# Changelog

Every change to this fork, newest first. A line starting with `Breaking:` changes a public
API and says how to migrate. The fork starts from upstream `ricosjp/truck` at `efe39930`
(2026-08-31); earlier history is in git.

## Unreleased

- `try_chamfer_shell_along_wire` chamfers wires whose contacts reach two seams on
  different sides in the other order than the wire reaches their vertices. The bevel
  between them lies on the face before it on one side and on the face after it on the
  other. Such wires were refused in `find_contact`, as in `chamfer/*/E9`. A curve that
  ends in a knot span of rounding size now continues past that end with the shape before
  the span. The rounding bent the contacts there, and `chamfer/dist_dist/E6` was refused
  in `validate_contact`.
- Booleans and `PolygonMesh::inside` work on small bodies. Triangles whose sides are about
  1e-3 or shorter were ignored where a ray crosses a mesh and where two meshes meet.
  Subtracting a cube of 0.0004 from inside a block of 0.001 succeeded and removed nothing,
  and a union counted both. Larger bodies with fine meshes were sometimes refused with
  `InvalidOutputTopology`. `signed_crossing_faces` now also counts a ray through an edge or
  a corner of a closed mesh once, and one that runs within a face of it not at all.
- Booleans, `try_solid_components`, shell partitions and `try_sweep_along_wire` no longer panic
  at a tolerance between 0 and 1e-6. Where they need a mesh, which takes at least 1e-6, they
  return `Code::InvalidParameter` with the parameter `tol`.
- Chamfer spline rims whose ends earlier bevels cut off at more sizes and angles. The
  contacts continued past the ends by a fixed multiple of the distance. That was too
  short where a bevel leaves the body far from the end of its rim, and so long in other
  cases that the extended face folded. They now continue until both have left their
  faces, and further only if an edge between two end faces needs it. Changing the size of
  `chamfer/dist_angle_sequence/C1/007` or `C1/008` slightly used to fail in
  `construct_blend`, `find_contact` or `trim_faces`. An angle that the other face cannot
  reach is still refused, in `find_contact`. The chamfer no longer fails where such an
  end crosses an edge exactly at a midpoint of the search for it, or where the end edge
  is at the tolerance from the end face.
- Keep the radius of `try_line_arc_line` between nearly parallel lines. It was off by
  more than the tolerance for lines a few millionths of a radian from parallel.
- Add `try_chamfer_shell_edges` and `try_fillet_shell_edges` for edges of a shell
  that meet at corners, each with its own size. Two bevels meet in a miter, and
  three are joined by a face with four sides or a triangle, as on planar solids.
  Two rounds meet in a crease, and with three a ball rolls round the end of the
  first round. One of three edges may bend the other way. Bevels that reach equally
  far, where either could keep its width, are refused as `UnsupportedGeometry` at
  `select_corner`, and so are rounds of which none comes first. The functions along
  a wire still refuse such turns at `validate_wire`.
- `try_fillet_shell_along_wire` returns a diagnostic instead of panicking when a
  contact misses an intersection curve at the end of the wire.
- Repair STEP shells and solids whose faces touch without crossing. The imported
  curve then places the edge and its vertices, if it lies on both faces within the
  tolerance. A curve that ends short of its vertex is continued within the edge
  budget. Such edges were refused as `Ambiguous`, or a shell vertex was left beside
  the contact. This imports `chamfer/*/{E6,E9}` and `blend/simple/{R5,R6}`. A vertex
  too far from the curve of its edge is now `ExceedsBudget` with the distance
  instead of `Ambiguous`.
- Import and repair small faces and edges of STEP files far from the origin. Rounding
  there kept the searches for nearest points from settling, or led them to another
  point. Such searches, and the one for the point where faces meet, now run with the
  point at the origin, also on revolved surfaces. At 2.3 m from it, the repair refused
  28 captures that import near it, such as `chamfer/*_sequence/C1` and `chamfer/*/E9`,
  and more of them farther away. From 2.3 m on, strict import skipped edges on small
  surfaces of revolution, and at 23 m also other small edges. It ended a few edges of
  loose captures up to 0.3 from their vertices. At 2.3 km the repair left a vertex in
  place that missed its faces by more than the limit, because the distance was
  rounded. An edge without a nearest point on its imported curve is now `Ambiguous`
  instead of `ExceedsBudget` with an infinite displacement.
- Refuse to blend a solid or shell with a hole on the wrong side of its boundary,
  such as one that runs the same way round as the outer loop. Fillets and
  chamfers of solids and along wires of shells return `InvalidInputTopology` at
  `validate_trims`. They used to keep the hole, and a mesh then covered it.
  Meshes of shells and compressed shells now leave such a face out.
  `tessellation::boundaries_agree` is the check. It also refuses a face that lies
  beyond the two rims of a cylinder, cone or sphere instead of between them. On a
  torus that is the rest of the surface, and stays valid. Meshes also leave out a
  cylinder with only one rim, which they continued to the end of its surface, and a
  face with more than two rims, which they all ignored.
- Mesh holes of cylinders, cones, tori and other periodic surfaces wherever they
  lie. A hole across the seam, or beyond it as seen from the middle of the face,
  was covered in part or as a whole. So was a hole in a band of a torus through
  both seams. If holes leave no straight way through from rim to rim, such as
  staggered rows that overlap, the surface is now cut along a bent line between
  them. The mesh used to cover some of them.
- Close the mesh along the seam of a periodic face. Its two sides could get
  different samples, for example on a torus with one hole. The seam could also run
  through the corner of a hole close to it.
- Chamfer edges that end on a holed face with the seam of its surface in it. They
  were refused with `OutsideNeighbour` at `validate_trims`.
- Chamfer a wire of a shell that ends at a re-entrant corner, where a contact
  passes the corner without meeting the edge that leaves the wire. The face at the
  end continues past the corner. These were refused at `trim_faces`.
- Breaking: STEP import reads `INTERSECTION_CURVE`. `r#in::CurveAny` has the new
  variant `IntersectionCurve`; add an arm to exhaustive matches. `r#in::Table` has
  the new public field `intersection_curve`; add it to struct literals, or end them
  with `..Default::default()`. Such edges used to be skipped with the faces beside
  them. Their 3D curve is kept if it lies on both surfaces within the edge
  tolerance, and is otherwise replaced by the intersection of the surfaces. The
  edge is skipped if they do not cross along it or miss its vertices.
- Write the second surface of an `IntersectionCurve` to STEP at its own id. It took
  the ids of the first. The 3D curve in such a file is still only a guide, so pass
  shapes from Booleans and blends through `out::prepare_for_step` before writing.
- Report STEP curves and surfaces that contain themselves. They overflowed the
  stack. A skipped edge or face names the unsupported record inside it.
- Converting a STEP assembly placement to `Matrix3` or `Matrix4` returns an error
  if it is degenerate or not finite. It could panic, or give a singular matrix.
- Read STEP directions of any length, because only their ratios have a meaning. An
  axis that was not a unit vector moved or stretched planes, cones, spheres, tori,
  swept and trimmed curves and the components of an assembly. `Vector2` and
  `Vector3` from a `r#in::Direction` are now unit vectors; `direction_ratios` has
  the numbers of the file. A placement along x without a reference direction gets
  the default of ISO 10303-42.
- Skip STEP faces and edges whose placement has a zero direction or a reference
  direction parallel to its axis, or whose line or sweep has no direction. They were
  read with broken geometry. `Axis2Placement2d::frame` and `Axis2Placement3d::frame`
  return the error; `Matrix3::from` and `Matrix4::from` give a matrix that is not
  finite.
- The example `shape-to-step` prepares shapes, within `--tolerance`. The example
  `step-to-mesh` exits with 1, and writes no mesh, if a part of the shape is
  skipped, cannot be placed or has no mesh, or if its file cannot be written. It
  wrote what was left, or panicked. Small shapes no longer lose their faces.
- Mesh planar faces faster. A mesh searched the nominal domain of the plane for
  every sample outside it. Plates with 100 and 400 round holes take about 10%
  less time.
- Measure the chamfers of the audit against the requested distances and angles. The
  comparison with OCCT has one limit for every size, and passed a chamfer of 0.008 by
  0.006 that was 10% too wide. `check_chamfer_sizes.py` is a separate report, and the
  results of the comparison stay as they were.
- Breaking: the closure of `algo::surface::presearch_rulings` returns
  `Option<[P; 2]>`. Wrap the two ends in `Some`, or return `None` to leave a
  ruling out.
- Mesh, search, cut, sweep and blend faces that are extruded, revolved or blended
  from an intersection curve without a point at some parameter. Where the point is
  needed, operations return a diagnostic and a mesh leaves the face out. These
  could panic. `builder::sweep_along_wire` and `sweep_along_wire_fixed` return
  `Error::UnresolvedCurve`, `sew_shell` returns `None`, and searches find nothing
  when they step onto such a point.
- Add `is_resolved` and `try_ders` to `ParametricCurve` and `ParametricSurface`,
  `try_subs` to `ParametricSurface`, `ParameterDivision2D::try_parameter_division`
  and `algo::surface::try_parameter_division`. They tell where a shape made of an
  intersection curve has no point; `subs`, `ders` and `parameter_division` still
  panic there. All have default implementations, for which every point exists. A
  curve or surface type that wraps another one has to forward `is_resolved` and
  `try_parameter_division`. Forward `try_subs` and `try_ders` as well, because an
  intersection curve is otherwise solved twice. The derive macros do.
- `RbfSurface`, its contact curves and `ContactCircle::try_from_contacts` return
  `None` from these methods where the guide or a support has no such point. They
  used to panic, and so did a search that stepped onto one.
- `algo::surface::presearch` returns the start of the range, where it returned
  `(0, 0)`, if it finds no point in it. A search over a range without points could
  return that place outside the range.
- Searches on a `RevolutedCurve` read `SPHint2D::Range` as a range of `u` and a
  range of `v`, like other surfaces. They took it for two corner points.
- Fix `derive(ParametricSurface3D)` for tuple structs, which did not compile. The
  wrapped type now has to implement `ParametricSurface3D`, also in an enum.
- Breaking: `truck_hlr::project` returns `Result<ProjectedView, ProjectionError>`;
  add `?` or `unwrap`. It refuses an edge without a point at some parameter, a
  face without a mesh, and a plane, direction or tolerance that defines no
  projection. Most of these used to panic. Edges behind a face without a mesh
  used to be drawn as visible. The view direction can now have any length.
- Breaking: `builder::try_wire_homotopy` returns `Error::NoNurbsForm` for an
  intersection curve or a curve on a surface, such as an edge that a Boolean
  made. It used to panic. The surface type now has to implement
  `TryFrom<HomotopySurface<C, C>, Error = errors::Error>` where
  `HomotopySurface<C, C>: ToSameGeometry<S>` was enough. `truck_modeling::Surface`
  does, so only other surface types need an implementation. `builder::homotopy`
  keeps its signature and still panics for such curves.
- `builder::try_attach_plane` returns the new `Error::UnresolvedCurve`, with the
  code `TRUCK_MODELING_UNRESOLVED_CURVE`, when a curve has no point at its middle
  parameter. It used to panic.
- Draft, shell, and moving, offsetting, replacing or deleting faces return
  `ProjectionFailed` at `sample_boundary` or `parameterize_boundary` when they
  need such a point. They used to panic.
- Move, offset and replace faces past the end of an intersection curve between
  two faces that stay, by intersecting those faces again. Offsetting the side of a
  block outwards beside a groove used to be refused. An edit that shrinks an edge
  to a point now returns an error at `trim_edges`. It could panic.
- Build the `a6_matched`, `g4_a5_matched` and `nov3_matched` benchmarks again.
  Their scripts copied parts of `replay_occt_blend.rs` that only compile there.
  `truck-benchmarks/scripts/replay_helpers.py` prints the copy for
  `NOV3_CAPTURE_HELPERS`.
- Project a cut point onto its curve and surface in a loop instead of up to 100
  nested calls. Booleans and sweeps in unoptimized builds could overflow a stack
  of 2 MB, for example a round profile swept around a corner between a line and
  an arc. Results are the same.
- Return `ProjectionFailed` at `sample_boundary`, with the shell and the face,
  from Booleans, `try_solid_components`, splits and trims when their mesh needs
  an edge on an intersection curve without a point at some parameter. They used
  to panic. A cut that meets such a point between the samples fails at
  `intersect_faces` or `divide_faces`. `try_sweep_along_wire` returns
  `IntersectionFailed` at `refine_profile` for such a profile at a curved
  corner.
- `triangulation` gives such an edge an empty polyline and the faces beside it no
  mesh, instead of panicking. `to_polygon` leaves those faces out without an
  error, so check for missing faces or use `try_triangulation`.
- Add `ParameterDivision1D::try_parameter_division`, which returns `None` where a
  curve has no point, and `MeshingDiagnostics::is_unsampled`. Both have default
  implementations. `search_intersection_parameter` returns `None` there too.
- Add `try_fillet_shell_along_wire` and `try_chamfer_shell_along_wire` for shells
  that may be open. The wire may be closed or end on the free boundary, which
  then continues across the blend. `ChamferSize` gives two chords, two lengths
  along the tangent planes, or a length and an angle. Both check clearance,
  trimmed holes and the boundary of the result. An edge of another shell gives
  `UnknownEdge`. Chamfers follow seams that leave the wire at an angle: two
  bevels meet in the section where a contact crosses the seam, also past short
  edges. At an end inside the shell a chamfer continues behind an edge that it
  consumes, also where the other end is on the free boundary.
- Breaking: remove the generic `fillet_along_wire`, `try_fillet_along_wire`,
  `chamfer_along_wire` and `try_chamfer_along_wire`. They returned blends that
  cut into a hole or another face, and could panic beside an edge without a point
  at some parameter. For shells of `truck_modeling` types call
  `try_fillet_shell_along_wire`, or `try_chamfer_shell_along_wire` with
  `ChamferSize::Projected` for the same distances. `ChamferSize::Chords` measures
  differently on curved faces. Solids have `try_fillet_solid_along_wire` and
  `try_chamfer_solid_along_wire`. All refuse such blends with a `Diagnostic`.
  There is no replacement for other curve and surface types.
- Build distance-angle chamfers on concave edges. They used to return
  `BlendConstructionFailed` at `find_contact`, also on solids.
- Add `Table::to_repaired_shells`, which imports the shells of a surface model
  as `to_repaired_solid` imports a solid. It moves vertices that their faces do
  not determine to the nearest common point, and projects free edges onto their
  face, within the same budget.
- Add `prepare_shell_for_step`, which is `prepare_for_step` for one shell.
- Fillet a rim past convex corners tighter than the fillet radius, between a plane
  and perpendicular planar walls. The rounds of both walls meet in a crease, and
  the corner keeps a wedge of a torus. These rims used to return
  `BlendConstructionFailed`. Concave cylindrical corners of the same rim are
  built exactly too. This builds `blend/simple/X1`.
- Fillet along a wire whose vertices lie on seams between faces of one plane,
  cylinder, cone, sphere or torus, when the ball crosses the seams at different
  places. Every original face stays, trimmed at its seams. This builds
  `blend/complex/G9`. Both captures still fail the comparison with OCCT. There
  sampled points of Truck's round are within 1.8e-5 of the rolling ball for G9,
  and its volume agrees with a separate integral for X1.
- Fillet edges that meet at corners between curved supports, such as an ellipsoid,
  a cone or a spline wall. Two selected edges beside an unselected one meet in a
  crease. Where all three edges are selected, the ball rolls around the round of
  the opposite sense, or stands still and leaves a part of a sphere. Rounds on
  some of the edges at a corner between more than three planes meet in creases
  too, for example two neighboring ridges of a pyramid, which used to return
  `UnsupportedTopology`.
- Fillet along edges whose contacts leave a support at the end of the chain: past
  the apex of a cone, past the end of a seam that leads to the round, or beside
  the seam of a closed wall. Together with the corners above this builds
  `blend/simple/{H3,H5,H9,I4,I8}`, `blend/tolblend_simple/{D3,D5}`,
  `bugs/modalg_5/bug25657_1` and `bugs/modalg_7/bug30940_{2,4,5,6}`. The
  comparison with OCCT still fails for H9, I4, D3 and D5.
- Search a `NurbsSurface` without a hint from the other end of its domain when
  the search leaves the domain beside a seam. It used to return parameters
  outside the domain, or nothing, for points on the surface.
- Reject solid fillets that cut into a face they share no vertex with, such as
  the wall of a pocket or a cavity, as chamfers already do. Reject fillets and
  chamfers that take away all the material around a cavity, or that fill the
  space around an island inside one. They used to return a boundary outside the
  body, or inside its material. Every public solid blend now returns
  `OutsideNeighbour` at `validate_clearance`.
- Reject solid fillets and chamfers that trim a curved wall past a hole in it,
  with `OutsideNeighbour` at `validate_trims` as on planar walls. They used to
  leave the hole outside the body.
- Compare a new blend face with the whole surface of a face whose boundary
  cannot be sampled, and return `ProjectionFailed` at `sample_boundary` only if
  they come within a few tolerances. Chamfers used to return `OutsideNeighbour` at `validate_clearance`,
  also when they were clear of that face. A face that cannot be tessellated
  gives `TessellationFailed` at `validate_clearance`.
- Return `BlendConstructionFailed` from builds with debug assertions when a
  rolling ball has the radius of the cylinder it touches, as in a fillet that
  fills the bottom of a blind hole or domes a boss. They panicked in
  `RbfSurface::search_contact_cross_point`, also for slightly smaller balls that
  release builds fillet correctly. Release builds return the same solids as
  before.
- `IntersectionCurve::ders` no longer panics in builds with debug assertions
  where the derivatives grow without bound, as they do where a section turns
  away from its leader. The check now allows for the rounding of the derivative.
- Return `ProjectionFailed` at `sample_boundary` when a solid fillet or chamfer
  needs an edge on an intersection curve without a point at some parameter: a
  selected edge, one that ends on it, or a boundary that a contact runs onto or
  that tells the sides of a spline seam apart. These used to panic. So did every
  edge fillet and chamfer of a block with such an edge anywhere; blends that do
  not need it now build or return a diagnostic.
- Return `BlendConstructionFailed` at `find_contact` when a chamfer or fillet
  along a rim cut by a Boolean needs points beyond the end of an arc. This used
  to panic, for example for a chamfer of 2 around a pocket of radius 1.2.
- Chamfer connected edges on smooth spline supports when each corner has at most
  two selected edges and all its edges are convex. Bevels follow the original
  supports past the corner, with equal, unequal or per-face distances.
  `chamfer/equal_dist_complex/C1` now builds a closed solid with valid STEP at
  every tested scale from 1 to 10,000 times its capture. Its comparison with
  OCCT still fails. `chamfer/equal_dist_sequence/C1/006` now passes its sampled
  comparison; the sample that failed before lies off the trimmed face.
- Chamfer convex edges on spline supports that share no vertex but whose bevels
  reach the same terminal face. Some such pairs panicked with "unresolved
  intersection". `Edge::is_geometric_consistent` now returns `false` for a curve
  without a point at one of its ends, so a failed construction returns a
  diagnostic, and the calls that chamfer a set of edges then try the original
  supports. `try_chamfer_solid_edge` can still return a diagnostic for them.
- Fillet a rim whose corner radii nearly equal the fillet radius, between a
  plane and perpendicular planar or convex cylindrical walls. The cap contact
  becomes a short arc or a single vertex. Contacts too short to fit accurately
  use this exact construction first and a bounded fit otherwise. `bugs/modalg_4/bug828` now builds, but its
  comparison with OCCT still fails. A cap that collapses completely returns
  `BlendConstructionFailed` instead of panicking.
- Let parallel fillets or chamfers selected together meet exactly and consume
  the rectangular faces between them on a straight prism with one shell,
  including full rings. Equal rounds may also cross them at perpendicular
  two-edge miters. Overlapping cuts are still rejected.
  `bugs/moddata_1/bug119` now builds with its analytic volume. OCCT has no
  result to compare it with.
- Reject solid chamfers whose bevel cuts into a face it shares no vertex with,
  such as the wall of a blind pocket or a cavity. They used to return a
  self-intersecting solid. Every public solid chamfer now returns
  `OutsideNeighbour` at `validate_clearance`. Faces that share a vertex with the
  bevel and the generic shell chamfers are not checked.
- Return `ProjectionFailed` at `sample_boundary` when a chamfer has to trim a
  planar face whose boundary holds an intersection curve without a point at some
  parameter. This used to panic with "unresolved intersection". So did
  `try_fillet_solid_edges_with_radii` where such a curve bounds a round of a
  selection with a crease, and it now returns the same diagnostic.
- Add `try_fillet_solid_edges_with_history` and
  `try_chamfer_solid_edges_with_history`. They map each round or bevel to its
  selected edge, whether or not a support face disappears, and leave out faces
  that only fill a corner. Rounds of one tangent chain may report each other's
  edges. `try_fillet_solid_edges_with_sources` returns the same map in
  `FilletSources`, whose `consumed_supports` tells whether rounds that meet
  exactly cut away the faces between them. `BlendResult` is unchanged.
- Crease two fillets of different radii at acute, obtuse and reflex corners,
  also between leaning walls and in pockets. Both edges must have the same
  sense and the third edge must stay unselected. Nearly parallel edges, and
  corners too far from the origin for an accurate crease, return
  `UnsupportedGeometry`; rounds whose ends cross return `OutsideNeighbour`. The
  crease is a spline, so meshing it no longer solves an intersection at every
  point, which could panic.
- Keep both requested radii up to the pivot's arc at three-edge corners with a
  leaning pivot. Patches that would fold around a tight arc return
  `BlendConstructionFailed`.
- Close a convex four-edge corner of unequal fillets with a convex patch,
  checked for dents at sample points. A round that reaches past an opposite
  contact returns `OutsideNeighbour`, and a corner without a patch that passes
  returns `BlendConstructionFailed`. Some of these used to build, with dents or
  material outside a round. Some narrow corners still fail although a convex
  patch exists.
- Keep the parameter search for mesh boundaries inside the surface's domain when
  it strays, and swap diagonals of folded triangles on skewed patches where both
  new triangles stay within the tolerance of the surface.
- Stop fitting a fillet after 4096 sections and return `None` when a tolerance
  or parameter range cannot be resolved. Such fits could panic or exhaust
  memory.
- Interpolate B-splines within the band of their matrix, factored once for all
  coordinates, with the same results as the dense elimination. Empty input
  returns `EmptyControlPoints` and nonfinite control points return
  `GaussianEliminationFailure`. Correct basis windows above degree 30. Knot
  vectors without a basis function return `TooLargeDegree`.
- Return errors from curve and surface `least_square` instead of panicking or
  fitting nonfinite control points: `TooLargeDegree`, `ZeroRange`,
  `NonFiniteKnotArithmetic` or `GaussianEliminationFailure`. Finite fits are
  unchanged.
- Import a STEP torus whose tube crosses its axis as the revolved sheet that
  carries the face, so parameter searches stay on it. Trim revolved surfaces by
  their parameter curves before fitting them to the face. Correct the normals of
  the inner sheet, and center spheres on the axis when a revolved arc misses it
  by less than the tolerance.
- Write ellipse arcs on cylinders to STEP with parameter curves on the existing
  face surfaces in default builds. Each fit is checked over its whole domain in
  ordinary `f64` arithmetic; arcs that miss it keep the plain `ELLIPSE`. The
  feature `ellipse-reviewed-glibc` stays off and is unaffected.
- Read trimmed conics of large radius from STEP. They were skipped although
  rounding their trims moves them by less than the tolerance.
- Keep large turned, moved and mitred cylinders and planes in place when reading
  STEP, also after a second export. Rounding a unit axis tilted them by more than
  the tolerance across a face, which changed the volume. Cylinders also accept
  direction ratios of any length.
- Test imported F9 material classification against independent witnesses on four
  chart scales. The OCCT classifier oracle is unchanged and still fails.

- Fillet the inner rim, radial base and outer slope of a revolved triangular
  section together in default builds. The solver fits the curves to the
  modeling tolerance on either end of the sweep, including unequal cone
  slopes. It preserves both short edges, the five original supports and
  face history. The optional interval checks still require a reviewed build.

- Check chamfer distances, angles and material on acute and obtuse wedges
  from either reference face. Verify the remaining edge length and volume
  before, at and past the setback that consumes an unselected edge. PiezaCAD
  checks ambiguity at a branching seam and recovery after an edit restores
  a missing face.

- Let successive fillets and chamfers on a prism meet at the exact edge
  where a rectangular face disappears. Keep the earlier blend and its edge
  in the solid, omit the vanished face from replacement history and reject
  overlapping cuts. This also works with unequal chamfer setbacks.

- Continue a trimmed spline rim on the original extruded wall and spline cap
  when a chamfer must cross a previous bevel. Fit contacts across smooth
  spline spans for equal distances, unequal distances and a distance with an
  angle. Reject ambiguous crossings without changing the input.
- Fit STEP trim curves one knot interval at a time when a single fit misses the
  requested tolerance. This preserves an existing extrusion trim during export
  of the C1 equal-distance chamfer sequence.
- Extend `try_fillet_solid_edges_with_radii` to shared corners on single-shell
  solids. Three-edge junctions roll two rounds around the third. Two perpendicular
  edges of the same sense meet at a crease. Four selected ridges of a convex
  planar solid can meet in a tangent patch. Mixed convex and concave pairs with
  the third edge unselected still return `UnsupportedTopology`.
- Add `Table::to_repaired_solid` for STEP input. A caller supplies separate
  vertex and edge budgets and receives a list of changed entities and their
  displacements. The blend replay uses this for captured inputs and records
  `input_repairs`. Strict conversion and output checks are unchanged.
- Allow cylinder corners whose lip contact extends past the cap contact.
  Both distance and angle chamfers now construct on A6 and A8. The angle
  cases still differ from OCCT's analytic result.
- Scale triangle edge checks with the plane intersection tolerance in precise
  collision detection. Revolved slot cuts now work across angular subdivisions
  without merging distinct contacts on a rib and slot wall.
- Exclude vertices from polyline interiors. Extending a face with a semicircular
  notch now keeps the shared rim without inserting a second, zero-area loop.
- Breaking: `builder::rsweep` and `builder::cone` now close revolutions less
  than 0.0001 degrees short of a full turn in either direction. Previously
  only angles of at least one turn closed. Leave a gap of 0.0001 degrees
  or more for an open sector. Use `builder::is_full_turn` when constructing
  the end caps separately.
- Handle blind cuts at rim contacts, adjacent pockets, internally tangent
  crossing cylinders, axial frustum cuts, toroidal grooves and tangent
  drilling through conical bosses. The ZE8 and ZG4 regressions now require
  closed solids with the expected volume because their sections no longer
  fail during projection or face intersection.
- Extend the OCCT Boolean replay to placed primitives, curved profiles,
  revolutions, selected edge fillets, clipping and cavity shells. Keep
  checking the upstream area before admitting a reference.

- Split parallel extrusions at tangent and corner contacts. Preserve separate
  solids after through cuts and use the original cap and wall surfaces for
  face history. Ordinary transverse cuts keep their existing topology.
- Handle spheres centered on cylinder ends and equal-radius cylinders that
  cut completely through each other. The OCCT Z7 and ZE1 regression tests
  now check closed solids and exact volumes in place of projection errors.
- Count connected boundary components when computing shell genus in the
  OCCT converter. Trimming wires meeting at a vertex can share a boundary.

- Breaking: `ShapeOpsCurve` and `ShapeOpsSurface` now require `'static` so the
  Boolean solver can recognize native modeling geometry. Custom curves and
  surfaces must own their data or share it through an owned handle. Solid
  references remain borrowed. Pieza's modeling types already satisfy the bounds.
- Use analytic sections for supported concurrent equal-radius cylinders, convex
  planar intersections, tangent or bisected posts and spherical corner cuts.
  Preserve unambiguous face sources. Newly constructed curved patches spanning
  several source domains can be absent from Boolean face history.
- Add fallible curve evaluation and subdivision for implicit cuts. Report failed
  projections and collapsed edges during Boolean construction. Heal connected
  blends between planar faces and complete cylindrical rims, including mixed
  radii and flush lugs. Preserve the source order of modified faces.
- Add a DRAW Boolean fixture converter and a standalone Truck replay example.
  See the [test commands](README.md#converting-occt-boolean-tests).

- Skip distant edge pairs and curve projections when matching coincident faces.
  The new `subtract_revolved_holes` benchmark checks volume and face count. For
  100 holes the local median fell from 5.772 s to 332 ms over three samples.
- Replace Boundary's creased Coons-span network with a smooth Gordon NURBS surface:
  C1 cubic section skins minus the intersection-grid interpolant. Exact polynomial
  reparameterization and positive smooth homogeneous scaling reconcile nonuniform
  crossings and rational weights while retaining all network curves. A 2×2 network
  remains Fill's Coons patch. Add `builder::try_boundary_with_tangency`, accepting
  four optional adjacent support surfaces in first-U/last-V/last-U/first-V order.
  Reuse Fill's adaptive cross fields with local Hermite strips that vanish on all
  interior curves. Incompatible network tangents/supports, singular surfaces and
  invalid weights return `TRUCK_MODELING_INVALID_BOUNDARY`. G2 remains out of scope.

- Add `builder::try_fill_with_tangency`: per-edge Position or adjacent-surface G1
  conditions on three/four-sided Fill. Homogeneous Hermite-Coons cross fields use
  shared corner twists, preserve exact boundary curves and edge IDs, and refine
  against the requested angular tolerance. Incompatible corner planes, missing
  supports and singular results return `TRUCK_MODELING_INVALID_FILL`. Position-only
  construction is unchanged. G2, Boundary tangency and smooth Gordon networks remain
  out of scope.

- Sweep closed polylines with exact bisector miters, including the closing corner.
  Add `truck_shapeops::try_sweep_along_wire` for non-tangent paths: extend
  smooth runs on their own curves and trim at their shared surface intersections;
  symmetric sections keep planar bisector cuts. `SweepResult` records profile/path
  face ancestry through subdivisions and trims. Invalid extensions and trims name
  the failing corner. `truck_modeling::geometry::round_circle` is now public.
  Keep tangent-crossing intersection guides within their verified samples.
  Line/arc and symmetric closed arc corners are covered; spline-corner trimming
  remains limited by the existing intersection/face-division machinery.

- Reuse ruled B-spline surface search grids for the full domain and knot-span
  retries across immutable clones. Mutation invalidates the changed surface's
  grids; restricted-range sampling, seed order, Newton solves, serialization and
  geometric tolerances are unchanged.
- Breaking: `BSplineSurface<P>` now requires `P: Send + Sync` for both `Send` and
  `Sync`, instead of each respective bound, because prepared grids are shared.
  Use control points implementing both traits; the app's `Point2`, `Point3` and
  `Vector4` types already do. Constructors and ordinary method signatures are unchanged.

- Add `builder::try_boundary`: one exact NURBS face through two ordered curve
  families, split at their crossings and joined from compatible Coons spans.
  Reversed curves and nonuniform crossing parameters are supported; invalid
  networks return `TRUCK_MODELING_INVALID_BOUNDARY` diagnostics naming the pair.
  Internal joins and neighbour conditions are G0 only; G1/G2 remain out of scope.
  Retain every Bezier span when normalizing rational Fill endpoint weights.

- Add `builder::try_fill`: an exact rational Coons NURBS face for closed three- or
  four-edge wires. Degree elevation and knot merging preserve boundary curves and
  input edge IDs for sewing; triangles collapse one parameter side. Unsupported
  counts, curve representations and non-positive weights return a coded error.
  G0 continuity only; tangent constraints remain future work.

- Inward shelling removes convex cylindrical fillets whose radius is at most the wall
  thickness and their spherical corners when the exposed supports are planar. Surviving
  offset supports meet at sharp cavity edges; the outer fillets and face ancestry stay
  intact. Independent larger rounds retain their positive inner radii.

- Delete complete through-hole walls (including split cylinders), blind-hole walls and
  bottoms, and boss sides and tops with `local::delete_faces` / `try_delete_faces`.
  Healing fills complete inner loops on retained planar neighbours without changing
  their surfaces; retained faces stay in input order for persistent naming. Single-face
  deletion also fills inner loops, and existing fillet/chamfer healing is retained.

- Expose exact Boolean split-face ancestry through `try_and_with_history`,
  `try_or_with_history` and subtraction results, preserving unchanged topology IDs.
  The app uses it to propagate names without geometric source matching. Analytic
  through-hole results map retained target faces and modified caps; generated bore
  walls still require source matching because they can span cutter-face domains.
- Breaking: `SubtractionResult` has a new `face_sources` map from output face IDs to
  operand face IDs. Destructure with `..` when unused; callers constructing it must
  provide the known correspondence. Existing subtraction function signatures are unchanged.
- Batch Newton curve-search derivatives without repeating homogeneous NURBS partials,
  retaining the scalar evaluation arithmetic for orders zero through two. Check exact
  boundary-curve endpoints before inverse searches with the same identity allowance.

- Chamfer edge selections now construct unequal partial tangent rims with conflicting cap
  setbacks and complete concave notch rims in one call. Tangent sections precede planar
  bevel intersections, retaining source-face distance ordering across replaced edges.

- Preserve near-contact Boolean gaps and thin overlaps instead of snapping them into
  coincident faces or degenerate loops. Use one roundoff allowance for coincident planar
  supports and their boundary stitching; confirm sampled crossings on the exact curves,
  join rounded interference endpoints across grid cells, and sew duplicate open seams
  only when their vertices and curves agree. Retain existing sampling for unchanged paths.
  Add analytic-volume regressions for box and cylinder contacts at 0, 1e-2, 1e-4 and
  1e-6 mm, including the captured assembly-drag operand, and a drag Boolean benchmark.

- Construct whole chamfer selections with tangent line–arc–line chains and planar
  rim junctions using shared sections. Build disconnected wires independently within
  the same call, preserving the generated-bevel trim guard and corner preferences.
  Compose both open-end trims when they reach the same retained rim edge.

- Cache the unchanged ruled-NURBS presearch grid across immutable surface clones and
  discard it before mutation. Batch first/second rational surface derivatives without
  repeating homogeneous partials. Reject noncoincident face pairs before projecting
  onto their own support. Search seeds, Newton solves, topology and serialized geometry
  are unchanged.
- Breaking: `NurbsSurface<V>` now requires `V: Send + Sync` for both its `Send` and
  `Sync` auto traits, instead of the respective single bound, because clones share
  lazy search data. Use thread-safe control points. The app's `Vector4<f64>` surfaces
  already meet both bounds and need no call-site changes.

- Stitch coincident curved Boolean faces using exact boundary curves and a continuous
  periodic support chart, independent of seam placement and boundary tessellation.
  Respect opposite face normals when ordering cuts. Coaxial same-radius bores can
  overlap partially or extend through an annular boss without leaving an open shell.

- Skip periodic-seam projection for faces without two boundary wires or a periodic
  support direction. General booleans retain untouched operand faces, edges and vertices
  through intersection-curve conversion, avoiding repeated source-surface searches in
  the app. Geometry, intersection fitting, public signatures and diagnostic codes are unchanged.

- Extend exact normal thickening to cone and ring-torus patches bounded by meridian lines
  and round isoparametric circles. Preserve signed distances, orientation, shared seams
  and exact ruled walls; reject apex/axis folds with `NoOffset` and
  `OffsetRadiusNotPositive`. General non-isoparametric cone/torus boundaries remain unsupported.
- Preserve exact spherical/toroidal seams and sphere/cylinder tangent equators when shelling,
  including hemispherical-ended cylinders and hollow tori. Keep the planar replacement path
  and face history API. General concave curved joins and topology-changing offset trimming
  remain unsupported; collapsed fillets are rejected rather than removed.
- Extend `Surface::offset` to extruded lines and analytic revolutions under similarities,
  including reflections. Reject torus offsets reaching the axis (horn/spindle), as well
  as collapsed tube radii. Existing APIs and diagnostic codes remain unchanged.

- Add `try_split_shell`, `try_split_shell_by_plane`, and `try_trim_shell`, reusing
  Boolean face division for open surface partitions and inside/outside trimming.
  Closed target shells receive cutter caps and must close on both sides. Return
  connected pieces and exact face ancestry, including cutter/plane caps; reject
  incomplete cutters with `TRUCK_CUTTER_DOES_NOT_SEPARATE`.

- Add `local::try_thicken_between(&Shell, lower, upper)` for signed normal distances,
  and extend `thicken` / `try_thicken` to connected patches sharing a cylindrical or
  spherical support, including exact rational cylinders. Preserve shared boundaries and
  close free loops with exact rational ruled walls. Reject radius collapse with
  `NoOffset` and the `OffsetRadiusNotPositive` cause. General spline offsets and joins
  between different curved supports remain unsupported.
- Extend `Surface::offset` to stored spheres under similarity transforms, retaining
  their charts and rejecting collapsed radii. Existing APIs and diagnostic codes remain.

- Build multi-edge tangent-chain fillets together with planar corner blends, sharing
  internal rolling-ball sections and trimming cylinder/torus miters at true chain ends.
  The captured app notch now passes its unchanged independent section-volume oracle;
  rounded-box and subdivided, rotated notch regressions cover the chain junctions.

- Preserve transverse cuts along crease edges and refine their endpoints before splitting
  either operand, closing modeled thread cuts at countersunk bore rims.

- Preserve parent parameters when cutting inverted `Processor` curves repeatedly;
  retain both multi-edge and along-wire fallback diagnostics in blend replay JSON.

- Chamfer planar rims bounded by perpendicular planes and coaxial convex cylinders exactly,
  with planar strips, conical corners and circular contacts, before trying the fitted
  tangent-chain path. Their STEP output is fully analytic and passes OCCT exact checks.
  The rounded-cube rim chamfer drops from 17.5 ms to 0.82 ms (OCCT 7.9.3: 1.14 ms).
- Import bounded STEP edges with an explicit caller-selected endpoint allowance while
  retaining the source curves; read declared length uncertainties and reject invalid
  allowances. Map spline parameter curves on cylinders and cones without changing their
  surface charts. Order assembly product traversal by entity ID.
- Resolve multi-turn spline ribbons using knot-aware projection seeds and bounded-sheet
  fallback; preserve explicitly hinted support extensions. Robust tessellation retries
  projection without a continuation hint. Retry periodic seam splitting when a failed
  cut discovers an intermediate boundary crossing.

- Add `thread_groove_profile` with explicit transverse-plane flank angle and axial
  groove-bottom flat. `thread_groove` retains its original 60-degree included profile.

- Export isoparametric parameter curves across NURBS rulings (degree one in the fixed
  direction, equal weights along each ruling) as their exact section, as a circle when it
  is one. The ordinary fillet/chamfer control now re-imports into Truck consistently.

- Export constant-v parameter curves on extruded round circles as the exact translated
  arc instead of a fitted cubic. Chamfer contacts on cylinder rims were exported 1.4e-6
  off their faces, so the re-imported solid was inconsistent and could not be grouped.

- Refine boolean split vertices onto both supports instead of stopping once they are
  within tolerance of the cutting surface. A modeled-thread cutter trimmed by a slab
  left exact plane-section edges up to 1.6e-6 from their vertices, so the solid was
  geometrically inconsistent and its STEP export lost edges on import.

- Generate compact audit indexes with links to full execution evidence, preserving
  every recorded outcome. Stop tracking generated catalog JSON/HTML in Git.

- Add a default-off guarded ellipse-pcurve writer path and fallible app STEP
  serialization that preserves existing destination files on formatting failure.
  Activation remains blocked by downstream reader support and final runtime
  eligibility; this does not enable the feature in ordinary builds.

- Restore STEP preparation at bounded support-chart endpoints by charging the full
  displacement of clamped polynomial and conic witnesses. Certify linear and
  quadratic guides through charged degree elevation, retaining the existing
  support, fitting, join and final-spline error limits.

- Breaking: STEP `StepModel` conversions from compressed shells/solids and shell
  collection require `'static` point, curve and surface types in addition to their
  existing bounds. Add `'static` to generic callers and use owned geometry types;
  borrowing the shell or solid is still supported. Use fallible formatting for
  guarded STEP output; the app now returns serialization errors before writing.

- Breaking: STEP `StepModel` conversions from compressed shells/solids and shell
  collection now require `P: Copy + DisplayByStep` (previously `P: Copy`). Add
  `DisplayByStep` to generic callers and implement it for custom point types. The
  optional `step_point_coordinates` hook may remain `None`; implement it only when
  it returns the exact serialized/read-back 3D point coordinates.

- Make C2 chamfer boundary ordering deterministic across repeated constructions,
  preserving geometry and exact serialized-output repeatability.

- Extend bounded C2 extrusion chamfers to compatible two-distance and distance-angle
  setback chains, including exact rational parabolic trims. Preserve original supports
  and both cap laws; reject incompatible or ill-conditioned requests. Both complex C2
  cases pass sampled comparison and independent material checks. Latency is unmeasured.

- Restrict the bounded C2 extrusion constructor to single-shell solids and account for
  retained plane displacement, cap orientation and source conic endpoints in admission.
  Preserve supported C2 output geometry and unrelated multishell chamfer behavior.

- Construct bounded equal-distance two-cylinder extrusion chamfers with shared tangent
  generators and exact plane/cone/cylinder trims, preserving all original supports.
  The complex C2 capture passes sampled comparison and independent material checks;
  incompatible setback chains still reject. No C2 latency claim.

- Assemble bounded A5 planar corners within partial tangent chamfer networks while
  preserving original face loops and holes. Equal-distance A5 passes sampled comparison;
  supported two-distance and distance-angle sections require explicit corner preferences.
  Distance-angle support includes bounded signed convex and reentrant sections with
  independent whole-boundary material checks. Missing or invalid preferences reject
  without input mutation; A6 admission remains unchanged. Matched distance-angle
  construction meets the measured valid-native latency target; neighbor parity is unproven.

- Construct bounded G4 oblique two-cylinder fillet junctions while retaining original
  supports. Propagate represented-profile, contact, frame and curve-fitting errors within
  the unchanged geometric budget. The captured case passes sampled comparison and
  independent material checks. Combined correctness validation passed; neighboring
  performance parity remains unproven.

- Construct bounded partial chamfer contours across tangent cylinder/plane seams with
  shared cone/plane generators and conservative remote-trim exclusion. Three A4 modes
  pass sampled comparison and independent material checks; reentrant planar chamfer
  face-history behavior is preserved. Reuse selected-rim adjacency during admission
  without changing geometric checks or output.
- Construct bounded G8 cubic two-cylinder fillet junctions, retaining original supports
  and the residual cap arc through its turning point. Independent material and interval
  clearance checks pass; native agreement remains a sampled comparison.

- Breaking: `try_chamfer_solid_edges_with_distances` now takes
  `preferences: &[ChamferCornerPreference]` before `tol`. Pass `&[]` for existing behavior;
  for supported tied corners, supply an explicit selected edge for each tied vertex.
  Preferences are independent of selection order. Missing, invalid or unused preferences
  reject without fallback or input mutation. Uniform-distance and wire APIs are unchanged.
- Construct bounded tied four-contact chamfer corners according to explicit preferences,
  updating the bilinear patch and surrounding trims together. Annotated A6/A8/A9 outputs
  pass sampled comparison and local material checks; unannotated captures retain rejection.
  Matched explicit-shape construction medians are 1.75–1.80 ms versus OCCT 4.09–4.12 ms
  (40 samples per engine/case); measured neighbors show no reproducible median regression.

- Admit bounded unequal triangular chamfer networks through local geometric distance
  relations and coincident contacts. Four distance-distance/distance-angle A7/A9 captures
  now pass sampled comparison; full chamfer replay reaches 362 constructions and 340
  limited passes without lost checks. Tied four-contact corners still reject by default.
- Construct bounded cubic H1 wall-first fillets without extending the original support.
  Independent contact and material checks support the rolling-ball construction; the
  native comparison remains failed.
- Construct bounded unequal-radius rectangular-box fillets with a shared cylinder crease
  and residual cap arc. Account for frame and arithmetic error in the spline fitting budget
  and reject rational straight-edge representations with poles. P9 passes sampled comparison.
- Construct bounded F9 two-cylinder junctions with the required short cap continuation.
  Fine tessellation completes; native comparison and chart-sensitive imported-STEP
  classification discrepancies remain unresolved.
- Balance single-direction CDT refinement using division spacing and avoid duplicate
  boundary-constraint traversal. Store welding attributes once per spatial cell while
  preserving legacy candidate discovery, accumulation and representative choice. G2 fine
  replay completes within its retained memory limit. Focused plate, cylinder and welding
  measurements meet the tested baseline; geometry checks and tolerances are unchanged.
- Add matched blend benchmark harnesses with build/input-bound smoke approval, exclusive
  campaign outputs and identity checks before publication. Invalid native F9 construction
  remains excluded from valid matched timings.

- Intersect the bevel planes at convex two-edge chamfer junctions instead of adding
  an unequal-root triangle. Independent wedge-volume regressions and all three A1
  native captures pass; full chamfer replay reaches 358 constructions and 336 limited
  comparison passes with no lost checks. Concave junctions retain their existing path.

- Assemble bounded fully selected cylindrical chamfer networks using shared curved
  corner edges and original face loops. A7 now passes native sampled comparison;
  full chamfer replay reaches 358 constructions and 333 limited passes without lost
  checks. Unequal planar corners and partial networks remain conservative rejections.
  Matched single-core A7 latency is 0.206 ms versus OCCT 2.985 ms (40 samples each).

- Construct bounded three-edge quarter-cylinder chamfer corners with shared exact
  cone–plane boundaries, and bounded parabolic chamfer support continuation with
  material and injectivity checks. Broader captured A2/C1 failures remain unresolved.
- Construct bounded quartic G6 wall-first fillet junctions with separately trimmed
  contacts and shared canal–wall continuation. Independent local material witnesses
  support the rolling-ball result; the native comparison remains a failure.
- Reuse transformed derivative batches and local basis windows while preserving
  composition arithmetic order. Matched single-core G6 latency falls from 46.67 to
  25.54 ms versus OCCT 30.81 ms; G2 falls from 25.13 to 18.12 ms. Regression tests,
  replay results and local material witnesses are preserved. Add matched benchmark
  harnesses for G6 and bounded chamfers.

- Reject malformed STEP B-spline knot order, multiplicity lengths and nonpositive values
  with conversion errors for curves and both surface directions instead of panicking.
- Support consumed chamfer neighbors on open line–arc–line contours across distance
  conventions, including multi-face terminations. Reject ambiguous exits and empty contact
  intervals without mutating input. Six C2 captures now pass; all 486 chamfer replays retain
  their previous checks (357 construct, 332 limited comparisons).
- Construct the bounded quadratic G2 remote fillet junction with independent material,
  contact and STEP checks. OCCT uses a different Coons corner construction here; its failed
  rolling-ball comparison remains recorded separately in the G2 oracle evidence.
- Preserve intersection accuracy during STEP preparation by checking guide knot-span
  interiors and fitting spans separately instead of substituting an aliased polyline guide.
- Reuse immutable fillet search grids and both orientations of intersection samples; batch
  Newton derivative evaluation, evaluate first fillet derivatives directly and accept
  spatially checked support hints. Cache invalidation follows geometry mutations. Matched
  single-core G2 construction falls from 201.32 to 25.46 ms versus OCCT 29.70 ms, with
  unchanged checks and about 217 KB more peak live allocation. Add reproducible matched
  timing/allocation harnesses and derivative/cache/periodic-hint regression coverage.

- Chamfer fully selected convex three-edge corners with OCCT's corner rule. The corner face
  is the triangle of bevel crossings, or, when one bevel reaches past the others, a quad
  through its crossings: planar when its four points are coplanar, otherwise a bilinear
  B-spline patch. Previously the bevels met at an apex miter clipped by the corner planes.
  Results change: an equal-distance corner removes `d³/12` more material than before and reports
  four generated faces. Volumes match OCCT 7.9.3 on nine probed configurations; the corner
  tests in `r11_corners.rs`, `chamfer_general.rs` and `blend_limits.rs` and the clipping
  cases (now `chamfer_corner_cases.rs`) were rewritten to the new geometry.

- Tessellate twisted trimmed surfaces with an undivided parameter grid within tolerance.
  A 2×2 grid, such as a bilinear patch with straight sides, was split into two triangles
  however twisted it was; it is now refined like single-direction grids.

- Fillet three-edge corners where an elliptical (non-elementary) extruded surface meets
  two planes. Previously `validate_input` rejected them with `NonPlanarFace`. Blend charts
  are scaled so both parameter directions have comparable physical speed, which keeps
  trimmed tessellation balanced.

- The checked B-spline basis API reports non-finite parameters and coefficient arithmetic.
  The infallible basis evaluator retains IEEE non-finite results for arithmetic overflow;
  zero-range and insufficient-knot errors still panic. Call
  `try_bspline_basis_functions` when callers need explicit arithmetic diagnostics.

- Breaking: STEP imports now prefer a declared nonrational 2D spline pcurve master on supported extrusions over a competing spatial spline. Callers inspecting imported curve variants must accept `Curve3D::PCurve`. Closed edges and failed master trims retain the spatial fallback; analytic line and conic canonicalization is unchanged.

- Reject non-finite seeds and overflowed steps in the generic curve/surface Newton searches before evaluating geometry, including nearest-point and surface/curve intersection searches.

- Breaking: `KnotVec::multiplicity` and `to_single_multi` now distinguish all
  numerically distinct knots; `BSplineCurve::cut` and `BSplineSurface::ucut`/`vcut`
  retain the requested parameter instead of snapping within the geometric tolerance.
  Canonicalize intentional repeated knots explicitly before construction. Small finite parameter domains are
  supported when conservative first/second derivative coefficient bounds over
  degree-wide knot supports are representable.
  Handle new `truck_geometry::errors::Error::NonFiniteKnotArithmetic` and
  `CollapsedKnotSpan` variants for unrepresentable arithmetic and normalization
  that would merge distinct knots. Normalize the parameter chart before
  construction where appropriate; normalization rejects collisions without mutation.

- Round mixed curved corners with one concave rim and two convex edges sharing a
  planar wall. Continue internal open-chain contacts when the original trim fails,
  then retain final geometry and trim guards. Independent radius, tangency,
  material and STEP controls cover toroidal F1 and cylindrical H7 selections.
  F1's former unsupported-case assertion now checks the supported solid; all
  oversized rejection controls remain. H7's native comparison discrepancy stays
  explicitly recorded.

- Round three-edge convex corners on outward toroidal supports with planar caps and
  radial walls. Offset torus intersections locate the corner sphere; fitted rolling
  contacts preserve their meridian branch. Independent material, radius, tangency
  and STEP controls cover 45/160-degree profiles and native E6/E8/F3 selections.
  Mixed convex/concave F1 remains unsupported; native comparison discrepancies stay
  explicitly recorded.

- Join three selected edges on an outward cone and two planes using an exact rolling
  sphere, toroidal cap rounds and fitted cone/radial-plane blends. Hyperbolic center
  paths remain regular at axial terminations; fitted contacts intersect remote caps
  before trim assembly. Independent material, radius, tangency and STEP controls
  cover truncated cones and apex sectors. Native C2/C6/C8/D1 comparison discrepancies
  remain explicit.

- Join three selected edges on an outward spherical support and two planes with
  an exact rolling sphere, two toroidal blends and a cylindrical round. Curved
  contacts trim against their remote planar boundaries. Independent material,
  radius, tangency and STEP controls cover truncated and polar sectors; native
  D5/D9/E4 selections regress the construction. Native comparison discrepancies
  and E4 volume-integration inconsistencies remain explicitly recorded.

- Round separated planar corner chains and curved tangent rims in one selection.
  Each connected component uses its existing supported construction, in input-shell
  order, while retaining edge-membership and generated-face interference guards.
  Independent material controls cover radius, placement, face order and selection
  permutations; native Q2 checks the combined three-edge selection and STEP.

- Continue open cylinder/plane chamfer contacts to curved terminal boundaries.
  Changed cylindrical terminal faces can extend their parameter domains while
  preserving their analytic geometry. Independent lens-section material controls
  cover both caps, unequal setbacks, reversed wires and transformed solids;
  native C3 sequential equal-distance, two-distance and angle cases regress this path.

- Orient unequal two-edge chamfer transition faces against the adjacent surviving
  boundary. Convex bevel pairs on nonconvex solids no longer produce reversed
  transition triangles. Independent material controls cover both setback orders,
  both caps, both sides and rigid/uniform-scale placements. Native complex A1
  now constructs; its remaining corner-shape comparison discrepancy stays explicit.

- Three-edge fillet corners can join an outer cylinder, its perpendicular cap
  and a radial plane. Offset support intersections place the rolling sphere;
  two cylindrical blends and a toroidal rim share exact spherical corner arcs.
  Circular contact arcs preserve their trimmed sweep, including cuts beyond the
  original rim midpoint. Procedural and native B3/B7 controls check radii,
  tangency, material, unchanged inputs, closed meshes and STEP.

- Recover line/sphere terminal intersections when polar surface coordinates make
  the numerical solver singular. Use an analytic sphere intersection only when
  the existing solver fails, preserving successful numerical contacts. Polar
  fillet junction regressions verify radii, both terminal supports, independent
  material, transformations, reversed selections, collision rejection and STEP.

- Extend planar multi-edge fillet corners to cylindrical and conical terminal
  faces. Intersect the constant-radius blends with terminal supports and trim
  neighboring conic edges while preserving shared topology. Convex and concave
  controls verify radii, tangency, independent material integrals, transformed
  scales, reversed selection order, collision rejection and STEP round trips.

- Import B-spline parameter curves on exactly parameterized extruded supports.
  Preserve their points, derivatives and parameter ranges, and fit finite sweep
  domains from complete parameter-curve bounds, including endpoint roundoff.
  Reject non-finite and collapsed traces; strict edge and solid consistency
  checks remain unchanged.

- Join distance-angle chamfers across tangent cylinder/plane walls under a shared
  planar cap. Bound endpoint corrections by the requested fitting tolerance,
  retain strict topology checks, and adaptively refit locally constrained contacts
  within the existing sample and error limits. Procedural and imported tilted-cap
  regressions verify material, contact distances and angles, transformations,
  reversed selections, immutable inputs and STEP.

- Add `try_chamfer_solid_along_wire_angle` for a reference-face chord and bevel
  angle in the guide's normal section. Solve the other support contact from the
  reference tangent at its new contact, then reuse fitting, trimming and solid
  validation. Replay carries variable angle constraints across a whole tangent
  contour. Independent curved-cap controls verify material, contacts, reference
  sides, reversed wires, transforms and STEP; general support continuation and
  corner collapse remain unsupported by this angle construction.

- Correct sampled audit distances when gradient projection misses a minimum on
  a freeform face. Add trim-classified tree-search candidates while preserving
  boundary distances, sample points and thresholds. Copy target topology before
  assembling its boundary so measurement preserves input flags. Native controls
  cover exact surface subsets, transforms, trims, nested solids and input bytes.

- Add `try_chamfer_solid_along_wire_chord` for straight-line setbacks measured
  in the guide's normal section. A bounded local solve shares the existing
  contact fitting, trimming and solid validation; tangent-projection APIs retain
  their behavior. Convex and concave parabolic controls verify both distances,
  material, reversed edges, transforms, input preservation and STEP.
- Capture a point and normal for non-elementary chamfer reference surfaces.
  Replay requires a unique adjacent-face match and uses chord distances for
  connected unequal-distance contours with non-elementary supports. Missing,
  conflicting and invalid reference samples and unsupported angles remain explicit.

- Breaking: generic `chamfer_along_wire` and `try_chamfer_along_wire` now require
  `IntersectionCurve<C, S, S>: ToSameGeometry<C>` to retain clipped contacts and
  intersect curved end boundaries. Add that bound to generic callers or use the
  existing modeling-solid wrappers; their signatures and consumer calls are unchanged.
  Parabolic-cap controls cover unequal setbacks, reversed edges, rigid transforms,
  independently integrated material, contact distances, topology and STEP.

- Correct audit volume measurements by integrating B-spline surface and boundary
  spans explicitly on a copy of the reference shape. Preserve historical records;
  verify an exact spline-prism integral, analytic controls and immutable inputs.

- Refine failed chamfer contact intervals locally within the existing sample
  budget and tolerance, with bounded retries. Curved-cap regressions cover
  both directions and unequal setbacks; downstream face trimming remains open.

- Replay unequal-distance chamfers on tilted plane/cylinder rims using the
  captured reference side. Keep tilted distance-angle requests unsupported;
  they require a varying local angle construction. Verify both reference faces,
  reversed contours, independent horizontal material and exported setbacks.

- Continue tangent chamfer contacts beneath tilted planar caps across parallel
  convex cylindrical and planar walls when their original intervals stop short
  of a support seam. Preserve support surfaces, constrain endpoint corrections
  within caller tolerance, and retain fold and topology checks. Regressions cover
  contour direction, transforms, setbacks, material, history and STEP; independent
  native controls retain a documented 10-degree distance discrepancy.

- Replay cylinder-reference distance-angle chamfers on longitudinal plane/cylinder
  edges using the requested chord and the cylinder tangent at the new contact.
  Reject contacts outside the local branch or with no positive planar setback.

- Extend exact conic contact boundaries when a straight-edge chamfer reaches past
  their old endpoint. Preserve the periodic branch and extend an extruded
  cylindrical support’s generator with its new boundary. Seed an interior mesh
  ruling for oblique trims when a surface grid varies along only one direction,
  preserving material after the trim removes boundary rulings.

- Replay plane-reference distance-angle chamfers on longitudinal plane/cylinder
  edges from the requested planar contact and angle. Preserve the local cylinder
  branch and reject unsupported cylinder-reference angles.

- Let planar chamfers cross curved terminal boundaries using the existing
  curve/surface intersection routine. Intersections must remain within the
  terminal edge’s parameter range; trimming and support-face validation stay in force.

- Replay equal and unequal native chamfers on longitudinal plane/cylinder edges
  using cylindrical chord distances, converted to the kernel’s documented tangent
  offsets. Preserve reference-face sides and reject contacts outside that local branch.

- Retry an isolated chamfer with the existing straight-edge solver when a miter
  would consume a short neighboring edge. Supporting faces must remain valid;
  failed retries preserve the original diagnostic.

- Chamfers along open wires now rebuild a shared terminal face with both end bridges, preserving complete solids when a curved rim has a two-edge cap.

- Record maximum stored face, edge and vertex tolerances for captured shapes and both sides of native STEP comparisons. Keep tolerance budgets separate from validity and measured distances; a native control proves exact geometry can carry large tolerances, and the audit exposes inflated reference tolerances without changing comparison thresholds.

- Capture final native fillet contours and radius assignments after all seeds, including overwritten radii and variable-law classification. Observe native tolerance/continuity changes without changing Tcl scope or return behavior. Replay expands constant rational C1 contours atomically, retains legacy seed-only behavior, and explicitly rejects unsupported laws and representations.

- Propagate captured chamfer reference sides along oriented complete contours. Unequal-distance and angle replay now supports perpendicular plane/cylinder rims and retains consistent setbacks across changing side faces; native regressions verify both contour directions, reference normal signs, material and STEP.

- Preserve the supported fillet replay STEP fitting tolerance while keeping stricter chamfer fits. Record the actual per-operation export tolerance; a native D4 regression preserves export preparation and the documented robust STEP round trip.

- Capture complete native chamfer tangent contours and first-assignment semantics. Replay validates expanded scope, distinguishes legacy seed-only captures, rejects incomplete or contradictory intent, and fits chamfer STEP output below kernel consistency tolerance. Native-contour and STEP round-trip regressions preserve the full requested selection.

- Trim both ends of a shared neighboring edge sequentially when a fillet or chamfer cuts an arc-and-chord face. Preserve its retained middle segment and face orientation, and return failure for invalid face boundaries instead of panicking. Public face-patch regressions verify both operations, face encodings, swapped supports, shifted NURBS parameters, rigid motion and analytic contacts.

- Refine chamfer contact splines when their ruled surface would separate from the exact support curves at kernel consistency tolerance. Use sample-averaged knots to keep dense contact interpolation stable, and orient ruled chamfers in their own parameter chart. Preserve small-scale tangent contours, material, bevel normals, shifted curve parameters, reversed selections, rigid motion and STEP without relaxing geometric validation.

- Trim imported bounded STEP edge curves to their endpoint vertices in 2D and 3D. Preserve spline parameters, edge senses and full closed domains; reject unmatched or reversed intervals. Polynomial, rational, polyline and native solid regressions verify exact curves, consistency, material, rigid motion and STEP.

- Allow explicit external fixture directories in native audit and capture runners, retaining the default data path and recording/verifying file hashes. Include native-passing dedicated chamfer cases whose helpers construct commands dynamically.

- Replay complete captured inputs when the native command explicitly rejects them. Keep the native failure separate from Truck outcomes and skip shape comparison without a native result; missing or corrupt capture evidence remains incomplete.

- Replay distance-and-angle chamfers between nonperpendicular planar supports using their oriented corner angle. Preserve reference-face setbacks and reject singular or impossible angle requests; acute/obtuse wedge regressions verify material, bevel normals, rigid motion, closed meshes and STEP.

- Capture and replay native chamfer commands with physical edge selections and reference-plane identity. Equal distances and planar two-distance requests reach the existing kernel APIs; distance-and-angle replay is supported for perpendicular planar faces. Preserve native Tcl scope/error behavior and explicitly reject ambiguous, invalid or unsupported requests.

- Preserve linear STEP parameter curves on spheres through an exact longitude/latitude coordinate map, including inverted and affine support placements. Correct spherical mixed derivative order and sign. Regressions cover points, derivatives, cutting, invalid geometry, and the hemisphere/box F1 input and fillet with independent material, radius, normals, face history, closed meshes and STEP.

- Added `try_fillet_solid_edges_with_radii` for atomic constant-radius fillets on separate straight edges, including plane/cylinder lips. Equal radii retain existing solid-fillet behavior; unequal-radius corners remain unsupported. The native replay now preserves per-edge radii and rejects conflicting assignments.

- Equal-radius solid fillets can round multiple closed tangent contours with distinct support faces atomically. Selection order is stable, original-to-final face history is retained, and shared trims remain unsupported.

- Fillet the vertical cusp of a closed cubic Bézier prism by preserving each adjacent face's support-parameter branch through rolling contacts and endpoint searches. `RbfSurface::try_with_support_hints` adds finite branch hints that survive contact-curve reversal, cutting, boxing and serialization; the default constructor and unseeded serialization remain unchanged. Rolling-surface inverse searches use geometric coplanarity and the evaluated contact circle, and return `None` for singular support systems. Regressions check independent material, radius, normals, transforms, scales, reversed selections, closed meshes and STEP.

- Import closed cubic and quartic Bézier prisms with distinct parameter branches at their nonsmooth seams. Share ordered-boundary seeding between face splitting and meshing, and retry failed NURBS curve-inclusion continuations with unchanged sample counts and geometric/domain checks. Regressions cover both preprocessing modes, rotated/reversed boundary starts, affine charts, exact material, closed meshes, STEP round trips and immutable rejection of unsupported cusp-rim fillets.

- Resolve ambiguous inverse-search seeds at coincident extrusion-profile endpoints by comparing local tangent projections on both branches. Preserve explicit parameter hints and trial budgets. Regressions cover cubic/quartic cusps, rational profiles, complete rational ellipses, reversed profiles, affine transforms, three scales, exact inversion and nearest points. Closed-cusp STEP boundary reconstruction remains a separate unsupported case.

- Remove an isolated, retraced face seam ending at a collapsed periodic pole while preserving nonpolar, shared and empty-boundary cases. Keep artificial mesh seam endpoints at their shared fitted trim positions rather than replacing them with surface projections. Native spherical-cap regressions check independent input and fillet volumes, rolling radius, contact normals, reversed selections, rigid motion, closed meshes and STEP; fitted polar mesh regressions preserve the complete shared boundary through both poles and orientations.

- Preserve linear STEP pcurves on extruded lines, ellipses and splines without changing their surface parameters. Export extrusion face senses using the profile's traversal direction; preserve partial elliptical profiles as exact rational arcs while full ellipses retain their periodic chart. Regressions check positions and derivatives, rejected reparameterized profiles, input and fillet material, radius, contact normals, reversed selections, rigid motion, closed meshes and STEP. Native J6/J8 rims now construct; sampled reference discrepancies remain open.

- Breaking: `StepSurface` for `ExtrudedCurve<C, Vector3>` and `Processor<ExtrudedCurve<C, Vector3>, T>` now requires `C: StepCurve` to preserve the exported profile's traversal direction. Add that bound to generic export wrappers. PiezaCAD's concrete exports in `cad-core/src/kernel/mod.rs`, `cad-core/src/kernel/assembly.rs` and `cad-core/tests/healing.rs` need no call-site changes.

- Fit imported cone support domains to complete boundary hulls while keeping the apex at an endpoint of a single cone nappe. Preserve shifted and scaled cone generators in STEP output by reconstructing their slope and reference-plane radius. Conical sector regressions check apex inversion, both nappes and slope directions, affine frames, independent input/fillet volumes, radius and normals, closed meshes and STEP. H6 now constructs and exports; H7/H9 reach the existing unsupported nonplanar corner path.

- Evaluate revolution-pole normals with the rotated meridian tangent, including conical tips. Refine meshes against their shared boundary positions and ignore facet planes whose vertices collapse at kernel tolerance. Regressions cover both pole ends, reversed orientation, affine transforms, perturbed shared apex coordinates, bounded refinement and dense surface-to-mesh distance checks.

- Preserve the complete trimmed domains of imported spline extrusions. Bound the sweep coordinate with both the boundary and positive-weight profile control hulls, including nonplanar profiles and interior extrema; retain the exact curves and existing conic handling. Native G3/G7 prism inputs now pass geometric consistency, independent volume, closed-mesh and STEP checks at small/original scales and under rigid motion. Importer regressions additionally cover polynomial/rational profiles, reversal, affine frames, boundary parameters and normals. Targeted replays recover G3/G5/G7/G9 single-edge fillets; G5 retains a sampled reference discrepancy.

- Extend exact straight end boundaries toward an open fillet chain when a reentrant contact lies beyond the old vertex. Curved boundaries, interior seams, closed chains and the opposite straight-edge endpoint retain their trimmed domains. E9's torus meridian fillet now passes independent radius/normal, volume, closed-mesh and STEP checks at original scale and with transformed/reversed selections.

- Breaking: generic `fillet_along_wire` and `try_fillet_along_wire` now require `C: TryInto<Line<Point3>>` so end trimming can recognize exact straight supports. Use `truck_modeling::Curve`, or implement a fallible conversion that succeeds only for exact lines. The modeling-solid APIs are unchanged; PiezaCAD's call in `cad-core/src/kernel/blend.rs` needs no migration.

- Preserve exact requested parameter endpoints when constructing cubic Hermite pieces. Reconstructing the final knot through a width calculation could introduce a one-ulp overlap and reject an otherwise valid adaptive fit. Regressions cover exact ranges, shared internal knots, endpoint controls, dense position/derivative accuracy, reversed curves, rigid motion and scaling; fitting tolerances and subdivision budgets are unchanged. K4's cylindrical contact curve now exports, producing a native-valid single-solid STEP result; its sampled reference discrepancy remains unresolved.

- Close polar cap meshes without replacing shared meridian samples, and use identical spatial samples on both sides of artificial periodic seams. Export an enclosed surface pole as a degenerate STEP vertex loop while preserving the modeling topology. H4's central-axis ellipsoid fillet now passes independent radius, normal, volume, closed-mesh and STEP checks, including opposite meridian sheets and transformed/reversed selections; its inaccurate native reference still disagrees with the output.

- Breaking: constructing `StepModel` from compressed shells/solids, including `FromIterator`, now requires curve bounds `ParametricCurve3D + BoundedCurve + ParameterDivision1D<Point = Point3>` and surface bounds `ParametricSurface3D + SearchNearestParameter<D2, Point = Point3>` in addition to `StepLength`, so STEP export can identify enclosed poles. Add these bounds to generic wrappers. PiezaCAD's exports in `cad-core/src/kernel/mod.rs`, `cad-core/src/kernel/assembly.rs`, and `cad-core/tests/healing.rs` use concrete modeling geometry and need no call-site changes.

- Preserve trimmed elliptical STEP revolution domains from complete bounded pcurves, retain those meridians as exact rational arcs on export, and keep polar sector boundaries on their intended angular branch. Avoid rounded polar inverse-search seeds that select the opposite meridian sheet. Native ellipsoid/cone regressions cover both sheets, boundary starts, rigid motion, original-scale material and STEP round trips; the H2 junction fillet additionally checks independent radius, normals, contact heights and volume. H4's central-axis fillet remains invalid.

- Preserve diagonal linear STEP pcurves on cylinders, cones and tori as exact modeling pcurves, retaining the support's parameterization, affine transform and orientation. Keep existing generator lines and isoparametric torus circles; reject non-finite and collapsed trims. Point/derivative regressions cover reversed and affine supports, and the native rounded-offset-cylinder input now passes modeling consistency, independent volume, closed tessellation and STEP round trips through both preprocessing modes and rigid transforms. End-trim intersection searches return a diagnostic when rolling contacts disappear instead of panicking. G9's radius-4.9 fillet remains unsupported and preserves its input on failure, including reversed selections.

- Import periodic torus sectors without losing their trimmed material. Use stable signed-angle inversion near torus seams, correct the torus normal derivative, convert isoparametric toroidal trims to exact circles, and retain a closed boundary’s continuous parameter chart when splitting it. Regressions cover transformed/reversed trims, bounded seam roundoff, J3/J4/J5 inputs, independent volumes, closed meshes and STEP round trips.

- Preserve complete and large circular arcs when converting to NURBS, using positive-weight rational quadratic spans and legal knot multiplicities. Determine elementary-surface orientation at a regular sample when the midpoint is singular, preventing reversed horn-torus STEP faces. Imported torus-sector regressions check consistent geometry, independent volume, closed meshes and STEP round trips, including scaling and rigid motion.

- Fillet meridians ending at a spherical parameter pole. Seed singular guide sections from neighboring contacts, continue one contact branch near polar endpoints, and avoid undefined projected-curve Newton seeds when meshing revolutions. Refine procedural STEP surfaces locally within the existing fitting tolerance and 193-control budget. Regressions cover the original OCCT E3 scale, rigid transforms, reversed selection, signed contact radii, analytic radius/normals, independent volume, closed meshes, immutable inputs and STEP round trips.

- Continue closed-wire fillets from a planar support onto a tangent adjacent face. Split patches at solved contact crossings, reuse shared trim vertices, and reconnect the surviving face loops. Validate planar regions after loop-count changes and check continued contacts against periodic trimmed support regions and holes. The captured post-root fillet over a rounded roof now produces a closed solid and a native-valid single-solid STEP export; regressions cover independent volume, radius/normals, three scales, rigid transforms and reversed selection.

- Initialize rolling-ball sections from contact parameter guesses when the guide does not lie on both supports, and fit those sections through the existing adaptive fillet construction. Converge contact solves before fitting so small spherical contacts preserve their radius and normal offsets. Existing edge-based APIs retain their behavior and signatures.

- Keep generated rolling-ball fillets smooth across longitudinal interpolation knots. Use quartic contact interpolation when internal knots are needed, so differentiating the contact curve to build the section frame retains C2 continuity on smooth supports. Preserve adaptive fitting tolerances and use stable averaged knots. The captured spherical-meridian fillet now exports through the existing STEP fitter; regressions check knot derivative limits, radius/normals, independent volume, closed STEP round trips, rigid transforms and reversed selection.

- Preserve finite pole searches for spheres/revolutions and already-converged surface Newton seeds. Classify smooth polar tangencies from meridian derivatives, reject conical singularities, and scale contact refinement by mesh error and curvature. Keep the parameter-space winding of meridian facets whose orientation is numerically ambiguous relative to surface normals. Regressions preserve the tangent sphere/bore Boolean and rounded-box STEP mesh after correcting revolution sampling.

- Correct revolution tessellation to use the radial distance rather than its square root, and reserve tolerance for profile, angular and mixed diagonal curvature. Use cancellation-resistant angular spacing and cover the sampled profile's chord error in the radius bound. Regressions check cylinder/sphere diagonal chords over four scales and independent volume/closed meshes for a large imported spherical sector.

- Preprocess imported faces with tangent boundary loops without losing material: reconnect identical adjacent wire endpoints, split touching loops into simple faces, and convert generated planar/cylindrical generator pcurves to spatial lines. Preserve unrelated coincident vertices and nonzero gaps. Full-circle boundary bounds now give imported cylinders their complete axial domains. Odd split crossings and failed generated-curve conversions leave the polyline cache unchanged instead of panicking or desynchronizing it. Native stacked-cylinder regressions cover both preprocessing modes, rigid transforms, exact volume, closed meshes and STEP round trips.

- Fit imported cylindrical and conic extrusion supports to complete positive-weight rational boundary bounds, preserving analytic geometry while covering long, negative and oblique sweeps and extended nonperiodic profiles. Retain the fitted cylinder height during modeling conversion and compute STEP cylinder radius perpendicular to the axis, independent of generator height. Use affine conic coordinates for inclusion and search so elliptical, sheared and oblique extrusions preserve bounded trims. Regressions check native parabolic inputs, curved extrema beyond vertices, transformed cylinders, exact volume, closed meshes and STEP round trips.

- Import finite STEP parabolas and hyperbolas as exact quadratic polynomial/rational curves with normalized parameter ranges. Preserve endpoints, tangents, orientation and swept geometry; reject non-finite or degenerate ranges. Correct the STEP edge parser that constructed hyperbolas for parabolas, prefer analytic conic point inversion, and remove periodic wrapping from hyperbolic edge trims. Regression coverage includes 2D/3D STEP edges, tiny spans, transformed/reversed arcs and closed prism/STEP volume checks.

- Preserve requested curve-division accuracy through affine scaling, shear and singular projections. Bound the complete linear transform instead of only its orthogonalized diagonal, and accept positive finite local sampling tolerances below the global modeling tolerance. Scaled parabolas, hyperbolas and splines no longer panic during STEP preprocessing; sheared 2D/3D circles meet world-space chord checks and reversed divisions retain their ordering.

- Extend procedural fillet STEP fitting to cover curved end trims beyond the nominal contact range. Normalize parameters before measuring the trim, retain the requested fitting tolerance and preserve topology/input geometry. Quarter-cone regressions check exact radius/normals, independent volume, transformed/reversed selections, bounded surface coverage and closed STEP round trips.

- Recover revolution angles with signed `atan2`, preserving point-search accuracy near the periodic seam and opposite meridian. Exact spherical boundary curves no longer fail inclusion from inverse-cosine cancellation; regressions cover small angular offsets, multiple radii, shifted curve domains, reversed orientations and rigid transforms.

- Allow a planar-ended fillet radius to exceed its straight spine length when the trimmed patch fits the convex body. Validate the positive-weight rational control hull against every input plane instead of requiring the entire rolling ball to fit between end planes. Thin prisms with perpendicular/oblique caps retain exact radius, normals, volume, history, closed meshes and STEP, including rigid transforms and immutable oversized rejection.

- Validate revolved-surface boundaries in the stored surface coordinate system, preserving valid translated, rotated, scaled and sheared geometry and rejecting singular transforms and wrong-frame curves. Keep fillet and chamfer contact parameters continuous across periodic seams, including full-turn fillet fitting. Cone-rim regressions cover analytic/NURBS supports, both draft directions, reversed wires, rigid transforms and cavity orientation with independent dimensions, volume, closed meshes, history and STEP.

- Retry procedural STEP boundary fits that fail final geometric validation using finer initial intervals and tighter point fitting error. Preserve the original maximum dyadic depth of 16 and final export tolerance. A manufactured interior bulge and reversed NURBS cone-rim fillets now export successfully without relaxing the fitting check.

- Support exact spherical fillet corners at convex vertices with four or more selected edges when all inward-offset support planes share a center. Check every plane before accepting the center. Four-, five-, six- and eight-edge pyramids have independent analytic-volume, G1 contact, topology, closed mesh, transform, selection-order, STEP and downstream Boolean regressions; incompatible offsets and excessive radii preserve the input on failure. General asymmetric and partially selected junctions remain outside this construction.

- Verify existing square-pyramid chamfers with one through four selected ridges at the apex. Replace the outdated unsupported-chamfer expectation with independent setback planes, analytic volumes, convexity, history, transformed/reversed selections and STEP round trips; retain the unsupported four-edge fillet diagnostic. Construction behavior and diagnostic codes are unchanged.

- Normalize longitudinal fillet parameters during STEP fitting, so short and shifted domains can export at the requested geometric tolerance. `ApproxFilletSurface::try_vknot_normalize` preserves the geometry and rejects invalid knot ranges without mutation. The former no-panic regression now requires successful, closed STEP round trips with analytic volume and sampled surface accuracy at parameter scales `1e-9` and `1e9`, including rigid transforms and model scaling. See `truck-benchmarks/results/2026-10-10-fillet-parameter-domains/REPORT.md` for validation and export timings.

- Validate dense planar trim loops with conservative projected segment bounds and cached point projection. Sampling, crossing, containment and clearance predicates are retained; differential tests compare them with the exhaustive validator. This removes the tube-shell workflow's 30-second timeout; measurements and validation are recorded in `truck-benchmarks/results/2026-10-10-planar-validation/REPORT.md`.

- Breaking: `shell`, `try_shell` and `try_shell_outward` emit separate opening rims and connected boundary shells instead of treating disconnected regions as one face. Face counts and order can change. Use the new `try_shell_with_history` result's outer/inner `(output, source)` face IDs for correspondence; PiezaCAD's `cad-core/src/kernel/shell.rs` is migrated. Annular/perforated openings and separated pocket cups are checked inward/outward for exact volume, topology, closed meshes, STEP and persistent names. The pocket regression now requires two physical components and validates each separately, retaining its original total-volume check.

- Export rolling fillets on exact NURBS cylinders to STEP when the uniform surface fit cannot meet tolerance. A bounded fallback retains source contact knots and checks each fitted knot span as well as the global sampling grid. Regressions compare analytic, exact NURBS and degree-elevated/reparameterized supports, including radius, surface normals, unequal chamfer distances, volume, closed meshes, immutable inputs and STEP round trips. The fallback retains the original 193-control-point fitting budget; fillet domains below the knot evaluator's resolution return `None` instead of panicking.

- Keep along-wire fillet contact intersections within both trimmed curve domains, damp divergent Newton steps and retry from a sampled seed when endpoint tangents are parallel. Adjacent single-edge rounds now form valid miters on analytic, cubic B-spline and weighted NURBS edges instead of failing or panicking in an intersection-curve evaluation. Regressions cover exact radius and volume, surface normals, closed tessellation, transforms, scale, reversed wires, immutable inputs and STEP round trips; collapsed rolling contacts remain rejected.

- Recognize planar B-spline and positive-weight NURBS control nets in straight-edge fillet/chamfer construction. Drafted rim blends now work on equivalent spline representations, including cavity boundaries, while retaining their support surfaces and planar trim checks. Regressions cover both draft directions, two-edge and closed rims, exact volume, contact radius/tangency, transforms, scaling, selection order, immutable rejection and STEP round trips.

- Add a reproducible fillet/chamfer feature parity audit against OCCT V7_9_3: 50 capability assessments and one implementation reference, all dedicated suite entries and related regressions, with source evidence, fixture dependencies and an offline searchable catalog. Assess geometric results and modeling behavior independently of API or implementation choices; measured geometry comparisons remain unverified.

- Reuse predicted surface parameters when checking sampled curve inclusion, including fillet boundaries. Keep all 33 samples per edge and validate finite parameters, parameter ranges and geometric residuals before accepting a seeded solve; fall back to the existing global search on failure or across seams.
- Extend analytic through-hole subtraction to batches of disjoint parallel cylindrical cutters. Verify complete outward cutter shells and separation, collect all openings before rebuilding the cap faces, and preserve unaffected faces and material-removal reporting. Unsupported or ambiguous batches use the general Boolean solver.
- Subtract isolated cylindrical through-holes analytically from single prismatic modeling bodies. Check disk clearance and material winding, reuse exact plane/cylinder sections, and retain every unaffected face. Native circular extrusions and line/circle cap boundaries are supported; contacts, overlapping or blind cuts, cavities, multiple target shells and unsupported geometry use the existing Boolean solver. Regressions cover transformed sequences, reversed axes, concave outlines, thin walls, STEP export and subsequent general cuts.
- Breaking: `subtract`, `subtract_with_effect`, `try_subtract` and `try_subtract_with_effect` now require `'static` curve and surface types so modeling solids can use analytic subtraction. Generic wrappers must add `C: 'static, S: 'static`; borrowed geometry must become owned. Borrowing the solid itself is unchanged. PiezaCAD's calls in `cad-core/src/kernel/evaluation.rs` use owned modeling types and need no changes.

- Preserve collapsed tessellation trim loops by subdividing the original curve parameters locally, independently of chord tolerance. Only affected shared edges and their incident faces are resampled; unrelated boundaries retain their mesh. Planar trims never fall back to the full surface domain. Arc/chord faces, spline lenses and tiny holes are covered at coarse tolerances, across transforms and serial, parallel and compressed tessellation. Invalid or unresolvable trims remain missing faces reported by the existing diagnostics, with bounded recovery work.

- Reinforce stepped rib joints with exact concave cylindrical fillets ending on planar caps. Parallel rounds can meet tangentially and consume the intervening planar face. Additive construction retains face ancestry through Boolean trimming; regressions cover split caps, rigid transforms, selection order, oversized radii, closed meshes, analytic volume and STEP round trips.

- Compose fillets and chamfers across topology changes. Modeling tangent-rim chamfers now consume smaller convex cylindrical rounds using exact cone tips and planar ridges, including closed rims, mixed radii, reversed wires and unequal distances. Planar fillets trim single-edge terminations across multiple end faces, preserving spherical three-edge corners elsewhere in the same selection. Regressions check both feature orders, analytic volumes, closed tessellation, STEP round trips, transformed parts and unchanged inputs on rejected sizes. The former radius-limit rejection tests now verify the newly supported solids while retaining invalid-parameter and collision checks.

- Tessellate surfaces that collapse to a pole, such as a cone revolved to its apex, at the requested tolerance. A boundary run that stays at the pole now gets a vertex at each parameter division it crosses, so triangles fanning into the pole keep their parameter-space winding, and triangles without area keep their winding instead of being turned by rounding noise. Before, every such face failed the winding check, and the whole shell was meshed seven more times down to 1/128 of the tolerance: a revolved lantern diffuser with two cone tips came to 549,712 triangles in 4.5 s per mesh and now comes to 3,364 in 38 ms, closed, within 0.04% of its exact volume.
- Fillet nonconvex planar solids at oblique corners: spherical three-edge corners and single-edge ends on oblique faces no longer require mutually perpendicular faces, so a vertical edge rounded together with the rims of an extruded outline that has a reflex vertex now succeeds. Toroidal corners, where rim rounds wrap a concave round, likewise accept walls at any angle as long as both are perpendicular to the rim's face; a single rim round ends exactly on the plane of the sharp wall. Corner centers are solved from the offset face planes. Two-edge miters keep their perpendicularity requirement. Regressions check analytic volume (numerically integrated for a wall-trimmed torus), closed meshes, STEP round trips, rigid transforms, reversed selections and rejection of overlapping rounds.
- Repair everyday cut-plate workflows: classify faces individually when Boolean intersections run along smooth seams, preserving through holes and counterbores centered on plate edges and corners. Re-intersect planar/cylindrical pocket and notch shell joins, and retain the orientation of offset revolved surfaces.
- Construct exact oblique plane/cylinder and plane/cone sections for local edits. Preserve trimmed conic domains and choose the nearby intersection branch; move periodic surface seams away from trimmed faces so equivalent drafted and revolved tubes shell and blend consistently.
- Preserve split collinear blend selections and shared vertices when a corner contact consumes an edge. Open tangent chamfers trim their terminating faces. Fillet contact searches limit Newton steps, and tangent end contacts select the branch entering the retained face.
- Breaking: `sweep_along_wire` and `sweep_wire_along_wire` now accept corners in open line-only paths and construct shared bisector miters, instead of returning `PathNotSmooth`. Callers need no signature changes; tests that assumed every corner was unsupported should instead verify the resulting solid. Gaps, reversals, collapsed miters and unsupported curved/closed-path corners still return errors. The existing corner test now checks analytic volume and closed geometry while retaining invalid-path checks.

- Reuse rational Bezier cross-sections during approximate fillet surface point searches. Preserve the original sampling grid, seed selection and refinement while avoiding repeated support-surface evaluations. The rolling-fillet benchmark improves from 191 ms to 15.69 ms; the application's threaded box rebuild improves from 17.064 s to 8.128 s (see the 2026-09-20 benchmark report).

- Add `truck_shapeops::thread::thread_groove` for single-start internal/external,
  right/left-handed 60-degree helical B-rep cutters with validated pitch, depth,
  turn count, and sampled helix accuracy. Exact rational radial sections preserve
  cylindrical contacts; cutters participate in ordinary booleans and STEP export.
- Tessellation anchors sampled edge endpoints to their shared topology vertices,
  closing numerical seams at fitted intersections in both ordinary and compressed solids.
- Preserve exact rational plane sections and constant-parameter sections of ruled
  NURBS during boolean intersection conversion. This avoids oscillating fitted
  boundaries on helical flanks and allows closed fine meshes and STEP round trips.


- Accept near-limit all-edge fillets and miter chamfers on boxes without discarding their tiny remaining faces. Stop surface inversion on an exact physical residual, distinguish half-space roundoff from modeling tolerance, retain small tessellation triangles, and budget sphere chord error across both parameters. STEP export retains exact circular arcs and aligns spherical octant parameters to their boundaries. Regressions cover analytic volume, closed meshes, rigid transforms, reversed selections, unchanged input, and strict FreeCAD STEP validation through the consumer's test script.

- Support straight plane/cylinder lips and connected channel rims in both fillet and chamfer, including unequal chamfer distances. Preserve analytic supports, traverse adjacent end-face patches, and join blend surfaces with exact conic projections and cylindrical miters; tangent contacts and selection ordering remain stable under rigid transforms and scale changes. Regressions check independent section/volume expectations, closed meshes, STEP round trips, and unchanged input on rejected sizes.

- Validate exact cylindrical extrusion boundaries through analytic cylinder parameters while retaining knot-span sampling, physical-space tolerance and finite-domain checks. This avoids false geometry failures on small or transformed conic strips and rejects curves whose initial endpoint lies outside the extrusion. Clamp analytic angular endpoint roundoff only when the evaluated point remains within geometric tolerance.

- Keep Boolean intersection samples along one face-boundary edge inside a single edge, while retaining boundary crossings, contacts and topological endpoints. Triangle intersections now recognize seam endpoints within geometric tolerance before rejecting same-side segments, so adjoining patches report the complete seam despite roundoff. Circular channel cuts no longer turn mesh samples into extra rim edges and vertices; regressions cover face order, exact volume, closed meshes and the application's later fillet references.

- Correct odd derivatives of reversed `Processor` curves. Fillets on Boolean-created hole rims now retain consistent exact surfaces and outward normals. Regressions pair Boolean and extruded holes, through and blind cuts, reversed wires, analytic volumes, closed meshes, STEP, upstream edits and saved documents.
- Support oblique planar fillet ends and convex/concave two-edge fillet transitions; construct exact elliptical trims and toroidal patches while preserving the remaining sharp edge. Mixed two-edge chamfers with different end contacts now use a shared triangular transition, including unequal distances and transitions at both ends.
- Keep tessellation grid points out of narrow curved-boundary regions where a UV chord and its spatial chord disagree about sidedness. Boundary sampling and surface normals remain unchanged; regressions require closed, consistently oriented meshes for the affected fillets.
- Support planar concave shelling, including inward/outward and open/closed L- and U-shaped sections. Validate offset loops before constructing openings so collapsed walls still fail without changing the input.
- Recognize exact rational quadratic cylindrical strips and offset them without fitting approximate geometry. Preserve angular and height domains when rebuilding cylindrical boundaries, and intersect tangent plane/cylinder/cone neighborhoods analytically. Rounded box and L-section shelling and drafting now compose after vertical-edge fillets.
- Breaking: `try_draft` now propagates to connected tangent planar/cylindrical walls parallel to the pull direction. Such walls previously remained fixed, causing valid rounded-wall drafts to fail. Non-tangent joins stop propagation; callers retain the same selected-face API and no signature migration is required.
- Correct cone angular domains and trimming of reversed surface-intersection curves in annular drafts. Assign Boolean hole loops to their innermost containing exterior; annular cuts now preserve central shaft material with both extruded and revolved tools.
- Export affine-transformed circles as exact ellipses using principal axes, including nonorthogonal transforms used by planar extrusion limits. Tests cover circle, ellipse and holed-profile STEP round trips.
- Count each closed-wire vertex once when aligning loft sections. A repeated closure vertex biased the correspondence cost and could reverse a translated small circular section; shifted, reversed and rotated sections now retain their intended winding.
- Refine shared shell edge sampling when coarse spatial triangles reverse their parameter-space winding. At most seven tolerance halvings preserve shared boundaries across serial, parallel and compressed tessellation paths. Narrow curved loft walls now remain closed at ordinary display tolerances; meshes with consistent winding retain their first-pass tessellation.
- Preserve UV/XYZ correspondence when a boundary crosses a surface pole, and discard singular projection hints before searching the next point. Revolved sphere strips now tessellate consistently without jumping to a reflected meridian; tangent sphere-in-bore Booleans remain valid under adaptive tessellation.
- Breaking: blend APIs now return `BlendConstructionFailed` at `validate_geometry` if generated or modified boundaries do not lie on their surfaces, instead of accepting inconsistent geometry. Newly supported planar concave shell offsets can return `OutsideNeighbour` at `validate_offset_boundaries` when walls collapse, where such input previously returned `ConcaveEdge`. Callers should display the supplied diagnostic; no signature changes are required.

- Share straight-edge construction between fillet and chamfer for planar support faces with curved terminations. Intersect exact blend and end surfaces, trim or extend adjacent straight rulings, and extend cylindrical parameter domains without changing their geometry. Regressions cover blind circular channels, unequal distances, rigid transforms, extruded/revolved cylinders, immutable inputs, analytic section-integral volumes, closed tessellation and STEP round trips.
- Breaking: `try_chamfer_solid_edge` and `try_fillet_solid_edges` can return `OutsideNeighbour` for excessive sizes at newly supported curved terminations, instead of `BlendConstructionFailed` or an unsupported-geometry diagnostic. Callers should display the supplied diagnostic; no signature changes are required.

- Extend `try_fillet_solid_edges` / `fillet_solid_edges` to local orthogonal planar neighborhoods on nonconvex bodies, preserving unrelated curved faces, exact boundary curves and holes. Join two convex rounds and one concave round with an exact toroidal patch tangent to all four neighboring faces. Support isolated edges, same-sense two-edge miters, spherical corners and both ends of a selected edge. Share boundary validation with chamfer; keep the existing generic convex construction. Tests cover the captured app model, analytic volumes, tangency, closed tessellation, STEP round trips, selection order, transforms, cavities, collisions and immutable inputs.
- Breaking: oversized selections in the newly supported nonconvex fillet neighborhoods return `OutsideNeighbour` from `try_fillet_solid_edges`, where the previous implementation rejected the body with `UnsupportedGeometry` or `NonPlanarFace`. Callers should display the supplied diagnostic; the app already does so.

- Mixed three-edge chamfer corners with one concave edge and matching setbacks on the common face now include a planar transition above the inside bevel, instead of a V-shaped triple-plane junction. The construction uses local support planes, handles different face depths and both ends of an edge, and preserves selection-order invariance. Unequal common-face setbacks retain the existing three-plane miter. Regressions check transition vertices, analytical volume, closed tessellation, rigid transforms and STEP round trips; the application corpus retains the reported 3 mm model with its circular cut.

- Breaking: planar coplanar seams now return `BlendConstructionFailed` from `try_chamfer_solid_edges` and `try_chamfer_solid_edge` instead of the former `ConcaveEdge` rejection. Sharp concave selections are supported; the application continues to display the returned diagnostic.

- Enable concave straight-edge chamfers in the shared planar construction, including separate distances, oblique support faces and cavity corners. Reject coplanar seams before the generic single-edge fallback can construct a zero-angle strip. Replace the concave-edge rejection regression with exact-volume, topology and STEP checks; retain size/collision guards and fillet restrictions. A downstream Boolean failure on the unchanged rotated bracket is recorded by a paired control instead of attributed to chamfer construction.

- Construct chamfer junctions from local supporting planes on nonconvex and mixed-surface bodies, preserving unrelated curves and holes. Support isolated inset edges, two-/three-edge corners and separate face distances through `try_chamfer_solid_edges_with_distances`. The single-edge API uses the same planar construction. Reject collapsed boundaries and contacts crossing or touching holes. Regressions cover distances, order, transforms, exact volumes, face history, downstream booleans and STEP round trips.
- Breaking: `try_chamfer_solid_edge` now preserves `OutsideNeighbour` from planar construction instead of falling through to a generic `BlendConstructionFailed`. Callers matching failed planar chamfers should handle `OutsideNeighbour`; the app displays the supplied diagnostic. The sequential-corner regression retains failure and immutability checks with the more specific code.

- STEP preparation retains exact circular intersections of perpendicular planes and cylinders instead of fitting splines. This removes OpenCASCADE curve-on-surface errors on the application's counterbored part while preserving its vertices, topology and analytic surfaces.

- Preserve smooth seam intersections in Boolean cuts, reusing their exact boundary edges. Corner-centered holes now divide the adjoining box walls. Project exact curve points onto coincident surfaces before Newton refinement, allowing a revolved sphere to cut an equal-radius blind bore. Both application-derived regressions pass topology, closed-mesh and analytic-volume checks.

- Add `sew_shell` for tolerance-bounded vertex and opposite boundary-edge welding. It preserves surface geometry and open boundaries; closed analytic shells can use `local::replace_surfaces` to reconstruct consistent intersections after sewing. Tests cover a near-coincident seam, immutable inputs, tolerance limits, and an unrepaired missing face.
- Escape apostrophes and reverse solidi in STEP assembly product and occurrence labels. Protect escaped string characters during ruststep 0.4 parsing and restore their original labels after parsing. Quoted labels, backslashes, comments and shared assembly geometry round-trip.


- `builder::sweep_along_wire_fixed` translates planar profiles along exact NURBS paths without rotating their normals, with closed-solid and section/volume regressions. Paths must advance along the profile normal; sampled folds are rejected.
- Breaking: `truck_modeling::errors::Error` adds `InvalidSweepTolerance` and `FixedSweepFold`. Exhaustive Rust matches must handle these variants; the CAD adapter uses the error display and requires no migration.

- Circle subdivision accepts positive local chord tolerances below 1e-6, fixing STEP import of scaled analytic circles; stable half-angle evaluation preserves the requested chord error.

- Breaking: `local::parameter_domain` now derives plane domains from trimmed face loops instead of the plane basis unit square. Its signature is unchanged; callers depending on the old unit-square values should supply explicit domains. This fixes drafting larger parts whose new unit-length plane bases placed intersections outside the artificial search range. The app has no direct calls; its Draft adapter uses the corrected reconstruction.

- Add `local::try_shell_outward` for convex plane/cylinder/cone solids. The original body becomes the cavity, kept surfaces grow outward, and opening planes stay fixed. Positive thickness and the existing inward API keep their contracts. Box and cylinder regressions check closed topology, tessellation, analytic volume and unchanged input.

- Accelerate revolution searches using the meridian solver for similarity transforms and an exact inverse for axial-line cylinders. Keep the grid fallback for other transforms and range hints. Reuse triangle inverses and projected bounds during hidden-line classification, and avoid Rayon scheduling when tessellating with one worker. Add a reproducible FreeCAD feature comparison and STEP file benchmarks. See `truck-benchmarks/results/2026-09-12/REPORT.md` for measured medians, correctness checks and limitations. No public API or production tolerance changes.

- Speed up boolean face division without changing results. Division divided every new cut edge's exact intersection curve again, although those samples only decide which loops bound which face; it now follows the intersection points the edge's leading polyline already holds, between the edge's vertices. `Shell::extract_boundaries` no longer rescans the shell's vertices for every boundary wire, and grouping undecided faces looks edges up in sets. Medians of two alternating runs with one Rayon worker: batch subtraction 41–43% faster (100 holes: 111.6 to 65.4 ms), sequential subtraction of 10, 30 and 100 holes 22%, 11% and 5% (1.252 to 1.188 s), NURBS cylinder intersection 20–55%, cylinder union and intersection 8–40%; the R7 NURBS cut drops from 29.2 to 18.4 ms. In the stage diagnostic at 100 holes, division drops from 49.3 to 4.4 ms in one boolean and from 107.7 to 38.4 ms cut one by one. The 18-case boolean dump is bytewise identical to the parent.

- Make `Shell::connected_components` deterministic. Faces sharing an edge form a component, every face appears once, and faces and components keep the shell's order (a component comes where its first face does). It used to follow the hash order of face addresses, so boolean results and sweeps changed face and shell order from run to run, and sequential booleans drifted by an ulp. A face without edges is now its own component instead of being dropped, and a face listed twice is kept twice.

- Speed up boolean interference and classification without changing results. The mesh collision sweep skips all pair work for triangles outside the other mesh's bounding box and no longer copies its active list per triangle; each interference-polyline vertex runs its tangency tests from one nearest-parameter search per surface instead of up to three; inside/outside ray casting reuses the per-shell meshes of the nesting check; `KnotVec::floor` binary-searches. Medians of two alternating runs with one Rayon worker: cylinder union and intersection 5–13% faster, NURBS cylinder intersection 3–10%, sequential subtraction of 30 and 100 holes 3–5% (1.297 s to 1.254 s), batch subtraction within 3%. In the stage diagnostic at 100 holes cut one by one, interference drops from 179 to 125 ms and classification from 13.2 to 1.4 ms. An order-independent comparison of 18 boolean results with the parent shows identical geometry, up to the 1-ulp run-to-run variation the parent already has.

- Breaking: `KnotVec::try_from`, `KnotVec::from_single_multi` and `KnotVec` deserialization reject knot vectors containing NaN with `Error::NotSortedVector` (`TRUCK_GEOMETRY_NOT_SORTED_VECTOR` now also covers NaN). They used to be accepted and evaluated to meaningless basis values; sorted knot vectors without NaN are unaffected. The app builds no knot vectors directly and STEP numbers cannot express NaN, so no migration is needed. This lets `KnotVec::floor` use a binary search.

- Replace upstream's README, the generated crate READMEs and upstream's release notes with `AGENTS.md` and a README for this fork, and remove `readme-generator`.

- Divide affine B-spline and NURBS rulings only along their nonlinear boundary curves, and seed each intersection-curve sample from the previous one instead of a presearch grid (R7). This makes exact extruded-surface booleans interactive without changing geometry or tolerance: the reference NURBS cut drops from a 106.8 ms to a 29.7 ms median. A seeded projection is accepted only if it lands on the sample, stays inside both surfaces' ranges, and is named by its own parameters; otherwise the unseeded search still runs, so results at periodic seams and near-singular solves are unchanged.

- Support two-edge fillets at orthogonal convex corners with exact cylindrical miter joins, and add `chamfer_solid_edges` / `try_chamfer_solid_edges` for equal-distance planar corner chamfers (R11). Preserve unselected edges, return face history, and distinguish unsupported junctions from sizes that do not fit. Regressions cover selection order, rigid transforms, analytical volumes, booleans through the corner, and prepared STEP round trips.

- Make rolling-ball fillet approximation propagate failed adaptive contact solves and singular tangent frames without panicking (R10). Reject folded contact offsets and document the unsupported equal-radius sequential rim case; preserve smaller-radius sequential blends and face history.

- Fix fine revolution meshes (R9): measure interior refinement against triangle planes so flat polar caps stay compact and closed. Weld attribute components directly from spatial buckets without storing a quadratic graph of equal normals, preserving the strict tolerance and transitive connections.

- Fix coplanar split-cut booleans by classifying overlap after all face cuts. Process each solid's full oriented boundary set, preserving disconnected bodies, cavities and nested islands regardless of shell order. Add `solid_components` for exterior/cavity grouping before STEP export and `subtract` for empty-safe subtraction. Reject detected invalid nesting, invalid result topology, invalid tolerances and unrepresentable whole-space results with `None`.

- Point the resources submodule at its published commit and keep the STEP fixture provenance in truck-stepio, fixing fresh dependency fetches.

- Reuse intersection-curve parameter divisions across unchanged clones and boolean calls, reducing the 100-hole plate benchmark from 81.0 s to 11.3 s with identical geometry.

- Add `fillet_edges` for convex planar shells, joining equal-radius straight-edge fillets with exact spherical corners where three edges meet.

- Support sampled tangent-crossing boolean branches and boundary contacts: Steinmetz intersection and union, sphere-in-bore subtraction and rod-in-slot subtraction.

- Reject detected second-order tangent crossings before boolean curve lifting, so the tested Steinmetz operations return `None` instead of panicking; record the four-branch loops-store limitation.
- Record boolean failures at tangent crossings with analytic-volume tests for Steinmetz intersection and union, a sphere in an equal-radius bore and a rod in an equal-width slot.

- Add silhouettes to `truck-hlr`: the outlines of curved faces, traced on their tessellation and exact for cylinders, cones and spheres, drawn and classified like edges, with pieces on a grazed face decided by how it bends; the curve division of a `Processor` in `truck-geometry` accepts a singular transform, an ellipse seen edge-on.
- Add `truck-hlr`: hidden-line projection of a solid onto a plane, its edges as `truck-drafting` curves split at their crossings and classified visible or hidden.
- Add `local::thicken` to `truck-shapeops`: a planar shell made into a slab of a thickness.
- Add `local::shell` to `truck-shapeops`: a convex-edged solid hollowed inward to walls of a thickness, with chosen faces opened.
- Let `local::move_faces` in `truck-shapeops` re-intersect the moved surfaces when the faces cannot move rigidly, and add `local::offset_faces`.
- Add `Surface::offset` to `truck-modeling`: planes, extruded circles and revolved lines and circles offset within their own kind, so cylinders, cones, spheres and tori stay exact.
- Add `local::draft` to `truck-shapeops`: planar and cylindrical faces tilted about a neutral plane, re-intersected with their neighbours.
- Let `local::replace_surfaces` in `truck-shapeops` take cylinders and cones as neighbours, keeping the curves of edges between unreplaced faces; fix the exact plane-against-revolved-surface intersection, whose angle is the second parameter.
- Add `local::delete_face` to `truck-shapeops`: a fillet or chamfer face between planes removed and the sharp edge restored.
- Add `local::replace_surfaces` to `truck-shapeops`: faces given new surfaces and re-intersected with their neighbours, for planes.
- Add `local::intersect_surfaces` and `parameter_domain` to `truck-shapeops`: the curves where two surfaces meet, exact for planes against planes, cylinders and cones; `truck-shapeops` now depends on `truck-modeling`.
- Add `local::move_faces` to `truck-shapeops`, moving a group of faces such as a hole through a plate rigidly along its neighbours.
- Follow spline path edges in `builder::sweep_along_wire` by rotation-minimising frames and a loft through the profile copies; the sweep takes the tolerance of that division.
- Add `builder::sweep_along_wire` and `sweep_wire_along_wire` to `truck-modeling`: a profile carried along a tangent-continuous path of lines and circular arcs, exact.
- Add `builder::try_loft_shell`, `try_loft` and `align_sections` to `truck-modeling`: a NURBS skin through aligned sections whose iso-curves are the sections themselves.
- Let `fillet_along_wire` in `truck-shapeops` take a radius that varies along the chain, as any `ScalarFunctionD1` of the wire parameter.
- Report the faces, edges and vertices the STEP reader of `truck-stepio` leaves out, with the entity that caused it, instead of dropping them silently.
- Add `Table::try_from_step` and `Table::unsupported` to `truck-stepio`, reporting why a file is not STEP, which records failed and which entity types are not implemented.
- Add an ignored benchmark of set operations on a plate with holes to `truck-shapeops`, reporting wall time per stage.
- Document what the `tol` of `and` and `or` in `truck-shapeops` controls, and test that the result does not depend on it.
- Write revolved cylinders, cones, spheres, tori and flat ends of `truck-modeling` as the elementary STEP surfaces, with the right `same_sense`.
- Fix parameter searches on an inverted `Processor` surface reading the hint in the wrong parameter order.
- Add `Surface::elementary` to `truck-modeling`, recognising planes, cylinders, cones, spheres and tori with their parameters.
- Add `try_mapped` to `CompressedShell` and `CompressedSolid`.
- Convert curves and surfaces read from STEP into the `truck-modeling` enums, keeping conics and elementary surfaces exact.
- Read the 3D curve of a STEP `SURFACE_CURVE` even when a pcurve is its master representation.
- Write swept circles of `truck-modeling` as `CYLINDRICAL_SURFACE` in STEP output.
- Add `Surface::Extruded` to `truck-modeling`, so `tsweep` keeps swept circles and arcs exact.
- Add `Curve::Conic` to `truck-modeling`, so `builder::circle_arc` keeps circles and arcs exact.
- Fix parameter searches on `TrimmedCurve` and `Processor` answering outside the trimmed range of a periodic curve.
- Support set operations between solids with coincident faces, such as stacked boxes and flush pockets.
- Support set operations between solids whose faces only touch along a curve or an edge.
- Fix set operations dropping whole faces of an inverted operand.
- Fix intersection-curve edges of set operations wiggling and failing to project near cylinder seams.
- Classify leftover face pieces of set operations from an interior point, and skip face pairs with disjoint bounding boxes.
- Allow `fillet_along_wire` to end at vertices with more than three faces.
- Add `fillet_along_wire` to `truck-shapeops`.
- Remove the unfinished multi-edge fillet prototype from `truck-shapeops`.
- Add `simple_chamfer` and `chamfer_with_side` to `truck-shapeops`.
- Fix `fillet_with_side` for side faces with inverted orientation.
- Add a geometric test harness to `truck-shapeops` and boolean tests for tangent cases.
