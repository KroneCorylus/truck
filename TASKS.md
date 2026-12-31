# Open work

The single list of open kernel work and how to split it across agents. Read
[AGENTS.md](AGENTS.md) first. Its rules take precedence. Reviewed 2026-12-31.

The kernel's one consumer is the app at `../PiezaCAD`; its open work is in
[../PiezaCAD/TASKS.md](../PiezaCAD/TASKS.md). The long-running kernel program is
OCCT-level fillet/chamfer capability (dimensions, validity, editing behaviour, latency),
scoped by the OCCT V7_9_3 inventory in
[audits/fillet-chamfer/coverage.json](audits/fillet-chamfer/coverage.json). Case keys are
`native case/capture`; the capture is `001` unless shown.

Use the [exact-knot capture](audits/fillet-chamfer/capture/2026-10-24-exact-knots/REPORT.md)
as the replay baseline. A limited comparison requires valid output and sampled
two-way distance ≤ 0.001. It gives no global error bound.

## Streams

Each stream owns the files listed and can run in parallel with the others.

### A. Chamfer corners

Owns `truck-shapeops/src/fillet/chamfer_miter.rs`, `chamfer_spline_network.rs`,
`chamfer_edges.rs` and `chamfer_extrusion.rs`.
Follow OCCT's [corner construction](audits/fillet-chamfer/probes/chamfer_corners.cpp).
Genuine ties require an explicit `ChamferCornerPreference`. The replay supplies none, so
`chamfer/{dist_angle,dist_dist}_complex/A5` and `chamfer/equal_dist_complex/{A6,A8,A9}` are
rejected there. Preserve the `chosen>2`, `unequal_triangle_relations` and A6 preference checks.

1. Follow up the spline networks of `chamfer/equal_dist_complex/C1`. A later chamfer that
   crosses the C1 joints of a large split bevel can still fail in `find_contact`. Cover
   supports with many spline spans and fillets beside the bevels. The failed C1 comparison
   is a separate question for stream G.
2. Extend C2 to elliptic procedural fillers and independently varying slopes
   (quartics). See `target/c2-unequal-validation-20261105/`.
3. Extend `validate_clearance`, which only finds faces that cross a bevel and share no
   vertex with it. A cavity wholly inside the removed corner is accepted and its shell is
   left outside the body: block (0, 0, 0)–(4, 3.6, 3), cavity (1, 3.3, 2.7)–(3, 3.5, 2.9),
   chamfer 1 on the edge y = 3.6, z = 3. Faces that share a vertex with the bevel are
   unchecked; no failing case is known.

### B. Fillet junctions on curved supports

Owns `truck-shapeops/src/fillet/planar_fillet.rs`, `planar.rs`, `g4.rs`,
`cone.rs` and `cone_section.rs`.

1. **F9 classifier.** OCCT puts 28 witnesses on the wrong side of the imported solid on the
   archived chart, because its face classifier applies 1e-7 in raw UV
   ([cause](audits/fillet-chamfer/oracles/f9_classifier_cause.py)). Truck classifies every
   witness correctly on [four chart scales](truck-shapeops/tests/f9_imported_classification.rs).
   `audits/fillet-chamfer/oracles/f9_classifier.py` still fails and must pass on both charts
   to close it. F9 native BREP fails exact BRepCheck; matched timing stays blocked.
2. **Remaining construction failures.** Start at the failing stage for each capture.
   - Input validation rejects `blend/simple/{H3,H5,I4,I8}` and `blend/tolblend_simple/D3`.
   - Chain or wire validation rejects `blend/tolblend_simple/D5` and
     `bugs/modalg_7/bug30940_{2,4,5,6}`.
   - Check local construction in `blend/simple/H9`, surface approximation in
     `blend/simple/X1/002`, blend construction in `bugs/modalg_5/bug25657_1` and
     face trimming in `blend/complex/G9/002`.
3. F5 follow-up, only once a failing case exists: the extrusion branch samples blend
   orientation at chart point (0.5, 0.5), outside the fitted domain on short bodies.
4. **Round rim panic.** A fillet selection that includes a round rim can fail the debug
   assertion on `duv0` in `truck-geometry/src/decorators/rbf_surface/algo.rs:945`. It is
   intermittent, 20 of 2,400 random selections, and older than the current changes. Pieza
   reports a failed feature. Return a diagnostic, and check what builds without debug
   assertions produce.
5. **Fillet clearance.** Fillets do not check for faces away from the round. On the block
   (0, 0, 0)–(4, 3.6, 3), radius 1.5 on the edge y = 3.6, z = 3 is accepted although it cuts
   into the cavity (1, 2, 2)–(3, 3.4, 2.9).
6. **Unresolved boundaries.** `planar::sample_wire` still panics on an intersection curve
   without a point at some parameter in `continued_support.rs`. Found by reading the code;
   no failing input is known.

Preserve `tests/extrusion_remote_junction.rs`, `quartic_remote_junction.rs` and the G2/G4/G6/G8
oracles. G2/G6 native comparisons remain failed.

### C. Unequal radii at a junction

Owns `truck-shapeops/src/fillet/unequal_network.rs`, `unequal_box.rs`, `unequal_apex.rs`,
`planar_edge.rs` and `edges.rs`.
Shares `fillet/modeling.rs` with B.

1. Resolve `UnsupportedTopology` in `blend/complex/D2` from the
   [nine-case capture](audits/fillet-chamfer/capture/2026-10-24-nine-case-cohort/REPORT.md).
   A concave radius-10 edge meets a convex radius-5 rim at two vertices. Solve
   the taper to zero and account for the extra seam in the STEP input (F04).
2. Compare the four-edge corner patch of `blend/tolblend_simple/A2` with OCCT's. The solid
   passes the sampled
   [contact, tangency and convexity checks](truck-shapeops/tests/four_edge_apex.rs)
   but its largest sampled distance to OCCT is 0.0397, above 0.001. Preserve the
   requested radii.
3. Close the narrow four-edge corners that return `BlendConstructionFailed` although a
   convex patch exists: 71 of 2,382 sampled feasible corners. Of the 2,311 that build,
   2,309 were scored individually. The probe detected an extra patch in the other two,
   so they are unverified, with no known defect. This pyramid fails at tolerance 1e-3:

   ```text
   base (z = 0, counterclockwise)              radius of the edge to the apex
   -33.32486146825464   -3.2875910514948714    0.8360348405461485
    27.109712401537685  -2.297836680693784     0.4671532572167876
    39.31829984971671   26.666304638273367     0.0802186842570718
   -33.69932911247566   13.777800736715298     1.251915391200837
   apex  -10.294122077101147  -17.443267867380516  380.54847575729997
   ```
4. Extend creases between two rounds of different radii. They are refused when the larger
   round consumes the other edge, when the edges are nearly parallel, and when the corner
   is so far from the origin that roundoff exceeds the crease's accuracy.

### E. STEP import and export

Owns `truck-stepio` and import code in `truck-modeling`.

- **Ellipse writer activation.** Default builds write ellipse arcs on cylinders with a
  portable fit, and G4 and G8 pass OCCT's exact check with it. The separate writer behind
  `ellipse-reviewed-glibc` stays off. It still needs the activation, runtime and external
  reviews of [its contract](truck-stepio/SUPPORTED-ELLIPSE.md), explicit authorization, its
  own whole-file G4/G8 check, and new source pins for `geometry.rs`, `topology.rs` and
  `mod.rs` in `truck-stepio/src/out/`. See `target/trimmed-conic-reader-20261106` and
  `target/ellipse-consumer-runtime-20261106`.
- **Direction lengths.** Cones, spheres, tori and planes are misplaced when the axis of
  their STEP placement is not a unit vector, or when a malformed reference direction is
  parallel to it. Cylinders are not. This was measured on single surfaces; no STEP file from
  a user shows it. `truck-stepio/tests/large_placements.rs` covers large cylinders and planes
  only, so large cones, spheres and tori are unverified.
- **Malformed ellipse placements.** Optional: a reference direction almost parallel to the
  axis, on an ellipse with very unequal axes, can break an assumption of the conic reader.
- **Spindle-torus domes in OCCT.** OCCT misreads the STEP file of a full-turn dome whose
  tube crosses its axis: volume 3982 instead of 4564 for offset 4 and tube radius 10.
  Truck reads it back correctly (`truck-stepio/tests/crossing_tori.rs`). Write a face
  that both trim alike.

### F. Discrepancies (35 cases, analysis first)

Produce independent witnesses for the remaining cases and route each fix to the owning
stream. Use the [historical classification](audits/fillet-chamfer/notes/discrepancies.txt)
only for cases listed below. Of the 648 captures, 59 construct without passing the limited
comparison: these 35 and 24 under streams B (F9, G2, G6), C (A2) and G.

OCCT's classifier can keep a sample that lies off the trimmed face when it falls exactly on
the edge of the chart. Check a failing sample against the actual trim first.

- Resolve seven multi-span C1 differences. Check `chamfer/dist_angle_sequence/C1/003`
  and `chamfer/{dist_dist,equal_dist}_sequence/C1` captures 003, 005 and 007.
  Compare each native fitted bevel with the normal sections on the original
  supports. Use `multi_span_rim_preserves_the_projected_setback_across_knots`
  as a witness for equal 003. At 88% of the edge, compare the two disputed
  STEP classifications with the winding number of the tessellated boundary.
  Keep the distance and angle contracts intact.
- The other eight chamfer cases are `chamfer/dist_angle/A2`,
  `chamfer/{dist_angle,dist_dist,equal_dist}_sequence/C1/001` and
  `chamfer/dist_angle_sequence/{A6,A8}` captures 005 and 006.
- The 20 blend cases are `blend/simple/{C2,C6,C8,D1,D9,E4,E6,E8,F3,F5,G1,G5,H4,H7,J6,J8,K2,K3,K4}`
  and `blend/tolblend_simple/A1`.

### G. Decisions for the user

- Decide which shell and open-surface tasks are in scope. There are
  [88 original captures](audits/fillet-chamfer/notes/no-solid-scope.json) and
  [eight additional captures](audits/fillet-chamfer/capture/2026-10-24-nine-case-cohort/REPORT.md)
  without a solid, including `blend/simple/{Q9,R1,R2,R3,R5,R6,U9,V7}`.
- Decide how to count cases where Truck matches an independent calculation and
  OCCT disagrees. These include F5, the [local H1 checks](audits/fillet-chamfer/oracles/h1_local_witness.sh),
  the [14 cone chamfers](truck-shapeops/tests/fixtures/chamfer-cone-setbacks/)
  and the [cylinder corner tests](truck-shapeops/tests/chamfer_curved_network.rs)
  for `chamfer/dist_angle_complex/{A6,A8}`. They also include
  `chamfer/equal_dist_complex/C1` (0.00585 from OCCT, which misses the setbacks on multi-span
  edges; see the [volume oracle](audits/fillet-chamfer/oracles/spline_network_volume.py))
  and `bugs/modalg_4/bug828` (0.168, on two OCCT corner patches that leave the
  [exact sphere](truck-shapeops/tests/near_equal_corner_contacts.rs)).
  `bugs/moddata_1/bug119` has no OCCT result to compare with; Truck builds it with its
  analytic volume. Keep the native comparison visible.
- Decide whether to activate `i2-reviewed-glibc` in place of the portable solver.
  The optional interval checks for quarter turns still require
  independent review of the error bounds, a reproducible build matching the
  bounds and compiled constants, review of renderer, hooks and signals, and
  explicit authorization. Recheck the shared geometry in `cone_section.rs`.
  See `target/combined-validation-20261107` and `target/i2-whole-boundary-validation-20261105`.
- Decide whether to activate `ellipse-reviewed-glibc` once its blockers clear.

### H. Capability families

Each row gives a remaining case from the capability inventory.

| ID | Family | Status | Next case |
| --- | --- | --- | --- |
| F02 | Variable radius along a tangent chain | partial | Compare the same physical radius law on unequal and split edges, accounting for per-edge parameterization and derivatives |
| F03 | Different radii meeting at a corner | partial | Tied largest radii such as 3, 3, 1; radius changes around tight arcs; curved supports; nearly parallel creases, D2, A2 and narrow four-edge corners (stream C) |
| F04 | Tapered radius reaching zero | partial | Finish the mixed convex and concave junctions in D2 (stream C) |
| F06 | Smoothness within and between blends | partial | Continuity in partially selected and asymmetric corners; two-edge fillet miters are creases |
| C04 | Constant-throat chamfers | unverified | Recreate `bug28828_8`, `bug28828_10`; throat along the edge |
| C05 | Constant throat with penetration | unverified | Recreate `bug28828_9`, `bug28828_11`, NURBS `bug28828_6` |
| C06 | Meaning of distance on curved supports | behavior difference | Radius-2 cylinder, chord setback 1, each convention measured |
| G02 | Plane/cone and drafted rims | partial | Oblique plane/cone intersections, varied cone angles toward apex/contact collapse |
| G03 | Cylinder/cylinder, sphere, torus, spline pairs | partial | Non-coaxial cylinder/spline pairs and the G9 trimming failure in stream B |
| G04 | Analytic versus NURBS representations | partial | Non-cylindrical curved support pairs and split faces across analytic/NURBS/STEP |
| G05 | Curved and closed spline spines | partial | Resolve G1 in stream F, check the closed shell in `bug30940_1` and the four chain failures in stream B |
| T01 | Tangent propagation across support changes | partial | Open contours; several neighboring supports within one original edge |
| T02 | Closed chains and periodic seams | partial | Toroidal seams through terminations; closed single-edge spline contours |
| T04 | Open shells and free-boundary terminations | partial | Two-face open shell ending at a free boundary (scope decision G) |
| J02 | Single blend ending across several faces | partial | Nonplanar multi-face caps, moved seams |
| J04 | Two-edge junction, nonorthogonal supports | partial | Nearly parallel or edge-consuming unequal radii (stream C), equal radii on unequal draft angles, multi-blend configurations |
| J05 | Mixed convex/concave corners | partial | Each concavity pattern, selected subset and oblique angle; the opposite mixed-pair fillet |
| J06 | Four or more blends at a vertex | partial | Fillets without a common spherical center and fillets on partially selected pyramid ridges |
| J07 | General curved multi-blend corners | partial | Cylinder/cone or spline supports at a multi-edge corner (streams A and B) |
| D01 | Contact collapse and singular tips | partial | Non-tangent junctions, very short contacts on curved supports |
| D02 | Disappearing support faces | partial | A third selected edge at the vanishing face, drafted faces, solids with cavities, and a fourth sequential round that closes the ring |
| D04 | Folded offsets and overlapping patches | partial | Radius growing through curvature and overlap limits: valid result or clear rejection |
| D05 | Contact crossing a trim loop or hole | partial | A hole or split boundary in the contact path, clearance across tolerance |
| D06 | Remote collisions and self-intersection | partial | Fillets that reach a remote wall or cavity (stream B), and a cavity wholly inside the material a chamfer removes (stream A) |
| N01 | Contacts near singularities | partial | Polar radius ratios, competing contact branches |
| N02 | Rapidly changing curvature | partial | Curvature spike between samples, long/short edge ratios, tight tolerance |
| N03 | Pcurve domains and seams | partial | Ellipsoidal polar projection branches |
| N04 | Almost tangent, nearly coplanar edges | partial | Dihedral angle swept across each threshold at several scales |
| W08 | Face-driven rolling ball, stopping faces | unverified | Face-pair fixture with an explicit stopping face |

F05 (fillet section representation) is reference only: act on it only after an observed
accuracy, STEP, modeling or performance failure.

### T. Tooling

1. The parked finite-facet mesher rewrite is on branch `f5-extrusion-candidate`
   (`6df3e1d7`). It changes existing replay meshes; revisit only as its own mesher change.
2. Original-scale F5 replay takes 11.4 s and 1.7 GB; it needs a benchmark median before any
   speed claim.
3. Resolve the Clippy warnings in `truck-shapeops/tests/curved_terminal_junctions.rs`,
   `delete_features.rs` and `spherical_corner_junctions.rs`.

## Other kernel work

- **OCCT fixture conversion.** Resolve 15 DRAW versus upstream area discrepancies
  in ZK5–ZL1 and `bopfuse_simple/ZP6`. Check singular shell topology in
  `bopcut_simple/{H9,ZE7,ZE8,ZE9,ZF1}` before assigning a genus. Separate
  checks are needed for face sewing and composite solids (`bcut_simple/L9,M1`),
  per-subshape tolerances (`bfuse_simple/L1`) and face-only cuts
  (`bopcut_simple/ZQ1`).
- **Offsets for shell and thicken.** Bound the error of general NURBS offsets and
  detect curvature folds. Handle concave curved joins, non-isoparametric cone and
  torus trims, and fillet offsets against arbitrary neighbours. Use face division
  on the inner shell when needed. Handle collapsed rounds that expose curved
  neighbours.
- **Shell partitioning.** Handle coincident split regions in `try_split_shell`,
  `try_split_shell_by_plane` and `try_trim_shell`. Assign uncut disconnected
  components and cavity boundaries to the correct side.
- **Sweep corners at splines.** Fix the `intersect_faces` failure in
  `try_sweep_along_wire` where a spline meets another run at a corner. Reproduce
  with `target/sweep-corners-20261120/spline_corner_test.rs`.
- **Meshing at poles.** Close the gaps in meshes of revolved faces that run from pole to
  pole or are trimmed near an end, such as `dome(0.4, 1., 0.3)` from
  `truck-stepio/tests/crossing_tori.rs` at tolerance 1e-2. STEP is not involved.
- **Spline fitting.** Interpolation and `least_square` eliminate without pivoting and do not
  bound the residual. Samples out of knot order can fail where sorted ones fit.
- **Nearest parameters on tiny patches.** `search_nearest_parameter` in `truck-geotrait`
  stops at a fixed step size, so it can fail on very small NURBS patches.
- **Bore wall ancestry.** Record the source faces of generated analytic bore walls
  in `transversal/integrate/through_hole.rs` so Pieza can avoid geometric matching.
  See `target/nut-rebuild-20261120/summary.txt`.
- **Performance.** Measure each change with `truck-benchmarks` first.
  1. Extend exact `Line` and `Conic` cut edges to elementary surface pairs that
     still use iterative `IntersectionCurve` evaluations.
  2. Reuse meshes for untouched faces across sequential Booleans.
     `triangulate_boundaries` still tessellates both operands on the general path.
  3. Add borrowing accessors in `truck-topology` to avoid cloning geometry on
     every `Edge::curve()` and `Face::surface()` call. Check app call sites.
  4. Restrict `loops_store` edge updates during vertex insertion to incident faces.
  5. Seed the remaining unhinted `search_nearest_parameter(.., None, 100)` calls
     in `loops_store` and tangency checks on elementary revolved surfaces.
  6. Avoid repeated 3×3 inversions in HLR `blocked` and repeated triangulation of
     undecided faces in `interior_point`.
  7. Evaluate parallel Boolean intersection and face division with Rayon.
  8. Prototype ear clipping with a CDT fallback for planar faces with many holes.
     The target for the 100-hole face is at most 1 ms, down from 6.7 ms.

## Running several agents

One coordinator (the main session) owns `TASKS.md`, `CHANGELOG.md` conflicts, merges, commits
and full captures. Every other agent runs one task in its own worktree on its own branch from
`master` and reports results in its final message instead of editing this file.

- **Disk.** Each worktree builds its own `target/` (about 3 GB release, 60 GB with debug
  builds), so build release only and delete worktrees when their branch merges. Put
  evidence under `target/<name>-<date>/` as reports and small data only; never keep copied
  source trees, cargo targets or binaries there. Timeshift snapshots `@home`, so deleted
  files free space only after the snapshots holding them are gone.
- **Memory.** 31 GB RAM, 32 threads. Run at most three building agents at once, each with
  `CARGO_BUILD_JOBS=8` and `NEXTEST_TEST_THREADS=6`. Some replay tests peak near 2 GB.
- The coordinator merges one branch at a time onto `master`, reruns the affected crates
  and `capture/replay_chamfers.py`, then removes completed work here.

## Rules for each fix

1. Add a test that fails on the parent with identical fixtures. Use an independent oracle
   (analytic or flux volume), not OCCT output. Never loosen existing assertions.
2. Run `cargo nextest run --release -p <affected crates>`, their doctests, the
   `replay_occt_blend` example tests, all-target Clippy and the benchmark smoke. Benchmark
   measurements stay serial with `RAYON_NUM_THREADS=1`. Set `NOV3_CAPTURE_HELPERS`
   for the benchmark examples when running workspace all-target Clippy.
3. Replay the affected captures with the release replay binary and
   `target/occt-distance-tree-plugin/compare_shapes`.
   `audits/fillet-chamfer/capture/replay_chamfers.py OUT [GLOB]` does this for every chamfer
   capture in parallel and reports changes against the exact-knot capture (about 3 minutes).
4. Commit with a `CHANGELOG.md` line.
5. Run a full capture at milestones, not after every fix. One worker, 120 s timeout (four
   workers ran out of memory). The output directory must not exist.

```bash
python3 audits/fillet-chamfer/capture/run_capture.py \
  --occt ../investigations/sequential-holes-2026-10-10/occt \
  --library-path target/occt-sdk/usr/lib64 --plugin target/occt-distance-tree-plugin \
  --replay target/release/examples/replay_occt_blend \
  --data-path target/occt-public-chamfer-data \
  --output target/occt-capture-<name> --workers 1 --timeout 120
```

`DRAWEXE` must be on PATH. The native OCCT checkout has three intentional local modifications.

**Keep when cleaning `target/`** (needed by the commands above; `cargo clean` deletes them):
`occt-sdk/`, `occt-distance-tree-plugin/`, `occt-public-chamfer-data/`,
`occt-capture-exact-knots-2026-10-24/`, `occt-capture-nine-case-cohort-2026-10-24/`.
