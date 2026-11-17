# Open work

The single list of open kernel work and how to split it across agents. Read
[AGENTS.md](AGENTS.md) first; its rules win over anything here. Updated 2026-11-17.

The kernel's one consumer is the app at `../PiezaCAD`; its open work is in
[../PiezaCAD/TASKS.md](../PiezaCAD/TASKS.md). The long-running kernel program is
OCCT-level fillet/chamfer capability (dimensions, validity, editing behaviour, latency),
scoped by the OCCT V7_9_3 inventory in
[audits/fillet-chamfer/coverage.json](audits/fillet-chamfer/coverage.json). Case keys are
`native case/capture`; the capture is `001` unless shown.

The dated research narrative that used to live here (2026-10-26 to 2026-11-07) is in git
history (`f83098cd` and earlier). Evidence directories it cites under `target/` keep their
reports; their build trees were removed on 2026-11-17.

## State

- `master` `f83098cd`. Shapeops 709/709 with `i2-reviewed-glibc`, 703/704 by default (the
  prospective I2 positive is red by design); stepio 196/196 with `ellipse-reviewed-glibc`,
  190/191 by default (recorded graph test `topology.rs:958`); other crates pass except
  `pcurve_derivation` in truck-geometry. Workspace all-target Clippy needs `NOV3_CAPTURE_HELPERS` set for the benchmark
  examples. Clippy: two known warnings in shapeops tests.
- Chamfer replay (full486): 369 construct / 347 limited passes, no lost checks. Last full
  capture `5a4e3bc6`: 396 cases / 648 operations
  ([report](audits/fillet-chamfer/capture/2026-10-24-exact-knots/REPORT.md)).
- "Limited comparison" = valid output plus sampled two-way distance ≤ 0.001, not a global
  error bound.
- Both reviewed features (`i2-reviewed-glibc`, `ellipse-reviewed-glibc`) default off.

## Streams

Each stream owns the files listed and can run in parallel with the others.

### A. Chamfer corners

Owns `truck-shapeops/src/fillet/chamfer_miter.rs`, `chamfer_edges.rs`, `chamfer_extrusion.rs`.
Policy: follow OCCT's corner construction; genuine ties need an explicit
`ChamferCornerPreference` (landed). Probe: [probes/chamfer_corners.cpp](audits/fillet-chamfer/probes/chamfer_corners.cpp).

1. **A5 DA** (explicitly preferred dist-angle on the rounded prism): equal and preferred DD
   pass; default DD and DA reject. Contracts: `target/a5-*-20261104/`. Do not relax
   `chosen>2`, `unequal_triangle_relations` or the A6 preference gates.
2. **Remaining curved-support corners** `chamfer/{equal_dist,dist_dist,dist_angle}_complex/{A6..A9,C1}`:
   record the first failing constructor per case before designing (`intersect_straight_blends`
   is only the fallback). Four A6/A8 DD/DA failures are contact-order obstructions.
3. **C2 families still excluded:** elliptic procedural filler, C1 spline network,
   independently varying slopes (quartics). Unequal C2 review notes:
   `target/c2-unequal-review-20261105`.

### B. Fillet junctions on curved supports

Owns `truck-shapeops/src/fillet/planar_fillet.rs`, `planar.rs`, `g4.rs`, `i2.rs`.

1. **I2 activation** (quarter-revolved triangle, cone network; private builder behind
   `i2-reviewed-glibc`). Blocked on: independent certificate review, a hermetic supported
   artifact rebuild with ledger/hull/folded-constant correspondence, renderer/hook/signal
   audit, and explicit user authorization. Evidence: `target/combined-validation-20261107`,
   `target/i2-whole-boundary-validation-20261105`.
2. **F9 classifier:** 28 wrong-side imported classifications that vanish on a 10x chart.
   `audits/fillet-chamfer/oracles/f9_classifier.py` must pass on both charts to close it.
   F9 native BREP fails exact BRepCheck; matched timing stays blocked.
3. **Triage the rest:** `blend/simple/{H3,H5,H9,I4,I8}`, `blend/simple/X1/002`,
   `blend/tolblend_simple/{D3,D5}`, `bugs/modalg_4/bug828`, `bugs/modalg_5/bug25657_1`,
   `bugs/modalg_7/bug30940_{2,4,5,6}`, `blend/complex/G9/002`.
4. F5 follow-up, only once a failing case exists: the extrusion branch samples blend
   orientation at chart point (0.5, 0.5), outside the fitted domain on short bodies.

Preserve `tests/extrusion_remote_junction.rs`, `quartic_remote_junction.rs` and the G2/G4/G6/G8
oracles. G2/G6 native comparisons remain failed.

### C. Unequal radii at a junction (5 cases)

Owns `truck-shapeops/src/fillet/planar_edge.rs`; `fillet/modeling.rs` is *shared* with B.
P9 is done. Next: `blend/simple/A4`, `blend/tolblend_simple/A2`, `feat/featlf/{E2,E3}`,
`blend/complex/D2`. Notes: [unequal-radii-p9.txt](audits/fillet-chamfer/notes/unequal-radii-p9.txt).

### D. Chamfer sequences (8 cases)

Owns `truck-shapeops/src/fillet/along_wire.rs`.

1. `chamfer/{dist_dist,equal_dist}_sequence/C1` 002, 003.
2. `chamfer/dist_dist_sequence/C1` 007, 008 and `chamfer/equal_dist_sequence/C1` 006, 007:
   inputs are consistent; construction fails in `trim_faces`.

Preserve `tests/d_c2_consumed_contour.rs` and the
[C2 material oracle](audits/fillet-chamfer/oracles/d-c2-contour-material-oracle.py).

### E. STEP import and export

Owns `truck-stepio` and import code in `truck-modeling`.

1. **Imported inputs (13 cases), design first** (needs an explicit repair budget API):
   - `chamfer/dist_angle_sequence/C1` 002–008: loose native vertices. Solve each shared
     vertex from its three unchanged supports and re-trim every incident curve.
   - `chamfer/dist_dist_sequence/C1` 004–006, `chamfer/equal_dist_sequence/C1` 004, 005, 008:
     edge interiors ~1.4–2.0e-6 off their supports.
   Fix by reconstructing geometry, never by loosening tolerances. Notes:
   [notes/imports-c1/](audits/fillet-chamfer/notes/imports-c1).
2. **Ellipse writer activation** (`ellipse-reviewed-glibc`): G4/G8 whole-STEP exact QA,
   native G4 OCCT round-trip tolerance loss, and the default-off graph test. Evidence:
   `target/trimmed-conic-reader-20261106`, `target/ellipse-consumer-runtime-20261106`.

### F. Discrepancies (45 cases, analysis first)

Read-mostly: produce per-case independent witnesses and route each fix to the owning stream.
Classification: [notes/discrepancies.txt](audits/fillet-chamfer/notes/discrepancies.txt).

- Blends: `blend/simple/{C2,C6,C8,D1,D9,E4,E6,E8,F3,F5,G1,G5,H4,H7,J6,J8,K2,K3,K4}`,
  `blend/tolblend_simple/A1`.
- Chamfers: `chamfer/dist_dist/{B3,B4,C1,C2,C3,C4,C6,C7,D1,D2,D5,D6,D9,E1}`,
  `chamfer/dist_angle/A2`, `chamfer/{dist_angle,dist_dist,equal_dist}_complex/A1`,
  `chamfer/{dist_angle,dist_dist,equal_dist}_sequence/C1/001`,
  `chamfer/dist_angle_sequence/{A6,A8}` 005 and 006.
- Start with the 14 `chamfer/dist_dist` cone-family rows: repeated distances suggest one
  mechanism.

### G. Decisions for the user

- Which of the 96 no-solid captures (shell/open-surface tasks, including
  `blend/simple/{Q9,R1,R2,R3,R5,R6,U9,V7}`) are in scope
  ([notes/no-solid-scope.json](audits/fillet-chamfer/notes/no-solid-scope.json)).
- How a case counts when Truck matches an independent oracle but OCCT does not (F5: Truck
  within 6e-9, OCCT off by 2.5).
- Activating `i2-reviewed-glibc` and `ellipse-reviewed-glibc` once their blockers clear.

### H. Capability families

Fourteen families are implemented with tests (F01, C01, C02, G01, J01, J03, N05, W03, W05,
W07, W09, and app sketch blends S01–S03). The rest, with the next concrete case to try:

| ID | Family | Status | Next case |
| --- | --- | --- | --- |
| F02 | Variable radius along a tangent chain | partial | Unequal edge lengths, split edges, same physical radius law, varying derivatives |
| F03 | Different radii meeting at a corner | unverified | Three edges at a corner with radii 1, 2, 3; convex then mixed (stream C) |
| F04 | Tapered radius reaching zero | partial | Radius sweeping to zero at an endpoint |
| F06 | Smoothness within and between blends | partial | Continuity in partially selected and asymmetric corners; two-edge fillet miters are creases |
| C03 | Distance-and-angle chamfers | unverified | Setback and angle on a non-right wedge, then after changing the wedge angle; curved support |
| C04 | Constant-throat chamfers | unverified | Recreate `bug28828_8`, `bug28828_10`; throat along the edge |
| C05 | Constant throat with penetration | unverified | Recreate `bug28828_9`, `bug28828_11`, NURBS `bug28828_6` |
| C06 | Meaning of distance on curved supports | behavior difference | Radius-2 cylinder, chord setback 1, each convention measured |
| G02 | Plane/cone and drafted rims | partial | Oblique plane/cone intersections, varied cone angles toward apex/contact collapse |
| G03 | Cylinder/cylinder, sphere, torus, spline pairs | partial | E9 torus trimming, G9 diagonal surface-curve import, non-coaxial cylinder/spline pairs |
| G04 | Analytic versus NURBS representations | partial | Non-cylindrical curved support pairs and split faces across analytic/NURBS/STEP |
| G05 | Curved and closed spline spines | partial | G1 discrepancy, the six `bug30940` cases |
| T01 | Tangent propagation across support changes | partial | Open contours; several neighboring supports within one original edge |
| T02 | Closed chains and periodic seams | partial | Toroidal seams through terminations; closed single-edge spline contours |
| T03 | Branching or ambiguous chain selection | partial | A vertex with two tangent candidates; decide selection semantics |
| T04 | Open shells and free-boundary terminations | partial | Two-face open shell ending at a free boundary (scope decision G) |
| J02 | Single blend ending across several faces | partial | Nonplanar multi-face caps, moved seams |
| J04 | Two-edge junction, nonorthogonal supports | partial | Unequal draft angles and multi-blend configurations |
| J05 | Mixed convex/concave corners | partial | Each concavity pattern, selected subset and oblique angle; the opposite mixed-pair fillet |
| J06 | Four or more blends at a vertex | partial | Corners without a common spherical center; partially selected pyramid ridges |
| J07 | General curved multi-blend corners | partial | Cylinder/cone or spline supports at a multi-edge corner (streams A2, B) |
| D01 | Contact collapse and singular tips | partial | Non-tangent junctions, near-equal cylindrical corners |
| D02 | Disappearing support faces | partial | A thin face shrinking to zero under parallel and intersecting rounds |
| D03 | Disappearing unselected edges | partial | A chamfer crossing the exact limit where an unselected edge vanishes |
| D04 | Folded offsets and overlapping patches | partial | Radius growing through curvature and overlap limits: valid result or clear rejection |
| D05 | Contact crossing a trim loop or hole | partial | A hole or split boundary in the contact path, clearance across tolerance |
| D06 | Remote collisions and self-intersection | partial | A blend approaching a remote wall or cavity |
| N01 | Contacts near singularities | partial | Polar radius ratios, competing contact branches |
| N02 | Rapidly changing curvature | partial | Curvature spike between samples, long/short edge ratios, tight tolerance |
| N03 | Pcurve domains and seams | partial | G9 diagonal surface-curve import; ellipsoidal polar projection branches |
| N04 | Almost tangent, nearly coplanar edges | partial | Dihedral angle swept across each threshold at several scales |
| W01 | Sequential fillet/chamfer composition | partial | All four fillet/chamfer orders with nearby and intersecting selections (stream D) |
| W02 | Simultaneous straight and curved selections | partial | Tangent chains at junctions work (notch, rounded box); same mixed selection in varied orders, disconnected mixed selections |
| W04 | Stable references after topology edits | partial | Upstream edit after a face splits or disappears |
| W06 | Actionable failures and recovery | partial | One invalid selection inside a valid operation |
| W08 | Face-driven rolling ball, stopping faces | unverified | Face-pair fixture with an explicit stopping face |

F05 (fillet section representation) is reference only: act on it only after an observed
accuracy, STEP, modeling or performance failure.

### T. Tooling

1. `replay_occt_blend` example test
   `tilted_cap_distance_tests::horizontal_two_distance_requests_preserve_independent_material`
   fails on `master` (mesh volume differs from its baseline by more than 1e-12; it also
   fails on `67ade685`). Find which commit broke it and whether the test or the code is wrong.
2. The parked finite-facet mesher rewrite is on branch `f5-extrusion-candidate`
   (`6df3e1d7`). It changes existing replay meshes; revisit only as its own mesher change.
3. Original-scale F5 replay takes 11.4 s and 1.7 GB; it needs a benchmark median before any
   speed claim.

## Other kernel work

- **Offsets for shell and thicken.** Thicken covers one planar, cylindrical, spherical,
  conical or ring-torus support; Shell handles plane-plane joins, spherical/toroidal seams and
  tangent sphere-cylinder equators (filleted box, capped cylinder, cone frustum). Still
  missing: general NURBS offsets with a certified error bound and curvature-fold detection;
  general concave curved joins and fillet offsets against arbitrary neighbours (needs the
  boolean's face division for the inner shell); non-isoparametric cone/torus trims; dropping
  a fillet that collapses under the shell thickness, as Onshape does (today it returns
  `NoOffset` / `OffsetRadiusNotPositive`). Blocks curved Fill/Boundary in app C6.
- **Whole-selection chamfers with tangent chains.** The app now sends mixed straight/curved
  selections to one kernel call and falls back to sequential groups when it fails. Chamfers
  still fail as one call: a rounded box's tangent chain plus a straight edge (connected or
  not) stops at `partial_tangent_domain`; a bore rim plus four outer edges stops at
  `intersect_straight_blends`. Fillets of the same selections already work. Inputs and
  diagnostics: `target/mixed-chamfer-selection-20261117/`.
- **Near-contact booleans.** Intersecting two boxes that are nearly touching (faces within a
  small gap, as when an assembly drag approaches contact) can fail with
  `TRUCK_FACE_DIVISION_FAILED` instead of returning an empty or thin result. The app's
  stop-at-contact regression in `../PiezaCAD/cad-core/tests/` exercises it; extract the
  operands into a kernel regression.
- **Shell partition limits.** `try_split_shell`, `try_split_shell_by_plane` and
  `try_trim_shell` do not handle coincident split regions, and every target component must
  be reached by the cutter (uncut disconnected components and cavity boundaries are not
  assigned to a side).
- **Sweep corners on curved or closed paths.** Open line-only paths get bisector miters;
  curved and closed paths with corners still return `PathNotSmooth`.
- **Rebuild hot spots.** Threaded coupler 0.84 s and stud 0.77 s are under the app's 1 s
  target; the threaded plate is 1.44 s. Its remaining cost is coincidence checks (periodic
  generic-grid retries on noncoincident supports, ~540 ms of interference) and split-face
  source matching. Next: pass exact split-face ancestry to the app and skip unnecessary
  periodic retries. Notes: `target/thread-rebuild-20261117/summary.txt`.
- **Boolean performance** (through-holes already use the analytic path in
  `transversal/integrate/through_hole.rs`). Measure each with `truck-benchmarks` first:
  1. Exact `Line`/`Conic` cut edges for elementary surface pairs in general booleans, instead
     of `IntersectionCurve` Newton solves on every evaluation.
  2. Keep untouched faces and their meshes across sequential booleans;
     `triangulate_boundaries` re-meshes both operands on every call.
  3. `Edge::curve()` and `Face::surface()` clone the geometry on every access
     (`truck-topology`); add a borrowing accessor (breaking; check app call sites).
  4. `loops_store` vertex insertion walks every edge of every face; only the two faces sharing
     the edge matter.
  5. Unhinted `search_nearest_parameter(.., None, 100)` in `loops_store` and tangency checks;
     revolved elementary surfaces have no closed-form seed.
  6. HLR `blocked` inverts a 3×3 per triangle per curve piece; `interior_point`
     re-triangulates each undecided face.
  7. No Rayon in boolean intersection or face division; per-pair curves are independent.
  8. Ear clipping for planar faces with many holes: prototype gate is one 100-hole face
     from 6.7 ms to at most 1 ms, with a CDT fallback.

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
- The coordinator merges one branch at a time onto `master`, reruns the affected crates and
  `capture/replay_chamfers.py`, then updates the numbers and log here.

## Rules for each fix

1. Add a test that fails on the parent with identical fixtures. Use an independent oracle
   (analytic or flux volume), not OCCT output. Never loosen existing assertions.
2. Run `cargo nextest run --release -p <affected crates>`, their doctests, the
   `replay_occt_blend` example tests, all-target Clippy and the benchmark smoke. Benchmark
   measurements stay serial with `RAYON_NUM_THREADS=1`.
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

## Log

| Date | Commit | Result |
| --- | --- | --- |
| 2026-10-24 | `5a4e3bc6` | Exact knots and STEP masters; full run 482 / 438 |
| 2026-10-26 | `922d019e` | STEP knot/export fixes, G2 and C2 junctions; chamfer replay 357 / 332 |
| 2026-10-27 | `800592dd` | Bounded curved chamfer networks, quartic fillets |
| 2026-11-04 | `fe3856df` | A1/A2/A4/A5/G4/G8/H1/P9, explicit corner preferences, meshing memory fix |
| 2026-11-06 | `5307db53` | Equal and unequal C2 chamfers; guarded I2 and ellipse STEP; full486 369 / 347 |
| 2026-11-07 | `f83098cd` | Exact rounded-rim chamfers: 0.82 ms vs 17.5 ms (OCCT 1.14 ms); STEP isocurves exact |
