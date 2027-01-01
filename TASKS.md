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
3. **Clearance limits.** No failing case is known. The generic shell functions, which have
   no checks, are in stream D.
   - `validate_clearance` does not compare a round or bevel with the faces that share a vertex
     with it.
   - `validate_trims` does not check the holes of a curved wall whose outer loop does not close in
     the surface parameters, such as an unsplit cylinder between two full rims (`keeps_holes`
     in `continued_support.rs`). No test blends such a rim past a hole.

### B. Fillet junctions on curved supports

Owns `truck-shapeops/src/fillet/planar_fillet.rs`, `planar.rs`, `g4.rs`,
`cone.rs` and `cone_section.rs`.

1. **F9 classifier.** OCCT puts 28 witnesses on the wrong side of the imported solid on the
   archived chart, because its face classifier applies 1e-7 in raw UV
   ([cause](audits/fillet-chamfer/oracles/f9_classifier_cause.py)). Truck classifies every
   witness correctly on [four chart scales](truck-shapeops/tests/f9_imported_classification.rs).
   `audits/fillet-chamfer/oracles/f9_classifier.py` still fails and must pass on both charts
   to close it. F9 native BREP fails exact BRepCheck; matched timing stays blocked.
2. **Remaining construction failures.**
   - A corner tighter than the ball folds the contact. Only an arc between two planar walls
     under a perpendicular cap has an exact form (`collapsed_contacts.rs`). A fold beside a
     curved wall, on a cone or at the open end of a chain returns `BlendConstructionFailed`. So
     does a fold in a very large model when the two radii differ by less than about 2e-6 of the
     ball's. STEP readers take an arc that short for a whole ellipse, and the chord that replaces
     it can be more than 1e-6 off once the ball's radius exceeds about 2e6.
   - Faces split at a vertex of the wire are joined only if they share one plane, cylinder,
     cone, sphere or torus, and only while a part of each seam stays (`split_supports.rs`). Join
     split spline faces too, and drop a face that the round consumes.
   - Near-equal radii are slow. A corner within 0.1 of a ball of radius 10 takes 0.2 s at a
     tolerance of 1e-3 and 5 s at 1e-4, because `spline_clearance` meshes every pair of faces
     closer than twice the tolerance.
   - One ridge alone of a pyramid with four ridges fails in `validate_geometry`, although two or
     more of them build. Use the pyramid in `tests/r11_corners.rs`.
   - A seam that ends at a round is only continued along its own curve. It has to lead towards
     the round, as in `a_round_ends_on_the_seam_of_a_split_face`; from other sides
     `fillet_solid_along_wire` returns `BlendConstructionFailed`.
3. F5 follow-up, only once a failing case exists: the extrusion branch samples blend
   orientation at chart point (0.5, 0.5), outside the fitted domain on short bodies.
4. **Unresolved boundaries.** An intersection curve can lack a point at some parameters (a gap).
   Return a diagnostic where that still panics, as [Booleans](truck-shapeops/tests/unresolved_booleans.rs)
   and [blends of solids](truck-shapeops/tests/unresolved_boundaries.rs) do, also for faces swept
   from such a curve. `break_edge` in the first file makes one.
   - Suspected from the code, without a failing case: these callers still use the panicking
     `parameter_division` on curves that can have a gap: `truck-stepio/src/out/topology.rs`, and
     `continued_support.rs`, `planar.rs`, `planar_edge.rs` and `chamfer.rs` in
     `truck-shapeops/src/fillet`. Healing was not reviewed.
   - A gap in the profile that only the seam of a curved sweep corner meets returns
     `IntersectionFailed` at `sew_corner_seams`, which does not name the gap. See the gap at
     0.503–0.512 in `a_sweep_around_a_corner_reports_an_unresolved_edge_of_its_profile`.
   - `triangulation` leaves out the faces beside a gap, where it used to panic. `to_polygon` of
     `truck-js` shapes does not check for missing faces, so it can now export an open OBJ or STL
     mesh without an error. `try_to_polygon` rejects such a mesh. Make the plain call safe, or
     document that it can be incomplete.
   - Found while testing, and not caused by gaps: `try_sweep_along_wire` refuses a sharp corner
     between a line and an arc if the profile has an edge parallel to the plane of the path. Both
     sweeps then have a face in the same plane there. Sweep a square of side 0.6 along a line of
     length 4 and an arc of radius 4 that turns off at 45 or 90 degrees. It fails at
     `sew_corner_seams` or `invalid_corner_trim`, and builds once the square is turned by 1 degree
     about the path.

Preserve `tests/extrusion_remote_junction.rs`, `quartic_remote_junction.rs` and the G2/G4/G6/G8
oracles. G2/G6 native comparisons remain failed, as do those of `blend/simple/{H9,I4,X1}`,
`blend/complex/G9` and `blend/tolblend_simple/{D3,D5}`. For these six, separate checks of the
rolling ball or the volume agree with Truck and not with OCCT. Families J06, J07 and D04 of
[coverage.json](audits/fillet-chamfer/coverage.json) say what each check covers.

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

### D. Shells and open surfaces (96 captures, counted separately)

Owns `truck-shapeops/src/fillet/open_shell.rs`, `truck-shapeops/examples/replay_shell/`, and
`replay_shells.py` and `compare_shells.cpp` in `audits/fillet-chamfer/capture/`. Shares
`fillet/along_wire.rs` and `fillet/chamfer.rs` with A and B, and `truck-stepio/src/in/repair.rs`
with E.

[88 original captures](audits/fillet-chamfer/notes/no-solid-scope.json) and
[eight additional ones](audits/fillet-chamfer/capture/2026-10-24-nine-case-cohort/REPORT.md),
`blend/simple/{Q9,R1,R2,R3,R5,R6,U9,V7}`, have a shell and no solid. OCCT gives a valid input
and result for each. Report them apart from the solid captures and never add the two counts.
Truck builds 91 of the 96 and 41 pass the
[shell comparison](audits/fillet-chamfer/capture/README.md#shells). Names below without a group
are in `chamfer/`, and `/002` is the second step of a sequence.

1. Clip a bevel where its contact crosses itself. In `dist_angle/F1` the exact contact makes a
   loop 0.005 across at a bend tighter than the chamfer is wide, and `validate_contact` refuses it.
   Keep refusing it until the bevel ends in the crease where it meets itself. OCCT's bevel leans
   by up to 33.2° there where 30° is requested, and its contact is up to 0.034 from the exact one,
   so a correct result will still differ from it. Chamfers also refuse
   [seams on both sides of a vertex](truck-shapeops/tests/oblique_seams.rs) that cross the
   contacts in different sections, and seams of two vertices whose sections are within about 1e-6
   of each other. The chains of E7, F1 and A1 have none.
2. Let a bevel that continues behind a consumed edge leave the shell across a second free
   boundary there. It fails in `trim_end_faces`. No capture needs it. Keep the refusal in
   `a_bevel_past_a_second_boundary_is_refused` of
   [consumed_ends.rs](truck-shapeops/tests/consumed_ends.rs) until it is built.
3. Continue the end face past a re-entrant corner for rounds and for solids too. Only
   `try_chamfer_shell_along_wire` does ([reentrant_ends.rs](truck-shapeops/tests/reentrant_ends.rs)).
   The others continue lines and conics that leave the chain there, and no capture needs more.
   Of the 14 captures that end at such a corner, six build and differ from OCCT by 4.2e-3 to 5.2e-3.
   They stay failed:
   - `dist_angle_sequence/{B5,B7}`, `dist_dist_sequence/{B5,B6}` and `equal_dist_sequence/B6` differ
     only on the continued face and where the bevel meets it. The input does not determine that face
     beyond its domain. Truck continues its polynomials, and OCCT's face leaves them by 7.9e-4 after
     5% of the domain and by 6.7e-3 after 15%.
   - `dist_angle_sequence/B7/002` differs inside the tolerance of 0.016 that OCCT stores at a vertex.
     OCCT's faces leave a gap there.
4. Extend the corners of `try_chamfer_shell_edges` and `try_fillet_shell_edges`. All 21 captures
   with corners build. Eleven of them differ from OCCT by 1.3e-3 to 1.9e-2, and only at the curve across
   a free end (see 7) and beside it: `dist_angle_complex/{B1,B2,B3,B4}`,
   `dist_dist_complex/{B1,B2,B3,B4,B8}` and `equal_dist_complex/{B2,B4}`. In `dist_dist_complex/B8`
   the bevel next to that end differs too, by up to 0.01, because OCCT continues the edge otherwise.
   No capture needs the rest, which is refused:
   - Edges that run on smoothly and then meet others at a corner, more than three edges at a vertex,
     and two edges that bend opposite ways without the third.
   - A bevel that ends alone at a re-entrant corner. `try_chamfer_shell_along_wire` builds it if the
     edge is selected by itself.
   - Two rounds where the shell goes round the outside of their corner, for most unequal radii and
     on spline walls.
   - Three rounds of equal radii that bend the same way, and different radii on the two edges that
     follow the first.
5. Blend the last two shells whose touching faces now import. `blend/simple/{R5,R6}` are refused
   because a joint of their wires turns by just over the limit of 1e-6, which a file with eight
   digits cannot guarantee. Two inputs stay refused, and the budget of 1e-4 stays. In
   `blend/simple/Q9` an edge ends 1.944e-4 from a vertex that is exact, so do not move the vertex
   to share the gap. In `V7` a vertex is 1.936e-3 from one of its faces, and edges are up to 7.9e-3
   from theirs.
6. Check chamfers against their definition, as `compare_shells` checks rounds against the ball,
   and find independent references for the results that OCCT gets wrong. OCCT's chords in `*/A7`
   vary from 0.055 to 0.108 where 0.08 is requested, and its rounds miss the rolling ball by 0.084
   in `blend/simple/R2` and by 4.4 in `U9`, where Truck stays within 3e-4. The STEP input of
   `blend/simple/J7` is itself 180 away from the native one. At the consumed end of
   `dist_dist_sequence/B4/003` OCCT's setbacks are off by 7.9e-4 and 8.9e-4 where 0.1 and 0.08 are
   requested, and Truck's by at most 1.1e-9. In `*/E6` OCCT's setback on the top face is off by
   1.04e-2 where 0.1 or 0.2 is requested, and Truck's by at most 2.8e-8. These ten stay failed.
7. Keep the curve across a free end outside the sections in which both contacts lie on the shell.
   In nine captures the free boundary cuts back into the bevel there, so part of the bevel between
   two correct contacts is missing. The boundary is still one loop, and the face has no hole. By
   samples, the curve reaches past the start of the selected edge and past both contact ends, along
   the edge, by:
   - 0.028 in `dist_dist/F1`, where OCCT's reaches 0.017, and 0.017 in `dist_angle/{E8,E9}`, where
     OCCT's reaches 5e-4 in E9.
   - 3.7e-3 or 3.8e-3 in `{dist_dist,equal_dist}_complex/B2` and
     `{dist_dist,equal_dist}_sequence/B2/002`, and 4.2e-4 in `dist_dist_complex/B1` and
     `dist_dist_sequence/B1/002`. OCCT's stays behind the contact ends.

   The distance within a section is another measure. In the one at the start of `dist_angle/E9`, the
   midpoint of the line between the contacts is 0.0132 from the trimmed bevel, and the farthest of
   60 points 0.0149. In OCCT's result they are 3.1e-4 and 4.5e-4 from it.

   The captured rounds were not checked, but rounds are cut back too. Take two flat walls at a right
   angle whose boundaries run along `z = -0.05 s²` and `z = -0.1 s²`, with `s` the distance from
   their common edge. The end curve of a round of 0.4 reaches 7.4e-4 past the start of that edge.
   Fix both, and test the sections next to each end: 24 sections per edge missed `dist_angle/E9`.

   Outside these sections the blend does not determine the curve. OCCT scales it with bounds of its
   approximated surface, and Truck with lengths at the end. Decide how to judge it there. Besides
   the eleven under 4, 22 captures differ from OCCT by 1.0e-3 to 2.4e-2 only at this curve:
   `dist_angle/{E4,E8,E9}`, `dist_dist/{E4,E8,E9,F1}`, `equal_dist/{E8,E9,F1}`,
   `dist_angle_sequence/{B1,B1/002,B2/002,B3/002,B3/003,B4/003}`,
   `dist_dist_sequence/{B1,B1/002,B2,B2/002,B3/003}` and `equal_dist_sequence/B2/002`. They stay
   failed.
8. Continue a spline surface past a short last knot span, in `truck-geometry`. Beyond its end a
   `BSplineSurface` is evaluated with the basis of that span, which multiplies rounding by the cube
   of the distance in spans. If the last span is 1e-4 of the range, a point 5% past the end is off
   by 1.2e-7 and `search_parameter` does not find it. `try_chamfer_shell_along_wire` refuses wires
   whose wall ends in a span shorter than about 3e-3. A short span in the edge alone does not
   matter, and no capture needs more.

### E. STEP import and export

Owns `truck-stepio` and import code in `truck-modeling`.

- **Ellipse writer activation.** Default builds write ellipse arcs on cylinders with a
  portable fit, and G4 and G8 pass OCCT's exact check with it. The separate writer behind
  `ellipse-reviewed-glibc` stays off. It still needs the activation, runtime and external
  reviews of [its contract](truck-stepio/SUPPORTED-ELLIPSE.md), explicit authorization, its
  own whole-file G4/G8 check, and new source pins for `geometry.rs`, `topology.rs` and
  `mod.rs` in `truck-stepio/src/out/`. See `target/trimmed-conic-reader-20261106` and
  `target/ellipse-consumer-runtime-20261106`.
- **Spindle-torus domes in OCCT.** OCCT misreads the STEP file of a full-turn dome whose
  tube crosses its axis: volume 3982 instead of 4564 for offset 4 and tube radius 10.
  Truck reads it back correctly (`truck-stepio/tests/crossing_tori.rs`). Write a face
  that both trim alike.
- **Fitted edges in OCCT.** Optional: `prepare_for_step` writes smooth cubic splines with
  knots of multiplicity 3, which OCCT takes for C0. `bopargcheck` in OCCT 7.9.3 therefore
  flags all 8 fitted edges of `punched-cube-shapeops`, fitted within 5e-5, 1e-5 or 1e-6.
  Within 5e-5 they are also flagged as 3.3e-6 off the wall, because OCCT gives them a
  tolerance of 2.8e-6; within 1e-6 they are not. The solid is valid, and the 4 Booleans
  tried on it in OCCT were right.
- **Import repair.** Edges whose faces touch along only a part of them are refused when they
  have to be rebuilt. No capture needs that.
- **Revolved surfaces built far from the origin.** Transforming a `RevolutedCurve` in a
  `Processor` leaves its curve and axis where they are, and the nearest-point search and
  `include` use their coordinates. Small surfaces therefore fail even after they are moved
  back. Import `chamfer/dist_angle/A7`, whose torus has radii 2.5 and 1, with the first
  placement of `truck-stepio/tests/distant_repair.rs` and 10, 100 or 1000 times its shift, and
  translate it back. The unhinted search then finds 61, 4 and 2 of 68 points on the edges of
  the torus, and all 68 without the factor. At 1000 times `include` also rejects all four
  edges. STEP import works around it with `centered_revolution` in
  `truck-stepio/src/in/mod.rs`, which a fix in `truck-geometry` or `truck-modeling` should
  replace.

### F. Discrepancies (30 cases, analysis first)

Produce independent witnesses for the remaining cases and route each fix to the owning
stream. Use the [historical classification](audits/fillet-chamfer/notes/discrepancies.txt)
only for cases listed below. Of the 648 captures, 560 have a solid. The full replay of
2027-01-01, with the changes after 576a4cde, builds 555 of them and 489 pass the limited
comparison. The other 66 are these 30, 35 under streams B (F9, G2, G6, G9, H9, I4, X1, D3, D5),
C (A2) and G, and `chamfer/dist_angle_sequence/C1/006`, which the next paragraph explains. The
five failures are the tied corners in stream A.

OCCT's classifier can keep a sample that lies off the trimmed face when it falls exactly on
the edge of the chart. Check a failing sample against the actual trim first. The shell
`chamfer/equal_dist/A1` fails only by such a sample, 0.0138 outside the trim of its face. Inside
the trim, 10,830 separate samples each way differ by at most 2.4e-4. It counts among the 96
shells of stream D, not among these 30, and stays failed. The solid
`chamfer/dist_angle_sequence/C1/006` also fails only by such a sample, a corner of its chart
0.0012 outside the trim. It passed until Truck continued the contacts of its bevel further, which
moved that corner. Inside the trims, 5,290 samples on Truck's faces and 4,711 on OCCT's are within
4.0e-5 of the other result, as before, and both results fit the request. It stays failed too.

The limit of the comparison is absolute, so a pass says little about a small blend. For chamfers
the [size check](audits/fillet-chamfer/capture/README.md#chamfer-sizes) measures both results
against the request. Of the 396 chamfers that Truck builds, 395 fit it. One is partly measured:
`chamfer/dist_angle_complex/C2` has no clear section on 2 of its 14 edges. OCCT misses the
request in 34. Two of these pass the limited comparison, `chamfer/dist_angle_sequence/C1/005` and
`007`, and 32 fail it: the ten below and 22 under stream G. Solid fillets have no such check.

- Finish the ten C1 chamfers on a rim of several spline spans,
  `chamfer/dist_angle_sequence/C1/{001,003}` and
  `chamfer/{dist_dist,equal_dist}_sequence/C1/{001,003,005,007}`. OCCT's contacts follow a
  smoothed guide, up to 0.0054 from where the request puts them. Truck's chamfers are right in
  all 15 sections of each edge, and also from 1/64 to 127/128 of it with 127 `stations`. What
  lies closer to the ends has no independent check yet, and neither has the volume. Do not use
  OCCT's solid classifier for that. At 88% of the edge in equal 003 it puts points outside that
  are 1e-4 inside, where the winding number of the tessellated STEP boundary is 1.
- The 20 blend cases are `blend/simple/{C2,C6,C8,D1,D9,E4,E6,E8,F3,F5,G1,G5,H4,H7,J6,J8,K2,K3,K4}`
  and `blend/tolblend_simple/A1`.

### G. Decisions for the user

- Decide how to count cases where Truck matches an independent calculation and
  OCCT disagrees. These include F5, the [local H1 checks](audits/fillet-chamfer/oracles/h1_local_witness.sh),
  the [14 cone chamfers](truck-shapeops/tests/fixtures/chamfer-cone-setbacks/)
  and the [cylinder corner tests](truck-shapeops/tests/chamfer_curved_network.rs)
  for `chamfer/dist_angle_complex/{A6,A8}`. They include `chamfer/dist_angle/A2` and
  `chamfer/dist_angle_sequence/{A6,A8}` captures 005 and 006, where OCCT's shortcut for a plane
  and a cylinder misses the angle (41.5 degrees for 30 in A6 and A8). In these seven cases and
  eight of the cone chamfers OCCT's general path fits the request, and its solids are within
  4.2e-5 of Truck's (see [Chamfer sizes](audits/fillet-chamfer/capture/README.md#chamfer-sizes)).
  In the other six, `chamfer/dist_dist/{B3,B4,C1,C2,C3,C4}`, it misses the request as well.
  They also include
  `chamfer/equal_dist_complex/C1` (0.00585 from OCCT, which misses the setbacks on multi-span
  edges; see the [volume oracle](audits/fillet-chamfer/oracles/spline_network_volume.py))
  and `bugs/modalg_4/bug828` (0.168, on two OCCT corner patches that leave the
  [exact sphere](truck-shapeops/tests/near_equal_corner_contacts.rs)).
  The latest are `blend/simple/{H9,I4}` and `blend/tolblend_simple/{D3,D5}`, 1.31, 0.40, 0.64
  and 1.03 from OCCT. At sampled points their rounds follow the ball within 1.2e-5. They meet in
  creases, as in the [curved](truck-shapeops/tests/rolled_corners.rs) and
  [pyramid](truck-shapeops/tests/high_valence_fillets.rs) corner tests. OCCT fills the corner
  with a patch that leaves the ball by up to 8.2, 10.0, 1.3 and 0.41 there. The volumes of D3
  and D5 are within 1e-6 (absolute) of a numerical estimate for the creased pyramid, 29084.36766
  and 29111.63332. It cuts the pyramid with up to 192 planes per round and extrapolates; tangent
  and chord planes agree within 1e-7. H9 and I4 have no independent volume yet.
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
| G03 | Cylinder/cylinder, sphere, torus, spline pairs | partial | Non-coaxial cylinder/spline pairs |
| G04 | Analytic versus NURBS representations | partial | Non-cylindrical curved support pairs and split faces across analytic/NURBS/STEP |
| G05 | Curved and closed spline spines | partial | Resolve G1 in stream F, check the closed shell in `bug30940_1` |
| T01 | Tangent propagation across support changes | partial | Open contours; several neighboring supports within one original edge |
| T02 | Closed chains and periodic seams | partial | Toroidal seams through terminations; closed single-edge spline contours |
| T04 | Open shells and free-boundary terminations | partial | Self-crossing contacts, the shell corners that are still refused, and rounds at re-entrant corners (stream D) |
| J02 | Single blend ending across several faces | partial | Nonplanar multi-face caps, moved seams |
| J04 | Two-edge junction, nonorthogonal supports | partial | Nearly parallel or edge-consuming unequal radii (stream C), equal radii on unequal draft angles, multi-blend configurations |
| J05 | Mixed convex/concave corners | partial | Each concavity pattern, selected subset and oblique angle; the opposite mixed-pair fillet |
| J06 | Four or more blends at a vertex | partial | Fillets without a common spherical center on every edge, and one pyramid ridge alone (stream B) |
| J07 | General curved multi-blend corners | partial | Fillets where more than three faces of different surfaces meet at a curved support (stream B); chamfers of all three edges at a corner of a solid with spline supports (stream A) |
| D01 | Contact collapse and singular tips | partial | Non-tangent junctions, very short contacts on curved supports |
| D02 | Disappearing support faces | partial | A third selected edge at the vanishing face, drafted faces, solids with cavities, and a fourth sequential round that closes the ring |
| D04 | Folded offsets and overlapping patches | partial | Folds beside curved or conical walls and at open ends (stream B); radius growing through curvature and overlap limits: valid result or clear rejection |
| D05 | Contact crossing a trim loop or hole | partial | A hole or split boundary in the contact path, holes of an unsplit cylinder wall (stream A), clearance across tolerance |
| D06 | Remote collisions and self-intersection | partial | Blends that collide with a face they share a vertex with (stream A); shells (stream D) |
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
- **Faces that collapse in an offset.** Remove faces that an edit shrinks to nothing, where a body
  without them exists. Subtract a cylinder of radius 2 about the line x = 9.5, y = 5, parallel to
  z, from the block 10 x 10 x 4, and offset the side at x = 10 by -0.5 with `try_offset_faces`. The
  body has the volume 380 - 8 pi, about 354.867, but the call fails at `trim_edges` because an edge
  shrinks to a point. See `offset_the_side_of_a_groove` in
  [unresolved_local_operations.rs](truck-shapeops/tests/unresolved_local_operations.rs), where
  the offset by 1 builds.
- **Curves past their ends.** Moving, offsetting and replacing faces intersect two kept faces again
  only if each is a plane, cylinder or cone. Kept B-spline and NURBS edges cannot be extended.
- **Ruled faces on intersection curves.** `try_wire_homotopy` and `try_loft_shell` refuse a curve
  without a NURBS form, so a face that a Boolean cut along a curve cannot be lofted in Pieza. Give
  them a surface for such curves. Also make `builder::homotopy` return an error; it still panics for
  them, and `truck-js` and `examples/bottle.rs` call it.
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
- **Fine meshes of small arcs.** At the same tolerance relative to its radius, an arc of 0.01 gets
  10 times as many divisions as one of 1, and a sphere 10 times as many triangles: 336 instead of 34
  for an arc of 1.5 rad at 2.5e-4 of the radius. `circle_arc` in `truck-modeling` leaves the
  normal axis of the transform at length 1. `linear_scale_bound` in
  [processor.rs](truck-geometry/src/decorators/processor.rs) includes it, so below a radius of 1 the
  tolerance is not divided by the radius. Meshing takes almost all the time of
  Booleans on small spheres. Intersecting one of radius `r` with a box from its center to
  `(r, r, r)` at `tol = 2.5e-4 * r` takes 0.2 s at `r = 1` and 4.5 s at 0.01. A fix changes the
  meshes of all arcs below 1, so replay the captured cases.
- **Mesh tolerances below 1e-6.** `try_triangulation`, `triangulation_with_diagnostics` and
  `robust_triangulation_with_diagnostics` return a `Result` but panic at a tolerance between 0 and
  1e-6, like `triangulation`. They must still accept empty solids. Booleans, partitions and sweeps
  check it themselves, in `try_mesh` of `transversal/integrate/mod.rs`. Look for other callers.
- **Contacts far from the origin.** Where a segment passes through the edge that two triangles of
  size 1 share, `extract_interference` and `collide_with` miss it in 3% to 13% of the cases at 1e4
  to 1e6 from the origin. Their margin around an edge is smaller than the roundoff there.
  `precise_interference`, which Booleans try first, misses none.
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
