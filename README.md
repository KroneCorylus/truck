# truck

A B-rep CAD kernel in Rust, forked from [ricosjp/truck](https://github.com/ricosjp/truck) at
`efe39930` (2026-08-31). This fork has one consumer, our parametric CAD application, and
changes for it. We rewrite parts and change APIs whenever that makes the kernel faster,
simpler or more robust. It does not track upstream.

[AGENTS.md](AGENTS.md) holds the priorities and rules for working here. Read it before
changing anything.

## Crates

| Crate | Contents |
| --- | --- |
| `truck-base` | Basic structs and traits: cgmath, curve and surface traits, tolerance, diagnostics |
| `truck-geotrait` | Geometric traits: `ParametricCurve`, `ParametricSurface`, and so on |
| `truck-geometry` | Knot vectors, B-splines, NURBS and derived geometry |
| `truck-topology` | Vertices, edges, wires, faces, shells and solids |
| `truck-modeling` | Modeling builders and the curve and surface enums |
| `truck-shapeops` | Booleans, fillets, chamfers and local operations |
| `truck-meshalgo` | Tessellation and mesh algorithms |
| `truck-polymesh` | Polygon mesh data structure |
| `truck-stepio` | STEP import and export |
| `truck-hlr` | Hidden-line projection of a solid onto a plane |
| `truck-drafting` | 2D drafting on truck geometry and topology |
| `truck-assembly` | Assembly structures |
| `truck-platform` | Graphics utilities on wgpu |
| `truck-rendimpl` | Rendering of shapes and meshes on `truck-platform` |
| `truck-js` | WebAssembly bindings |
| `truck-derivers` | Derive macros |
| `truck-benchmarks` | CPU benchmarks of public operations |

## Documentation

- [TASKS.md](TASKS.md): open work and how it is split across agents.
- [DIAGNOSTICS.md](DIAGNOSTICS.md): error codes and the `try_*` APIs.
- [BENCHMARKS.md](BENCHMARKS.md): how to measure performance, and reference numbers.
- [CHANGELOG.md](CHANGELOG.md): every change, with breaking changes marked.
- [Fillet/chamfer audit](audits/fillet-chamfer/catalog.html): OCCT cases, required geometric outcomes, Truck/Pieza feature coverage and reproduction commands. Open the HTML locally for the searchable viewer.
- Crate docs: `cargo doc --open -p <crate>`.

## Building and testing

```bash
git submodule update --init   # STEP fixtures in resources/
cargo test -p truck-shapeops
```

### CPU kernel tests

Run from the Truck workspace. The first command needs only Cargo. The other two
use `cargo-nextest` and continue after failures.

```bash
cargo test --release -p truck-shapeops --test kernel_reference
cargo kernel-test -E 'binary(kernel_reference)'
cargo kernel-test
```

The first command runs the regular [reference cases](truck-shapeops/tests/kernel_reference).
The second adds the `kernel-reference` feature, including oblique cylinders,
additional prism intersections and SMLib modeling cases. To run one without nextest, use
`cargo test --release -p truck-shapeops --features kernel-reference --test kernel_reference crossings::three_oblique_cylinders -- --exact`.

The last command runs the extended cases plus unit and integration tests across
the twelve CPU kernel crates. GPU tests, doctests and benchmarks run separately.
The reference cases use native Rust geometry and local fixtures. No external
kernel, DRAW interpreter or fixture download is needed for those cases.

| [SMLib v2.0.0 suites](https://github.com/NVIDIA-Omniverse/usd-brep/blob/v2.0.0/tests/prog_test/src/prog_test.cpp#L50-L68) | [OCCT V7_9_3 groups](https://github.com/Open-Cascade-SAS/OCCT/tree/V7_9_3/tests) | Where to look in Truck |
| --- | --- | --- |
| topology, primitives | geometry, mkface | `truck-topology`, `smlib::mirrored_*`, `prisms` |
| booleans | boolean | `occt`, `prisms`, `crossings`, `boolean.rs` |
| fillets, defeature | blend, chamfer | `smlib`, `modeling`, `delete_features.rs`, `chamfer.rs` |
| offset, local-ops | offset, draft, feat | `modeling`, `local_ops.rs`, `curved_shell.rs` |
| sweeps | pipe, prism, thrusection | `smlib`, `modeling`, `sweep.rs`, `loft.rs` |
| healing, stitch, brep-import | heal, sewing, de/step | `modeling`, `sewing.rs`, `imported_*`, `truck-stepio` |
| tessellation | mesh | `truck-meshalgo`, `truck-polymesh`, closed meshes and signed volumes in `common` |
| trimmed-surfaces, ssi-analytic, ssi-advanced, section-advanced | geometry, lowalgos | `sections`, `intersect.rs`, `truck-geometry` |
| cci-advanced | lowalgos | `sections::close_rim_crossings`, `truck-geotrait` curve solvers |
| silhouette-advanced | hlr | [Parallel projections](truck-hlr/tests/project.rs) |
| unit | numerical and input validation | `truck-base`, `truck-geotrait` and crate unit tests |

Test IDs in `occt` and `prisms` refer to [boolean/bcommon_simple](https://github.com/Open-Cascade-SAS/OCCT/tree/V7_9_3/tests/boolean/bcommon_simple).
Repeated geometries with the same operand order share a test, for example
`a1_d3`. The box matrix also checks union and both subtraction orders.
Other groups use selected examples and equivalent Truck operations. STEP exercises
the import path, the two close curve crossings use local solver seeds, and the
silhouette cases use parallel views. Vendor-specific file readers, a global
curve solver and perspective projection are outside those checks.

### Converting OCCT Boolean tests

The [converter](truck-shapeops/scripts/occt_boolean.py) reads individual DRAW
fixtures or directories such as `tests/boolean/bcommon_simple`. Use Python 3.9+
with a matching OCCT checkout and `DRAWEXE` with the MODELING plugin on PATH.
The commands below assume the default Cargo target directory. Set `OCCT` to
the checkout root.

```bash
cargo build --release -p truck-shapeops --example replay_occt_boolean
python3 truck-shapeops/scripts/occt_boolean.py \
  --replay target/release/examples/replay_occt_boolean \
  "$OCCT"/tests/boolean/*_simple > target/occt-boolean.jsonl
```

The script translates supported commands into numeric construction steps.
It sends only reconstructed geometry commands to DRAW and checks the reference
area against the original `checkprops`. Each JSON line stores the fixture ID,
steps, expected area, signed volume and genus of every shell. DRAW computes
the volume by numerical integration. For shell genus, the converter counts
connected boundary components on each face, grouping wires that share vertices
and discounting degenerate edges at poles. The parser supports boxes, degree-one NURBS
boxes, spheres, cylinders, cones, tori, placed primitives, straight and circular
profiles, selected revolutions, rigid placements and Boolean chains. It also
handles selected box edges for fillets, half-space clipping and extraction of
a single reversed cavity shell. A mismatch between DRAW and the upstream area
or an invalid shell genus rejects the fixture before replay. Arbitrary Tcl,
per-subshape tolerance changes, face-only outputs and composite solids are
outside this subset.

Without `--replay` the script only converts. With it, each case runs in an
isolated process with a timeout. Diagnostics, mismatches, timeouts and
unsupported fixtures go to stderr and produce a nonzero exit status. A saved
corpus can be replayed without DRAW or Python.

```bash
target/release/examples/replay_occt_boolean < target/occt-boolean.jsonl
python3 -B -m unittest discover -s truck-shapeops/scripts
```

The [runner](truck-shapeops/examples/replay_occt_boolean.rs) checks geometry,
shell topology, closed tessellation, signed volume and coverage of all faces.
It compares mesh area with the upstream value within 0.2% plus the modeling
tolerance. The mesh chord tolerance is `0.0001 * sqrt(area)` clamped to
`[0.00025, 0.05]`. Analytic reference tests continue to use their own exact
volumes and feature-specific tolerances.

## Replaying captured fillets and chamfers

Run `cargo run --release -p truck-shapeops --example replay_occt_blend -- PREFIX`
in a working copy of the capture. The runner reads `PREFIX.input.json` and
`PREFIX.input.step`, writes `PREFIX.truck.json` and, when export succeeds,
`PREFIX.truck.step`. An optional second argument names a corner preference file
bound to the exact input pair.

The runner calls [`Table::to_repaired_solid`](truck-stepio/src/in/repair.rs)
on captured inputs. It allows a vertex displacement of up to `1.1e-4` and
edge displacement or support extension of up to `5e-6`, in file length units.
The bounds are checked by sampling. The `result.input_repairs` array identifies
each changed STEP entity and its displacement, including when trimming later
fails. An empty array means no reconstruction was needed. The
`input_unchanged` check compares the imported solid before and after modeling.
Output round trips use strict STEP conversion.

To run all 13 import regressions, set `TRUCK_OCCT_CAPTURES` to the absolute
path of the unpacked [exact-knot capture](audits/fillet-chamfer/capture/2026-10-24-exact-knots/)
containing the `chamfer` directory, then run
`cargo test --release -p truck-stepio --test import_repair -- --include-ignored`.

## License

Apache License 2.0, inherited from upstream. See [LICENSE](LICENSE).
