# Exact rounded-rim chamfers

Base `b4155265`. A planar rim bounded by perpendicular planes and coaxial convex cylinders
now chamfers exactly: planar strips, cones (`RevolutedCurve` of a line) and circular contacts
copied from the rim curves. Before, the tangent-chain path fitted cubic contact curves and a
ruled B-spline. Those were within 1e-7 of the exact geometry, but OCCT rebuilt their
parameter curves on STEP import with a 7.4e-7–8.8e-7 parameter drift. That failed exact
QA for the ordinary control document. The exact builder already existed for corners that an
inset consumes; it now runs first for every `TangentProjection` rim chamfer, and the fitted
path remains the fallback.

## OCCT exact QA, ordinary control

`ordinary-1.stp` (kept in `target/exact-rim-chamfer-20261107`; STEP files are gitignored) is exported by `cadc` (app `c88646c`, this kernel change) from the ordinary
control document: a 10 mm cube, four r=1 vertical fillets and a 0.2 mm chamfer around the
top rim. It holds only `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `LINE` and
`CIRCLE` geometry. After `DRAWEXE stepread`/`writebrep`, the exact checker reports
`exact_valid 1` (`ordinary-exact.log`). The per-edge probe (`ordinary-details.log`) has no
witness over 80 edge/face pairs. The earlier run (`target/ordinary-qa-20261107`) failed four
pairs.

## Matched timing

`examples/rim_chamfer_matched.rs` and `occt/rim_chamfer_matched.cpp` build the same filleted
cube natively, untimed. They time only the chamfer of the whole top rim, at `d` × `d`, with
Truck tolerance 0.001. OCCT 7.9.3 uses `BRepFilletAPI_MakeChamfer::Add(d, d, edge, top)`,
which propagates along the tangent chain.

Both runners check repeatable output and an unmutated input. Truck checks geometric
consistency and that its 1e-4 mesh volume is within 1e-4 × mesh area of the exact volume.
OCCT checks `BRepCheck_Analyzer` (exact) and that its B-rep volume is within 1e-6 of the
exact volume.

`run.py` ran 5 rounds × 50 samples per engine and distance, after one warmup, alternating
engine order. Each process was pinned to core 2 (`taskset -c 2`, Ryzen 9 7950X3D), with
`RAYON_NUM_THREADS=1` and OCCT's pool at one thread. Median of round medians:

| d | Truck after | Truck before (`b4155265`) | OCCT 7.9.3 |
|---|---|---|---|
| 0.2 | **0.815 ms** | 17.547 ms | 1.137 ms |
| 0.5 | **0.806 ms** | 17.095 ms | 1.138 ms |

P95 and maxima are in `summary.txt`; raw samples are in `records.jsonl`. Binary and source
hashes are in `hashes.txt`. The binaries and the OCCT runner stay in
`target/exact-rim-chamfer-20261107`.

## Geometry change

Face and edge counts are unchanged everywhere. The fitted and exact results agree to within
the 1e-7 fitting contract. Only the `knurled-bushing` corpus body changed its display-mesh
volume, from 7361.566325 to 7361.078081. Its exact volume, with the knurl suppressed, is
7734.320963. Fine meshes converge on it from both versions:

| Mesh tolerance | Before error | After error |
|---|---|---|
| 0.002 | −1.088 | −2.289 |
| 0.0005 | −0.272 | −0.585 |

This is chord error on the analytic faces, within the tessellation contract.
