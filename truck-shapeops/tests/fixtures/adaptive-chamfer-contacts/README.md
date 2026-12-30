# Adaptive chamfer contact fixtures

Inputs 001 and 003 are byte-identical native C1 equal-distance sequence inputs
from audits/fillet-chamfer/capture/2026-10-20-tilted-cap-unequal/artifacts.zip.
They contain curved B-spline caps and extruded walls. Both exercise contact fitting.
The replay tests also use 003 to check the finished cut against independent
tangent projections on the original faces across multiple spline spans.
See truck-benchmarks/results/2026-10-20-adaptive-chamfer-contacts for parent
failures, source hashes, raw reference evidence and validation.
