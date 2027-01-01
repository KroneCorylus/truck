# Unequal cone chamfers

STEP inputs from the exact-knot capture of OCCT 7.9.3 `chamfer/dist_dist`. Together they cover
14 tests: `frustum` is B3, B4 and C1; `pit` is C2, C3 and C4; `quarter-c6` is C6 and C7;
`quarter-d1` is D1 and D2; `quarter-d5` is D5 and D6; `quarter-d9` is D9 and E1.

`cone_setback_tests` in `examples/replay_occt_blend.rs` checks them against the exact meridian
section. Native output is not the reference. `ChFiKPart_MakeChamfer` for a plane and a cone uses
`Abs(Dis2 - Dis1 * sincon)`, which loses the sign when the chamfer meets the cone at an obtuse
angle, so the first distance comes out short (0.109384 for a requested 0.2 in C6).

Converting the same solid to NURBS takes OCCT's general path. It gives the requested distances only
in the eight quarter tests, within 4.2e-5, where the rim becomes a spline of one span. The full
rims of `frustum` and `pit` become splines of three spans. There its contacts are off by up to
0.0074 in B3, B4 and C1 and 0.0037 in C2, C3 and C4, so it is no witness for these six. See the
[size check](../../../../audits/fillet-chamfer/capture/README.md#chamfer-sizes).
