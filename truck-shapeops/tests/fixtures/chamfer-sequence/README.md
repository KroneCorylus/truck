# Chamfers across an earlier bevel

The STEP inputs and selection data are unchanged OCCT 7.9.3 captures from
`2026-10-24-exact-knots`. The two prefixes correspond to
`chamfer/equal_dist_sequence/C1/capture/002.input.*` and
`chamfer/dist_dist_sequence/C1/capture/008.input.*`.
`dist_angle-007.step` is `chamfer/dist_angle_sequence/C1/capture/007.input.step`. It is used by
`tests/spline_rim_reach.rs`, which measures the setback and the angle in sections normal to the rim.

The replay tests check both wire directions and sample material on either
side of the native bevel at two stations. The parabolic example in
`tests/d_c1_continuation.rs` checks the same construction against an
independently integrated volume and the exact normal section.
