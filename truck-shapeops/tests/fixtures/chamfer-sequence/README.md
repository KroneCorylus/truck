# Chamfers across an earlier bevel

The STEP inputs and selection data are unchanged OCCT 7.9.3 captures from
`2026-10-24-exact-knots`. The two prefixes correspond to
`chamfer/equal_dist_sequence/C1/capture/002.input.*` and
`chamfer/dist_dist_sequence/C1/capture/008.input.*`.

The replay tests check both wire directions and sample material on either
side of the native bevel at two stations. The parabolic example in
`tests/d_c1_continuation.rs` checks the same construction against an
independently integrated volume and the exact normal section.
