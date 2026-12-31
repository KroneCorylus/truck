# F9 classification inputs

- `source.step` is the captured input of OCCT V7_9_3 `tests/blend/simple/F9`, before its
  radius-10 fillets. The script builds it from a parabola, a polyline and a prism, and reads no
  data file. It is identical to `blend/simple/F9/capture/001.input.step` in
  `audits/fillet-chamfer/capture/2026-10-24-exact-knots/artifacts.zip`.
- `truck.step` is Truck's own STEP output of the two fillets on that input, from the capture
  replay of 2026-11-04.

`f9_classifier.py` checks the SHA-256 of both files, so do not regenerate or reformat them.
