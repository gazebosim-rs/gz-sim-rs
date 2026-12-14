<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Checking the load when a foot makes contact again

Run both walking controllers on the same terrain, with a fresh directory for each execution order.

```sh
export RUSTC_WRAPPER=
cargo run --release --locked -p gz-sim-cli --example terrain_walk -- \
  recontact-trials --cushion-recontact --unseen-seed 1559 --unseen-seed 3167 --unseen-seed 6863 --benchmark
cargo run --release --locked -p gz-sim-cli --example verify_footholds -- \
  recontact-trials --cushion-recontact --cohort holdout --require-timing
```

Add `--baseline-first` to the recorder to reverse the order. The previous courses use seeds 1373, 3259 and 8087 and the verifier option `--cohort previous`. Seed 73 uses `--cohort development`. Each output contains the target and measured position, physical loads, motor telemetry and timing from the native walking simulation.

## What qualifies

The previous and reserved cohorts are scored separately. Both controllers must complete eight alternating placements on each of the three courses, pass the traversal and balance limits, and reproduce after reset. A missing walk suppresses the entire cohort score. The cushioned controller must also satisfy three criteria over those 24 placements.

1. Reduce the cohort's largest **combined upward normal impulse on both feet** over any 20 consecutive milliseconds in the first second after touchdown.
2. Establish sustained load on every landing foot by 400 ms. This takes 30 consecutive 1 ms samples each bearing at least 10% of the robot's weight.
3. Keep the mean absolute forward placement error below 1 mm.

The first-second clock starts at the first loaded interval following the step's longest swing. A foot is loaded when it receives more than 0.001 N·s of upward normal impulse in a 1 ms public step. The verifier checks the clock and both feet against the independent contact-transition log. At each reload it records the newly loaded interval and the following 19 intervals, including the full pulse for a reload on the last observed tick. All moving peak windows used for qualification fit entirely in the first second. Ties retain the first window.

Each window reports the left and right contributions and the change in vertical center-of-mass speed between its true boundaries. The total vertical support inferred from motion is `75 × (Δvz + 9.81 × duration in seconds)` in N·s. It includes the effects of vertical tangential forces and numerical error. The verifier locates the largest inferred 20 ms load separately and records the window with the largest absolute difference from the summed normal impulses. A stationary 75 kg robot needs 14.715 N·s over 20 ms.

For each foot the verifier integrates its normal-load-weighted contact witness speed once per public millisecond. It checks the individual deck contributions at each 50 ms trace sample. This gives the distance traveled tangentially relative to the supporting surface at loaded contact witnesses. A separate foot-position measure reports the largest forward or backward displacement of the foot link's origin.

The verifier reconstructs which actuator ticks should receive a cushion command from the native contact rows. It takes the foot's vertical center-of-mass velocity on the first unloaded interval after touchdown, reads the load from the preceding interval for each subsequent command, and checks the height, horizontal correction and load-share adjustment separately. It rejects deleted, shortened, delayed or incorrect commands even when the step's reported command count is edited to agree. A gentle first loss can legitimately produce zero commands.

On seed 6863 the second swing has 19 ticks of horizontal guidance between two consecutive replay frames. The original 50 ms evidence check rejected both completed walks. The final recorder writes the native guidance at 1 ms. The verifier checks every swing’s count and peak correction against those commands, checks the preceding foot position read by each command, and checks every decimated sample against the same native record. Both execution orders were repeated with the frozen controller.

## Recorded results

All 48 paired placements met the course, reset and sustained-support checks. Here each arrow goes from the original planted walk to the cushioned walk. Each cohort contains 24 placements.

| Measured quantity | Previous courses | Held-out courses |
|---|---:|---:|
| Largest combined 20 ms normal impulse (N·s) | 20.377 → 19.604 | 21.040 → 20.321 |
| Largest 20 ms support impulse inferred from motion (N·s) | 20.369 → 19.594 | 21.015 → 20.282 |
| Mean of the 24 individual peak combined 20 ms impulses (N·s) | 16.711 → 16.660 | 17.206 → 17.109 |
| Largest combined 1 ms normal impulse (N·s) | 2.939 → 3.964 | 3.587 → 5.530 |
| Landing-foot reloads throughout the first second | 26 → 31 | 23 → 26 |
| Mean loaded travel across both feet (mm) | 13.294 → 12.160 | 18.409 → 17.985 |
| Mean absolute landing position error (mm) | 0.4193 → 0.4175 | 0.4178 → 0.4182 |

The controller activated directly on one previous placement and two held-out placements. In each group, one step had a larger 20 ms peak and two had larger 1 ms peaks. On the development course the controller remained inactive and both walks produced the same 17.272 N·s maximum over 20 ms. No additional reserve seeds were used.

On previous seed 1373, placement 6 of the original walk, the maximum normal and inferred loads coincided at offsets +38 through +57 ms. They measured 20.3768 and 20.3690 N·s. The largest discrepancy on that step came later, over +463 through +482 ms. The normals summed to 13.4992 N·s and the center-of-mass motion implied 16.2519 N·s. The measurements describe whole-foot support on these courses. Individual contact pressures and material stresses require separate measurements.

Averaging the three course-specific changes in p95 public-step time, the previous courses took 39.9 µs longer with the original controller run first and 17.3 µs longer with the cushioned controller run first. The held-out courses took 23.5 µs and 173.4 µs less in the same orders. Each number comes from three paired timings on this machine. Per-course p95 values and the exact step numbers with higher pulses, slip or placement error appear in the [Rust verifier scorecard](recontact-scores.json).

All 24 verifier example tests passed in the optimized workspace build. LLVM measured 453 of 456 changed executable verifier lines (99.34%) and 783 of 793 changed verifier regions (98.74%). The six completed courses reproduced their physical records in both execution orders.
