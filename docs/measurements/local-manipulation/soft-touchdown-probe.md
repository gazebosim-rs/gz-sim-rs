<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Where the load goes during a softer landing

The softer gait touched the ground earlier in both matched experiments and put less load on the landing foot. The standing foot carried more load over the next 100 ms. On the previously hard landing, the first touch was brief. A second, stronger contact followed 50 ms later, and even that contact produced less impulse than the tracked gait.

![Native gz-web-rs views and measured ground impulses from the same incoming robot state](soft-touchdown-probe.jpg)

## Two steps from the same incoming state

We selected step 4 on development course 73 because it had that course’s largest tracked 20 ms landing impulse. Step 6 on course 1601 had registered a 10.38 N·s landing in the previous experiment. Both are left-foot swings. These cases help explain how the change works. The separate [whole-walk experiment](soft-touchdown.md) measures its effect across new courses and changing treads.

The two runs of each case independently load the same SDF and reproduce the tracked approach at 1 ms intervals. Through liftoff, the example compares native poses and velocities for all 31 links, all 30 joint states and commands, and both feet’s loads. After measuring the first unloaded tick of the longest swing, one run enables the softer approach for that step. Both runs keep the horizontal touchdown target. The softer controller advances the descent and changes horizontal feedback while the foot is airborne.

| Course / step | Matched liftoff | First changed height command and native state | First contact, tracked → softer | Landing error, tracked → softer |
| --- | ---: | ---: | ---: | ---: |
| 73 / 4 | 9.942 s | 10.459 s | 11.081 → 11.016 s | +0.07 → −0.21 mm |
| 1601 / 6 | 15.957 s | 16.459 s | 17.051 → 16.900 s | +0.78 → −0.79 mm |

A foot counts as loaded above 0.001 N·s of upward ground impulse during a 1 ms step. Each column below starts at that run’s first loaded step and includes it. The rolling maximum checks every consecutive 20 ms within the first 100 ms, including brief unloading and recontact.

| Course / step | Gait | Landing foot, first 1 ms (N·s) | First 20 ms (N·s) | Largest 20 ms (N·s) | Landing foot, first 100 ms (N·s) | Standing foot, first 100 ms (N·s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 73 / 4 | Tracked | 1.534 | 5.043 | 5.043 | 12.20 | 63.36 |
| 73 / 4 | Softer | 0.169 | 1.852 | 1.996 | 8.85 | 65.18 |
| 1601 / 6 | Tracked | 2.946 | 10.379 | 10.379 | 28.22 | 48.49 |
| 1601 / 6 | Softer | 0.284 | 0.333 | 4.696 | 10.26 | 65.79 |

On course 73, the landing foot’s downward center-of-mass speed just before first contact fell from 153 to 29 mm/s. On course 1601 it increased from 215 to 251 mm/s despite the smaller first impulse. The softer foot touched on two of the first three ticks, unloaded, then carried weight continuously from 16.950 s. It moved 4.03 mm backward and 4.26 mm down over its first 100 ms of weight transfer. The tracked foot moved 0.37 mm forward and 0.58 mm down. The standing foot moved less than 0.05 mm in either run. These are displacements of the foot link origins. The recorded velocities refer to the foot centers of mass.

Comparing the same world clock shows how much timing matters. From 16.900 to 16.999 s, the tracked foot was still in the air and the other foot carried 73.13 N·s. During those same 100 intervals, the softer gait split 10.26 and 65.79 N·s between the landing and standing feet. Integrated ground impulses and the highest measured 1 ms load describe different portions of the landing. Neither measures an instantaneous peak force.

## Run the experiment and play the recordings

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example soft_touchdown_probe -- soft-probe
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  soft-probe/seed-1601-step-6/softened/replay --server --replay --web-viewer 9002
```

Use a fresh output directory. Open [the gz-web-rs viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) and press Play. For course 1601, inspect 16.900–17.150 s. To repeat the comparison on a second port, serve the sibling `tracked/replay` and change the viewer URL to match. `comparison.json` includes each foot’s impulse over the touchdown-aligned and common-clock windows. Each `trace.jsonl` records both feet and the body at 1 ms intervals throughout the selected step. Replay frames during the selected step are 5 ms apart.

## Verification

All four native probe replays and all six synchronized whole-walk replays played and reset in gz-web-rs using WebGPU. The viewer checked 6,486 frames and 337,917 poses and shapes. Independent checks reconstructed 192 landing-impulse totals from the per-deck millisecond contact data and checked the gauge heights and their first visible frames against those totals.

The paired native run, eight focused tests and seven CLI failure runs covered 537 of 561 LLVM regions (95.72%), 287 of 290 lines (98.97%) and all 32 functions across the probe, its contact measurements and its shared recording writer. Those counts exclude the test source files. Tests cover a false or mismatched liftoff state, late recontact, incomplete contact windows, and interrupted writes to a replay destination. The eight short tests can be run with `cargo test --release --locked -p gz-sim-cli --example soft_touchdown_probe`.
