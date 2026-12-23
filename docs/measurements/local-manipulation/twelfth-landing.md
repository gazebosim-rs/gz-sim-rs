<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Weight transfer on a twelve-step walk

[Watch the final five placements in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12070%2F) · [Watch all twelve steps](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12071%2F) · [Download the recordings](twelfth-landing.tar.xz)

Orange shows main at `c214fa0f` and teal shows the updated release. Both robots walk terrain 23003 from the same starting state at a 1 ms step. The left foot begins carrying weight on step eight while four placements remain. [Baseline source](https://github.com/gazebosim-rs/gz-sim-rs/commit/c214fa0f953c01b650e47933242216d05a7bb5d9)

![Paired gz-web-rs view, twelfth landing impulses and loaded foot travel](twelfth-landing.jpg)

On the final return the controller uses the measured forward position of the landing foot, damps its roll, and lets the other knee bend slightly while both feet carry weight.

The green lamp rises when the landing foot begins 30 consecutive milliseconds carrying at least 10% of body weight. On step eight it rises at **22.996 s** in teal and **23.000 s** in orange. On each stand the three beads show the vertical reactions of the left foot, the right foot and both together. Each white mark indicates 10% of body weight. The top of each scale is twice body weight.

On the twelfth placement the left foot lands at **35.041 s** in teal. Pause at **35.041 s** in the orange lane and **35.042 s** in teal to see the beginning of each run's heaviest 20 ms push. Step through those windows to see how the load moves between the feet. The bundle also marks the 1 ms and 20 ms peaks for each foot separately.

## Measured landings

Each pair of numbers gives the main baseline followed by the release. Support onset is measured from each lane's own touchdown. Peak impulses and travel cover the first second after that touchdown.

| Placement | Time to bear weight | Landing foot, peak 1 ms impulse | Both feet, peak 20 ms impulse |
| --- | ---: | ---: | ---: |
| 8, left | 87 → 83 ms | 1.8860 → 1.8860 N·s | 19.0315 → 19.0281 N·s |
| 9, right | 21 → 20 ms | 0.7821 → 0.7695 N·s | 15.8359 → 15.8318 N·s |
| 10, left | 63 → 62 ms | 0.7308 → 0.7307 N·s | 16.8972 → 16.8349 N·s |
| 11, right | 37 → 37 ms | 0.7840 → 0.7776 N·s | 15.8578 → 15.8526 N·s |
| 12, left | 46 → 45 ms | 0.7756 → 0.7674 N·s | 16.1206 → 16.0450 N·s |

On the final landing the individual foot peaks can occur at different times. The combined channel always sums the forces in the same window.

| Foot | Peak 1 ms impulse | Peak 20 ms impulse | Sliding in the first second | Sliding over the whole walk |
| --- | ---: | ---: | ---: | ---: |
| Left | 0.7756 → 0.7674 N·s | 14.7015 → 14.6980 N·s | 2.004 → 1.978 mm | 99.796 → 99.013 mm |
| Right | 0.7637 → 0.7473 N·s | 13.7774 → 13.7160 N·s | 5.193 → 5.173 mm | 61.301 → 60.982 mm |

[Read the matched measurements and qualification results](twelfth-landing-measurements.json).

## Run the replay locally

Start the gz-web-rs frontend on port 8082. Extract the measured replay in the simulator checkout, start the server, then open the focused link above. [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
out=artifacts/twelfth-landing-playback
mkdir -p "$out"
tar -xJf docs/measurements/local-manipulation/twelfth-landing.tar.xz -C "$out"
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  "$out/landing" --server --replay --web-viewer 12070
```

To watch the full walk, serve `"$out/walk" --server --replay --web-viewer 12071` and open the full-walk link. To reproduce the native walk, run the example in a fresh output directory.

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  artifacts/twelfth-landing-native --unseen-seed 23003 \
  --cushion-recontact --follow-through=4 --benchmark
```

The sampler checked the load and sliding speed on each foot through all 38,000 simulated intervals per lane and matched 26,635 poses per lane against the native recording. gz-web-rs read back all 766 focused frames and 1019 full-walk frames through WebGPU, including both the body poses and their shapes. The bundle includes both replay archives, the original course, Rust generators, measurements and checksums.
