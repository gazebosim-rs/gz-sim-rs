<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Earlier weight transfer on a ten-step walk

[Watch the three landings in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12066%2F) · [Watch the entire walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12067%2F) · [Download both replays](cruising-foot-replay.tar.xz)

Orange shows the walking controller from [main at 993aa9fb](https://github.com/gazebosim-rs/gz-sim-rs/commit/993aa9fb924fd8ffe25a4d09549db621e628527c). Teal shows the new controller. Both robots walk terrain 23003 from the same initial state, with 1 ms physics and actuator ticks. On step eight the left foot takes weight earlier with two steps still ahead. When it returns on step ten, the motors use its measured footprint to limit sliding. This release enables the response on that handoff, with two further placements in the plan. On the matched 11- and 12-step walks the eighth landing retains the preceding controller’s response.

![Paired gz-web-rs humanoids and measured ground reaction during the eighth landing](cruising-foot-replay.jpg)

Pause at **22.996 s**. The green lamp rises for the first 30 ms in which the landing foot continuously supports at least 10% of body weight. The two colored beads below it follow the individual feet’s upward reactions. The white marks indicate 10% of body weight and the top of each scale represents one body weight. The robot and the gauge move on the original simulation clock.

Step ten’s left touchdown is at **29.076 s**. The yellow gauge shows the horizontal reach correction commanded by the footprint controller, magnified 100 times and capped at a display height of 0.30 m. Pause at **29.588 s** to see the largest sampled correction. The preceding handoff reached 80.781 mm/s and the largest recorded horizontal correction was 1.9369 mm. Only the robot’s display-lane offsets and the indicator gauges are added to the measured poses.

## Measured landings

The paired values list the main baseline first and the cruising controller second. Time to take weight is measured from each robot’s own touchdown. Peak ground impulses cover the first second after that touchdown and include both feet at the same time.

| Placement and foot | Touchdown on the shared clock | Time to take weight | Combined 1 ms peak | Combined 20 ms peak |
| --- | ---: | ---: | ---: | ---: |
| 8, left | 22.913 / 22.913 s | 87 → 83 ms | 2.678271 → 2.678271 N·s | 19.031527 → 19.028113 N·s |
| 9, right | 25.996 / 25.996 s | 21 → 20 ms | 1.262133 → 1.232431 N·s | 15.835898 → 15.831780 N·s |
| 10, left | 29.076 / 29.076 s | 63 → 62 ms | 1.158908 → 1.065277 N·s | 16.897183 → 16.834947 N·s |

Loaded contact travel integrates the impulse-weighted tangential speed of the contact points on each foot while it supports more than 1 N. During the tenth landing’s first second, measured left / right travel fell from **4.607930 / 3.045895 mm** to **4.522209 / 3.006604 mm**. Over the full 32-second walk it fell from **90.094441 / 55.135074 mm** to **89.422823 / 54.895347 mm**. The archive includes individual-foot peaks and travel for all ten landings.

## Play locally

Extract the bundle in the simulator checkout. Start [the gz-web-rs frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Run either server command and open its matching link above. The two commands may run simultaneously in separate terminals.

```sh
out=artifacts/cruising-foot-playback
mkdir -p "$out"
tar -xJf docs/measurements/local-manipulation/cruising-foot-replay.tar.xz -C "$out"
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  "$out/landing" --server --replay --web-viewer 12066
```

```sh
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  artifacts/cruising-foot-playback/walk --server --replay --web-viewer 12067
```

To rerun the native experiment and write both the cushioned and planted lanes, use a fresh output directory.

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  artifacts/cruising-foot-local --unseen-seed 23003 \
  --cushion-recontact --follow-through=2 --benchmark
```

The simulator reran each native course after reset. The visual sampler separately checked all **32,000** intervals against each native CLI recording, including both feet’s ground impulses and loaded sliding. It matched **22,435** poses per lane against the original 50 ms replay. gz-web-rs verified all **415** focused frames and **629** full-walk frames via WebGPU, checking **35,690** and **54,094** rendered poses and shapes. The bundle includes the paired archives, native SDF and per-lane results, the Rust replay tools, and the readback and source hashes.
