<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Weight transfer on an eleven-step walk

[Watch the final four placements in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12068%2F) · [Watch the whole walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12069%2F) · [Download the replay bundle](longer-walk-replay.tar.xz)

Orange shows the controller from main at 01ef2cfa. Teal shows the updated controller. Both start from the same state on terrain 23003 and run at a 1 ms actuator and physics interval. The new controller lets the left foot bear weight earlier on step eight with three further placements planned. On the final step the right ankle damps the loaded foot's rotation as its sole rolls flat. [Baseline source](https://github.com/gazebosim-rs/gz-sim-rs/commit/01ef2cfa2dbf7bd6ea365003060f0a2f52cd1e79)

![gz-web-rs comparison and final right-foot ground reaction](longer-walk-replay.jpg)

At **22.996 s**, the teal lamp rises above its housing as the landing foot begins 30 continuous milliseconds with at least 10% of the robot’s weight. The orange lamp rises at **23.000 s**. The two colored beads in each lane track the individual feet’s vertical reactions. A white mark indicates 10% of body weight. Each full scale represents twice the robot’s weight.

On step eleven, pause at **32.084 s** to see the baseline peak in both feet’s combined load, then at **32.795 s** for the peak under the right foot alone. The yellow indicator moves sideways with the signed ankle motor correction at 8 metres per radian. Its largest absolute correction is 2.068 milliradians. Both robots’ joint and body poses come directly from the native simulation.

## Measured landings

Time to bear weight is measured from each lane’s own touchdown. Impulses cover the first second after touchdown. Each cell gives the main baseline followed by the updated controller.

| Step and foot | Time to bear weight | Landing foot, peak 1 ms impulse | Both feet, peak combined 1 ms impulse |
| --- | ---: | ---: | ---: |
| 8, left | 87 → 83 ms | 1.886013 → 1.886013 N·s | 2.678271 → 2.678271 N·s |
| 9, right | 21 → 20 ms | 0.782054 → 0.769470 N·s | 1.262133 → 1.232431 N·s |
| 10, left | 63 → 62 ms | 0.730788 → 0.730689 N·s | 1.158908 → 1.065277 N·s |
| 11, right | 37 → 37 ms | 0.783981 → 0.777594 N·s | 1.176124 → 1.132184 N·s |

Across the walk, integrated travel while loaded was 95.941 → 95.232 mm for the left foot and 56.066 → 55.767 mm for the right. The bundle includes the per-foot and combined 20 ms impulse windows and travel for each landing.

## Run locally

Start gz-web-rs on port 8082, extract the recordings, then run the chosen server and open its link above. [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
out=artifacts/longer-walk-playback
mkdir -p "$out"
tar -xJf docs/measurements/local-manipulation/longer-walk-replay.tar.xz -C "$out"
cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  "$out/landing" --server --replay --web-viewer 12068
```

For the full walk, use `"$out/walk" --server --replay --web-viewer 12069`. To run the physics again and record the updated controller, use a fresh output directory.

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  artifacts/longer-walk-local --unseen-seed 23003 \
  --cushion-recontact --follow-through=3 --benchmark
```

The sampler reran 35,000 native intervals per lane and checked both feet’s measured impulses and loaded slip speeds at every interval. It matched all 24,535 recorded body poses per lane on the CLI’s 50 ms output grid. The gz-web-rs WebGPU readback verified 564 focused frames and 798 full-walk frames, including every frame’s lifecycle catalog, body poses and shapes. The archive contains the recordings, course SDF, Rust replay generators, per-lane results and verification reports.

[Compare both feet across all 338 courses, including the unseen terrain and step timings](longer-walking-qualification.json).
