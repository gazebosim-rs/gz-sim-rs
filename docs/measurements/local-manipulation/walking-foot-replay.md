<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Watch the ninth step in gz-web-rs

On course 23003, the left foot began bearing weight 4 ms sooner while walking continued, and the right foot carried weight 1 ms sooner on the following step. Both feet slid less across the 29-second walk. Orange shows the 1.4.0 controller. Teal shows the final walking controller. After a qualifying bounce on the second-to-last placement, it cushions the landing knee. During the following placement it adjusts the bracing knee and ankle. Earlier partial returns use the previous moving-step response. [Longer-walk comparison](walking-foot-horizon.md)
[Watch the two landings](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12064%2F) · [Watch the nine-step walk](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12065%2F) · [Download the replay](walking-foot-replay.tar.xz)

![Side-by-side native gz-web-rs view, measured force under the left foot and sliding over the complete course](walking-foot-replay.jpg)

Pause at **22.996 s** to see the first sustained left-foot support on the teal robot. A green light rises above its dark housing for the first 30 ms continuously carrying at least 10% of body weight. The colored bead below the lamp tracks right-foot sliding since the eighth touchdown, with 5 mm between white marks. The colored chests and sideways offsets distinguish the two runs. The feet and leg joints follow the recorded native poses.

| Measurement | 1.4.0 | Walking controller |
| --- | ---: | ---: |
| Left touchdown, step 8 | 22.913 s | 22.913 s |
| Left foot starts bearing weight, after step 8 touchdown | 87 ms | 83 ms |
| Right touchdown, step 9 | 25.996 s | 25.996 s |
| Right foot starts bearing weight, after step 9 touchdown | 21 ms | 20 ms |
| Left / right peak 1 ms impulse, step 8 | 1.886 / 0.881 N·s | 1.886 / 0.881 N·s |
| Left / right peak 20 ms impulse, step 8 | 12.534 / 15.259 N·s | 12.476 / 15.259 N·s |
| Left / right loaded sliding, step 8 | 25.358 / 0.158 mm | 24.808 / 0.131 mm |
| Left / right peak 1 ms impulse, step 9 | 0.772 / 0.782 N·s | 0.770 / 0.769 N·s |
| Left / right peak 20 ms impulse, step 9 | 14.314 / 14.721 N·s | 14.247 / 14.711 N·s |
| Left / right loaded sliding, step 9 | 2.578 / 4.448 mm | 2.494 / 4.413 mm |
| Left / right loaded sliding, full 29 s | 83.394 / 52.042 mm | 82.780 / 51.840 mm |

Landing measurements use the first second after the touchdown in each run. Sliding integrates the magnitude of the terrain contact point’s velocity when the foot carries more than 1 N, weighted by each support’s upward impulse. The two replay lanes share a clock. The native forces and loaded sliding are identical through 22.960 s and first differ at 22.961 s.

The complete view starts at 0.001 s. The landing view starts at 22.875 s. Both sample at 1 ms through 22.895–23.040 s and 25.975–26.065 s and at 25 ms elsewhere after 22.875 s. The earlier approach is sampled every 250 ms. Each frame has 31 humanoid shapes per lane, four shared terrain shapes, and 16 display indicators. The browser verified 473 landing frames and 565 full-walk frames using WebGPU, including 38,786 and 46,330 pose/shape readbacks and reset to the original clock.

## Run the comparison

Extract the bundle from the simulator checkout. Set the path to the 1.4.0 installation and run either playback command in its own terminal. Start the gz-web-rs frontend on port 8082, then open the matching link above. Each playback port accepts one viewer at a time. To move that view to a different browser, close its existing tab first. [Frontend instructions](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
out=artifacts/walking-foot-playback
mkdir -p "$out"
tar -xJf docs/measurements/local-manipulation/walking-foot-replay.tar.xz -C "$out"
gz=/path/to/gz-sim-1.4.0
"$gz/bin/gz-sim-rs" "$out/landing" --server --replay --web-viewer 12064
```

```sh
out=artifacts/walking-foot-playback
gz=/path/to/gz-sim-1.4.0
"$gz/bin/gz-sim-rs" "$out/walk" --server --replay --web-viewer 12065
```

To simulate the updated controller and write a fresh nine-step recording, run the Rust example from this checkout. It also runs the planted control. The measured robot and terrain are included as SDF in the archive.

```sh
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  artifacts/walking-foot-local --unseen-seed 23003 --cushion-recontact \
  --follow-through --benchmark
```

The orange lane uses the 1.4.0 scene library at `1ca22a32` with nine steps. Its 29,001 records of ground impulse and sliding matched the independently recorded tagged reference. In both lanes the native release recorder also reproduced every foot impulse and loaded-slide sample and the 7,490 visual poses shared with the corresponding full-course CLI archive. The 1.4.0 lane was cross-checked against the previous controller’s matching CLI archive. A fresh capture from the final controller reproduced every replay byte. Its scene-source SHA-256 is `05af6dacaae150edf97d7bc2d4e57c8c9d87711607387fb82b1911e4db39e3cc`. The bundle includes both per-step result files, the two browser readbacks, and the controller source hashes. Bundle SHA-256: `c4cb3ba2f274f50d93a165783ed44220c0557437de69c284942f407d43c2ca5f`.
