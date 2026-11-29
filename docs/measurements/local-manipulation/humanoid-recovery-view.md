# Watch the humanoid recover from a 60 N push

The same robot receives the same sideways chest push while its right foot is in the air. At 7.686 s the ordinary run falls. When the solver takes smaller contact steps during threatened weight transfers, the robot stays upright, completes all four placements and finishes standing with both feet on the raised platform.

[![At 8.80 s the ordinary humanoid is down and the selectively refined humanoid is standing](humanoid-recovery-view.jpg)](humanoid-recovery-view.mp4)

[Play the side-by-side film](humanoid-recovery-view.mp4) · [Open the ordinary fall in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11585%2F) · [Open the automatic recovery in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11586%2F)

The film shows paired gz-web-rs captures at the same simulation time. Each foot load is the measured vertical impulse divided by the 1 ms public step. “On sill” gives the part carried by the 5 mm platform. The torso angle is measured from upright. The push acts from 3.380 to 3.460 s. At 3.412 s the automatic run first requests four contact steps per millisecond. The world and all 3,413 public observations through that point match byte for byte.

| Simulation clock | Ordinary contact | Automatic weight-transfer refinement |
| --- | --- | --- |
| First right-foot landing | 3.572 s | 3.581 s |
| 7.680 s, just before the ordinary fall criterion | Torso tilted 34.0°, zero load on the platform | Torso tilted 1.2°, platform carrying 177 N |
| 8.800 s | Robot on its side, pelvis 119 mm above the floor | Torso tilted 0.6°, pelvis 882 mm above the floor |
| 30.000 s | One of four planned placements completed | All four completed, both feet on the platform |

The automatic run refined 2,350 of the 30,000 public steps across two intervals, from 3.412 to 3.794 s and from 23.857 to 25.825 s. The controller still updated once per millisecond. This recording shows one pair of runs. Chromium played and reset all 3,800 frames across the two recordings and verified 125,400 visual poses and shapes. An independent Rust check matched both feet, pelvis height and torso tilt in every frame against the millisecond physics trace.

## Run the scenes

Use fresh trial directories. The ordinary command runs the continuous dynamic backend. Adding `--auto-transfer` enables observation-driven refinement. Press **Play** in gz-web-rs. For the film’s side view, select the pelvis visual, focus it with **F** over the scene, press **3**, and zoom out until both feet fit.

```sh
export RUSTC_WRAPPER=
cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- \
  target/walk-ordinary --continuous --push-n=-60
cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- \
  target/walk-recovery --continuous --push-n=-60 --auto-transfer --reference-substeps 4
cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  --server --replay --web-viewer 11586 target/walk-recovery/replay
```

## Play the recorded runs on another machine

The archive contains both native replay streams, scene definitions, the refined intervals and physics readings for every displayed frame. Extract it and run the replay server. Serve the gz-web-rs frontend on port 8082 and open the corresponding viewer link above. [Download the portable recordings](humanoid-recovery-view.tar.xz) · [Frontend setup](../../LOCAL_CPU_MVP.md#watch-the-recordings)

```sh
mkdir -p target/walking-recordings
tar -xJf docs/measurements/local-manipulation/humanoid-recovery-view.tar.xz -C target/walking-recordings
recordings=target/walking-recordings/humanoid-recovery
(cd "$recordings" && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  --server --replay --web-viewer 11586 "$recordings/recovery"
```

To view the fall alongside the recovery, start the same server in a second terminal with port `11585` and recording directory `target/walking-recordings/humanoid-recovery/ordinary`. Each server accepts one viewer at a time. Close any other tab using the same port and reload if the viewer shows a WebSocket connection error. The replay pages have independent playback controls. Use the film for a synchronized comparison.
