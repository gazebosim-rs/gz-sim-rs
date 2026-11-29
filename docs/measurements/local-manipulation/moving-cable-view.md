<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Watch a gripper weigh a cable and set it on a rising shelf

The purple cable weighs 22 g. On the left, the jaws lift it 186 mm and weigh it at 21.99 g. On the right, the jaws stay open. Their zero reading stops the carry, and the cable stays on the pickup table. The film pairs actual gz-web-rs frames at the same simulated time. The numbers beneath each view are the vertical contact loads on the cable during that millisecond.

[![At 8.12 s the delivery cable hangs from the jaws above the obstacle, while the missed cable remains on the pickup table](moving-cable-view.jpg)](moving-cable-view.mp4)

[Play the 15-second comparison](moving-cable-view.mp4) · [Download both native recordings](moving-cable-view.tar.xz)

## Open the trials in gz-web-rs

Press **Play** in the viewer. Move the pointer over the viewport and press **1** for the front elevation used in the film. Light purple marks the cable particles, orange the jaws and green the receiving shelf. Both runs use two cable substeps per 1 ms robot update.

| Recording | What happens |
| --- | --- |
| [Successful handoff](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11576%2F) | Weighing finishes at 5.400 s. At 10.653 s the cable first loads the shelf, which is travelling upward at 14.25 mm/s. At 10.751 s the jaws start opening. By 14.000 s the shelf bears 0.21582 N and the jaws bear zero. |
| [Open-jaw control](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11577%2F) | At 5.400 s the gripper measures zero. The robot stays above the pickup table. The empty receiving shelf still rises, and the table carries the cable throughout. |

The recordings include the exact weight decision and final state, plus first shelf contact and release in the successful trial. At first contact the shelf supplied 0.406 N upward for one millisecond. After the transient, the shelf reaction settled to the cable weight. Motion, reaction and settling were also measured with one and four cable substeps. [Force measurements at all three resolutions](moving-cable.md) · [Sag and stretch benchmark](cable-support-reference.md)

## Replay on another machine

From the simulator checkout, unpack the recordings. The archive SHA-256 is `af301f2841be136533a4f544f1613a64a9a165c6258372a15ac61c61f6c31f63`.

```sh
mkdir -p target/cable-replays
tar -xJf docs/measurements/local-manipulation/moving-cable-view.tar.xz -C target/cable-replays
bundle=target/cable-replays/moving-cable-view
(cd "$bundle" && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --locked --release --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  "$bundle/delivery/replay" --server --replay --web-viewer 11576
```

Serve the gz-web-rs frontend on port 8082 and open **Successful handoff** above. To view the control, serve `"$bundle/open/replay"` at port 11577 in a second terminal. The installed preview contains the two recordings under `share/gz-sim/moving-cable-view`. [Frontend setup](../../LOCAL_CPU_MVP.md#watch-the-recordings) · [Run a fresh cable transfer](../../LOCAL_CPU_MVP.md#place-a-cable-on-a-moving-platform)

## Check the frames against the physics

The Rust verifier checked all **406 frames** in Chrome's WebGPU viewer and reset each replay to time zero. It compared 10,962 displayed shape and pose records with the native archive, all 4,466 cable particle centers with the separately sampled material state, and the moving shelf height in every frame with the independently recorded rigid body. Each `samples.jsonl` contains the original 1 ms trace rows at the displayed clocks. Each `browser.json` contains capture times, contact loads and the verification counts.

With the frontend and delivery replay server running, execute this from the simulator checkout using a fresh output directory.

```sh
trial=target/cable-replays/moving-cable-view/delivery
RUSTC_WRAPPER= cargo run --locked --release --manifest-path tools/physics-audit/browser/Cargo.toml \
  --bin rocking-foot-viewer-check -- "$trial/replay" "$trial/frames.json" \
  target/cable-replays/verified-delivery 11576
```

The browser check defaults to `/opt/google/chrome/chrome`. Set `GZWEB_CHROME_BIN` to use a different Chromium installation with WebGPU support.
