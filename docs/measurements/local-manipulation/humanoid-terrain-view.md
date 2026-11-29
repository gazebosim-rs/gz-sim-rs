# Watch the humanoid cross a raised platform

The four-step humanoid crosses a 5 mm platform with both feet. A sideways chest push while one foot is in the air changes the outcome. The film pairs gz-web-rs captures at the same simulation time and shows the vertical load under each foot, the part carried by the platform, and the torso angle from upright. Each load is the signed contact impulse divided by the 1 ms measurement interval.

[![At 8.80 s the humanoid stands on the level floor and lies on its side on the raised platform after the same 60 N push](humanoid-terrain-view.jpg)](humanoid-terrain-view.mp4)

[Play the 28-second comparison](humanoid-terrain-view.mp4) · [Download six native recordings and their measurements](humanoid-terrain-view.tar.xz)

## Open a recording in gz-web-rs

Press **Play** in the viewer. To frame the robot, select the visual ending in **pelvis::shell**, move the pointer over the scene, press **F**, then scroll out until both feet are visible. Press **3** for the side view used to compare the falls. Each push acts toward negative world Y for 80 ms, from 3.380 to 3.460 s. All six controllers advance once per millisecond.

| Recording | What to watch |
| --- | --- |
| [Level floor, no push](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11570%2F) | Four steps and a stable final stance on level ground. |
| [5 mm platform, no push](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11571%2F) | The right foot first loads the orange platform at 4.711 s. The left follows at 11.756 s. |
| [Level floor, 60 N push](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11574%2F) | The robot recovers and finishes upright. |
| [5 mm platform, 60 N push](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11573%2F) | The right foot loads the platform at 3.572 s. The robot meets the recorded fall criterion at 7.686 s. |
| [5 mm platform, 120 N push](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11572%2F) | The larger push changes the landing. The right foot loads the platform at 3.465 s and the robot recovers. |
| [5 mm platform, 60 N push, 0.5 ms solver step](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11575%2F) | With the same push and controller clock, the right foot loads at 3.583 s and the robot recovers. |

The 60 N fall depends on solver resolution. The results qualify these individual runs and leave the physical boundary between a recovery and a fall unresolved. [Terrain measurements](humanoid-terrain.md) · [Push sweep and convergence checks](humanoid-push-envelope.md)

## Run the recording on another machine

Run these commands from the gz-sim-rs workspace. The archive's SHA-256 digest is `afa51de4386b4c11eda1dc7fc7121a3bcfa3ff3a37ce1061858e73e4c14f0102`.

```sh
mkdir -p target/humanoid-terrain
tar -xJf docs/measurements/local-manipulation/humanoid-terrain-view.tar.xz -C target/humanoid-terrain
recordings=target/humanoid-terrain/humanoid-terrain-view
(cd "$recordings" && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  --server --replay --web-viewer 11571 "$recordings/uneven"
```

Serve the gz-web-rs frontend on port 8082 and open the 5 mm platform link above. To inspect a different recording, use its archive directory (`level`, `uneven`, `level-push`, `adverse`, `recovered`, or `fine`) with the same port and reload the viewer. [Frontend setup](../../LOCAL_CPU_MVP.md#watch-the-recordings)

## Reproduce the measurements and browser check

The `checks` directory contains each outcome, the readings at each archived clock, the browser capture index, and the browser verification receipt. Across the six recordings, the Chromium WebGPU viewer displayed 4,526 frames. The verifier checked 147,852 visual poses and shapes and confirmed that resetting every recording returned to time zero. A separate Rust tool matched the two foot positions, pelvis height and torso tilt in every frame to the independent millisecond trace.

```sh
export RUSTC_WRAPPER=
run=target/humanoid-terrain/repeat-uneven
recordings=target/humanoid-terrain/humanoid-terrain-view
cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- "$run" --height-mm 5
cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin humanoid_terrain_frames -- "$run/replay" "$run/trace.jsonl" > "$run/readings.json"
cmp "$run/readings.json" "$recordings/checks/uneven-readings.json"

# With the frontend and replay server running, use a fresh capture directory.
cargo run --release --locked --manifest-path tools/physics-audit/browser/Cargo.toml \
  --bin rocking-foot-viewer-check -- "$recordings/uneven" "$recordings/checks/uneven.json" \
  target/humanoid-terrain/verified-uneven 11571
```

The browser check uses Chrome at `/opt/google/chrome/chrome` by default. Set `GZWEB_CHROME_BIN` to the executable path for another Chromium installation with WebGPU support.
