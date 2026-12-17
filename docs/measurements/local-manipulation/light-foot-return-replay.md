<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# A lighter left-foot landing in gz-web-rs

On course 23003 the left foot first touches the tread at 22.913 s. In the
revised walk it begins supporting at least 10% of body weight continuously
at 22.998 s. Gazebo Rust 1.4.0 reaches that point at 23.000 s. The orange
robot shows 1.4.0 and the teal robot shows the revised controller.
[Watch the touchdown](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12060%2F)
· [Watch the later bracing-foot motion](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12061%2F)

![The native landing and measured force curves show the two-millisecond difference](light-foot-return-replay-landing.jpg)

Pause and use the single-step control to inspect each millisecond. The smaller
colored dot shows the landing foot’s current load, and the green flag
marks its first 30 consecutive milliseconds at or above the support threshold.
The two runs share 22,915 incoming native samples and 12 stored contact
points through the first loss of support. The highest combined 1 ms
impulse stays at 2.678271 N·s.

## What happens after the first second

The bracing-foot replay continues through 24.950 s. Beside each robot,
the colored sphere tracks the right foot’s accumulated sliding since
touchdown. Adjacent white marks are 3 mm apart. The robot poses are
sampled every 50 ms. Each gauge includes **every 1 ms contact sample**
between poses.

![Right-foot sliding through the delayed transfer, with full-walk distances](light-foot-return-replay-bracing.jpg)

Most of the right foot’s slide happens after the first second. Over the
whole 26-second walk it slid 48.183 mm with the revised controller and
48.274 mm with 1.4.0. The left foot’s whole-walk slide fell from 78.701
to 78.128 mm. [Measurements across the terrain suite](light-foot-return.md)

## Replay the saved measurements

Extract the archive from the checkout into a fresh directory. Start the
gz-web-rs frontend on port 8082 and run each replay server in a separate
terminal. The server from the public 1.4.0 Linux package can serve both
archives. [Replay archive](light-foot-return-replay.tar.xz)
· [Frontend setup](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
src=$(pwd -P)
out="$src/artifacts/light-return-playback"
mkdir -p "$out"
tar -xJf "$src/docs/measurements/local-manipulation/light-foot-return-replay.tar.xz" -C "$out"
gz=/path/to/gz-sim-1.4.0
"$gz/bin/gz-sim-rs" "$out/landing" --server --replay --web-viewer 12060
```

```sh
/path/to/gz-sim-1.4.0/bin/gz-sim-rs artifacts/light-return-playback/bracing \
  --server --replay --web-viewer 12061
```

The landing replay has 178 frames from 22.881 through 23.058 s. The
longer replay contains 42 frames from 22.900 through 24.950 s. Its archive SHA-256 is
`43799a429244c2210bf9f67b76fb4aa051e98d45bf413d028019f04e80adf9f7`.
Both were played and reset in gz-web-rs with WebGPU. Independent readback
checked 2,772 native poses and terrain objects in the longer clip and
recomputed both sliding gauges at each frame.

## Regenerate from two native walks

To regenerate the touchdown replay, use seed 23003 and port 12060 with
the matched probe procedure. That procedure builds the 1.4.0 controller
with the additional probe fixture to capture its incoming contact state.
[Matched probe commands](repeated-foot-support-replay.md#regenerate-the-matched-replay)

The archive includes a small Rust example to regenerate the bracing-foot
view from the installed 1.4.0 walker and the current checkout. From the
same checkout, use a fresh detached worktree for the example.

```sh
src=$(pwd -P)
out="$src/artifacts/light-return-playback"
gz=/path/to/gz-sim-1.4.0
git -C "$src" worktree add --detach "$out/source" HEAD
cp "$out/regenerate/compare_sliding.rs" "$out/source/crates/gz-sim-cli/examples/"
export RUSTC_WRAPPER=
"$gz/bin/terrain_walk" "$out/old" --unseen-seed 23003 --cushion-recontact --baseline-first
cargo run --locked --release --manifest-path "$out/source/Cargo.toml" \
  -p gz-sim-cli --example terrain_walk -- "$out/new" \
  --unseen-seed 23003 --cushion-recontact --baseline-first
cargo run --locked --release --manifest-path "$out/source/Cargo.toml" \
  -p gz-sim-cli --example compare_sliding -- \
  "$out/old/seed-23003/cushioned" "$out/new/seed-23003/cushioned" 8 Revised \
  "$out/regenerated-bracing" "$out/bracing-measurements.json"
```
