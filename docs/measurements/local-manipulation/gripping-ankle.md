# When one corner grips and the other keeps sliding

The foot slides diagonally, tips onto one edge at **61.931 ms** and starts turning around a stationary heel at **72.649 ms**. From the first sample after grip at 73 ms to the last at 88 ms, the toe moves another **1.236 mm**. Reverse the launch and the toe holds while the heel slides.

![Forward and reversed slides in gz-web-rs with a comparison of corner velocities, friction and travel](gripping-ankle.jpg)

## Run the comparison

Run the Rust example from the simulator checkout. It uses the Bevy schedule and checks each step against an independent integration. A failed comparison returns an error.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example gripping_ankle > gripping.json
cargo test --locked --release -p gz-sim-cli --example gripping_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The [summary](gripping-ankle.json) records each trial, the reference times and the displacement of each loaded corner. The full output includes body motion, loads, impulses, energy loss and the share of available friction used by each contact.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [four recordings](gripping-ankle-replays.tar.gz) and start one replay.

```sh
mkdir -p gripping-view
tar -xzf docs/measurements/local-manipulation/gripping-ankle-replays.tar.gz -C gripping-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  gripping-view/original/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene and press the indicated keys. To switch views, restart the server with the corresponding folder in place of `original`.

| Folder | Keys | What to watch |
|---|---|---|
| `original` | 7 then F | The heel stays inside the green ring as the toe turns. |
| `reverse` | 7 then F | The toe becomes the pivot. |
| `side` | 3 then F | The heel uses 43.9% of its available friction at the end. |
| `matched` | 3 then F | The reversed slide puts the heel at 100% instead. |

The orange dots show the direction and magnitude of the friction force at 3.2 mm per newton. The gauges divide tangential force by friction coefficient times normal load. An unloaded corner has no gauge marker. The yellow dot is the center of pressure.

## What the solver checks

The [previous example](tipping-ankle.md) followed two sliding contacts. Here a 2 kg foot and 6 kg lower leg start at 0.7 m/s forward and 0.3 m/s sideways with a friction coefficient of 0.48. A single 20 ms command from 60 to 80 ms includes both the loss of flat support and the heel coming to rest.

The solver follows both components of each corner's ground velocity to zero. It then solves for the three force components needed to keep that corner fixed and for the normal force at the other corner. Both loads must be positive. The stationary corner must satisfy ‖Fₜ‖ ≤ μN, while the sliding corner uses the full μN opposite its slip. Only the sliding corner dissipates energy after grip. The transition adds no impact impulse.

Call `step_gripping_ankle` for an isolated, unpowered ankle on a level plane with positive friction and no bounce. The returned `grip_time_s` is relative to the command. A stop at the end belongs to that command. Subsequent calls report the same `gripping_corner` without another event. The nested `tipping` report carries the total impulses across all phases. The sole is still moving, so `support.sticking` stays false.

## Independent comparison and limits

The reference uses nine simultaneous equations for five generalized accelerations, two normal loads and two static friction components. It integrates with steps of at most 20 µs and shortens them near zero slip. A second run at 10 µs checks convergence. These comparisons measure agreement between two numerical solutions of the model.

Across 42 trials and 2,829 steps the foot tipped 37 times and a corner gripped 33 times. The test set includes four directions, a rotated launch, two controls and steps of 0.5, 1, 2, 4 and 20 ms. The largest differences were 1.19 × 10⁻¹³ s or less in first grip time, 3.08 × 10⁻⁹ N or less in tangential force and 5.36 × 10⁻⁹ N or less in mean hinge force. Tests also split a command one nanosecond apart around the event, resume with changed friction and compare integrated impulses across step sizes.

The recording ends while one corner is still sliding. A second stop, renewed sliding at the fixed corner, another impact or loss of a loaded endpoint rejects the entire command and preserves the previous state. Ordinary robot stepping is unchanged.
