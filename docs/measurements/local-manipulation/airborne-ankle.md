# From liftoff to landing

Both ends of the foot leave the floor at **67.091 ms**. The ankle motor turns the foot in midair, changing which end will touch down. The combined center of mass of the foot and lower leg follows the same free-fall equation throughout. At **183.116 ms** the heel or toe lands and begins to carry weight again.

![Heel-first and toe-first gz-web-rs runs with sole clearance, support force and independent landing predictions](airborne-ankle.jpg)

[Measurements for all 24 runs](airborne-ankle.json) · [Rust event handling](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/airborne.rs) · [Independent model](../../../crates/gz-sim-cli/examples/airborne_ankle/flight.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. In the simulator checkout, unpack the [two recordings](airborne-ankle-replays.tar.gz) and start playback.

```sh
mkdir -p airborne-view
tar -xzf docs/measurements/local-manipulation/airborne-ankle-replays.tar.gz -C airborne-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  airborne-view/left/replay --server --replay --web-viewer 9002
```

[Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, and zoom out once. Scrub from 66 to 68 ms for liftoff, to 130 ms for the largest sampled clearance and from 182 to 184 ms for the landing. Restart with `airborne-view/right/replay` to see the toe land first.

The small ring tracks the center of mass. The yellow dot tracks the center of pressure while the floor is loaded. A white flash marks landing. The side gauges show heel and toe clearance up to 49 mm. The upper horizontal gauge measures clearance under the lowest point of the foot up to 30 mm. The lower gauge shows continuous ground force up to 120 N. The landing impulse is measured separately.

## Three ways to leave the floor

Each trial starts with the same 2 kg foot and 6 kg lower leg at rest. The table shows the 2 ms runs. Reversing all torques swaps heel and toe.

| Motor schedule | Liftoff (ms) | Time airborne (ms) | Peak sampled clearance (mm) | First landing (ms) | Normal impulse (N·s) |
|---|---:|---:|---:|---:|---:|
| Reverse during support | 30.000 | 19.151 | 3.444 | 49.151 | 0.37685 |
| Reverse in flight | 67.091 | 116.025 | 29.946 | 183.116 | 0.54200 |
| Coast after push | 67.091 | 65.135 | 0.111 | 132.226 | 0.02239 |

* **Reverse during support** uses 12 N·m for 30 ms and −5 N·m for 12 ms on a floor with friction coefficient 0.22. The motor reversal immediately unloads the planted edge. The opposite end lands first, followed by a flat return at 81.578 ms.
* **Reverse in flight** uses 12 N·m for 64 ms on a floor with coefficient 0.15. The last contact force falls to zero during the coast. From 70 to 82 ms a −6 N·m command rotates the sole while airborne. The opposite edge lands first.
* **Coast after push** omits the airborne command. The same edge that lifted off lands again. The smallest jump tests whether the solver can distinguish clearance of a fraction of a millimeter from continued support.

## Independent checks

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example airborne_ankle > airborne_ankle.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example airborne_ankle
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib airborne_tests
```

The solver locates the loss of compression and stops integrating ground force at that time. At gradual liftoff both normal speed and acceleration can be zero. Bounds on the changing acceleration distinguish departure from continued contact without pushing the foot away from the floor. The first closing corner sets the time of landing. The solver resolves the impulse and integrates any remaining support in the same step.

The center of mass obeys `x(t) = x₀ + v₀ t + ½ g t²`. Internal motor torque changes the relative angle and does work equal to torque times the angle change. It leaves total angular momentum about the center of mass unchanged. A separate closed-form test places the shank center at the hinge, making each angular acceleration constant. That test checks a departure from zero speed and zero load, a shallow return within one step, and the reversed motion that remains in contact.

For the general geometry, a separate six-coordinate model solves the pin and contact equations directly and integrates at 20 µs. The tests repeat the reference at 10 µs. The public solver ran at 2, 1, 0.5 and 0.25 ms. Across 6,750 steps the 24 departures, 24 airborne landings and eight subsequent flat strikes all matched. Maximum differences were below 2.21 × 10⁻¹⁴ s for liftoff, 4.98 × 10⁻¹³ s for landing, 9.74 × 10⁻¹³ N·s for normal impulse and 2.38 × 10⁻¹⁴ m for sole clearance. These differences describe agreement between calculations of the same rigid-body model.

## Scope and reporting

The opt-in `step_moving_ankle_plane` path supports one complete liftoff and one strike per public step. Shorten the step if more events occur. Powered flight uses the same sagittal geometry, transverse hinge, horizontal floor, downward gravity and zero restitution as sustained contact. The shank must stay clear. Ordinary robot stepping is unchanged.

The API reports `liftoff_time_s` relative to the start of the step. A release at the right boundary belongs to the next command if the foot still leaves the floor. The example converts event times to seconds from the start of the run. `airborne_duration_s` excludes support. `motor_work_j` covers the entire step, while `support.motor_work_j` counts only the loaded intervals. The continuous impulse before liftoff remains available when the end force is zero.
