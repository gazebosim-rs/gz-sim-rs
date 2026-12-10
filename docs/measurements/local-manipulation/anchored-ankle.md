# Rocking after both corners stop

The heel grips at **73.411 ms** and the toe stops at **76.990 ms** in the higher-friction run. The foot continues to roll about the line joining them. The other side rises from **1.108 mm** at 77 ms to **3.533 mm** near 171 ms, then falls to **3.341 mm** by 200 ms. The two supporting corners stay on the same spots through the reversal.

![Mirrored gz-web-rs recordings showing zero corner speed, a rising and falling foot and the friction used at each end](anchored-ankle.jpg)

## Run the comparison

From the simulator source checkout, run the Rust example on the Bevy schedule. The example exits with an error if a comparison fails.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example anchored_ankle > anchored.json
cargo test --locked --release -p gz-sim-cli --example anchored_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The [summary](anchored-ankle.json) includes the event times, sampled lift, drift and final friction use for each trial. The full output records forces, impulses, velocities and poses at every step. Peak heights in the summary depend on the sampling interval.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [four recordings](anchored-ankle-replays.tar.gz) and serve one view.

```sh
mkdir -p anchored-view
tar -xzf docs/measurements/local-manipulation/anchored-ankle-replays.tar.gz -C anchored-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  anchored-view/original/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene and press the indicated keys. Restart the server with the chosen folder in place of `original`.

| Folder | Keys | Motion |
|---|---|---|
| `original` | 7 then F | Overhead view of the leftward slide |
| `reverse` | 7 then F | Overhead view of the mirrored slide |
| `side` | 3 then F | Friction gauges for the leftward slide |
| `matched` | 3 then F | Friction gauges for the mirrored slide |

The green rings mark where each corner stopped. Orange dots show the friction vectors at 3.2 mm per newton. Each gauge shows the fraction of the available friction used at that corner. The bodies are at physical scale. The rear inset on the comparison image magnifies height tenfold.

## What holds the edge in place

The 2 kg foot and 6 kg lower leg start at 0.9 m/s forward and 0.4 m/s sideways on a surface with a friction coefficient of 0.67. The [first grip example](gripping-ankle.md) stopped while one corner was still moving. Once the first corner holds, the remaining slip speed equals the length of the edge times the absolute yaw rate. The solver follows the signed yaw rate to zero and checks whether both corners can hold. No extra impact impulse is needed.

With both ends stationary the foot can still roll and the ankle can still bend. The solver sets five independent contact accelerations to zero. Each corner has its own vertical and transverse reaction. Only the sum of the forces along the edge affects the motion, so the individual axial forces are underdetermined. The solver chooses the smallest sum of squared forces consistent with both friction limits. It shares the axial force equally whenever possible. If one corner runs out of capacity, the other takes the balance. At 202.5 ms a separate test exercises this unequal split. By 203 ms the required force is infeasible and the whole command is rejected.

Call `step_anchored_ankle` on an isolated unpowered ankle with vertical gravity, a level plane, positive friction and no bounce. The result reports `anchor_time_s` relative to the command and `anchored` at its end. A stop exactly at the end belongs to that command. Starting with both ends stationary produces no duplicate event. Once both ends grip, `grip.gripping_corner` is empty and `grip.tipping.edge_corners` identifies the pair. A step that includes earlier sliding retains all its impulses, slip and frictional loss. A full step on the fixed edge has zero slip and zero frictional loss.

## Checks and limits

An independent calculation solves seven simultaneous equations for the roll and pitch accelerations and the five reaction components. A separate symmetric test compares the angular acceleration and reactions directly with the compound pendulum equation, using the inertia of both links about the supporting edge.

The 47 trials span 5,887 steps. There were 43 transfers onto an edge, 39 first grips and 35 second stops. One 144 ms command crossed all three transitions. The largest differences from the independent solution were below 1.32 × 10⁻¹³ s in second-stop time, 1.67 × 10⁻¹⁴ m in lift and 3.91 × 10⁻¹² N·s in tangential impulse. The largest energy balance error was below 1.60 × 10⁻¹² J.

The method covers sequential stops and resuming on an already stationary edge. Simultaneous arrest from sliding, renewed slip, unloading a supporting corner and the opposite side striking the floor remain outside this mode. An unsupported interval leaves the previous state and reactions intact. Ordinary robot stepping is unchanged.
