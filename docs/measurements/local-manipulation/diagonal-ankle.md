# Diagonal sliding on a flat foot

A 2 kg foot and a 6 kg lower leg start at 0.48 m/s forward and 0.36 m/s sideways. On the first floor, the foot travels **91.74 mm forward and 68.81 mm sideways** before it stops. Doubling the friction halves both distances. On the grippier floor one corner unloads while the sole remains flat.

![Four gz-web-rs views showing the sliding paths and weight carried at the corners](diagonal-ankle.jpg)

## Run the comparison

From the simulator checkout, run the Bevy example and its checks.

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example diagonal_ankle > diagonal.json
cargo test --locked --release -p gz-sim-cli --example diagonal_ankle
cargo test --locked --release -p gz-physics-rapier --lib
```

The [measurement summary](diagonal-ankle.json) includes all four step sizes, the largest discrepancies and the ten 2 ms cases. The full output pairs each simulated sample with its prediction in SI units. A failed comparison exits with an error.

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [four recordings](diagonal-ankle-replays.tar.gz) and serve the first one.

```sh
mkdir -p diagonal-view
tar -xzf docs/measurements/local-manipulation/diagonal-ankle-replays.tar.gz -C diagonal-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  diagonal-view/four/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F), click the scene, press 7 for the top view, then F to frame it. Replace `four` with another folder to change the run. Disk area shows each corner's load. The yellow marker is the pressure center and the orange vector is friction. At rest the four corners each carry 19.62 N.

| Folder | Loaded corners during sliding | Friction coefficient | Analytical stop time | Measured travel |
|---|---:|---:|---:|---:|
| `four` | 4 | 0.16 | 382.263 ms | 114.679 mm |
| `three` | 3 | 0.32 | 191.131 ms | 57.339 mm |
| `edge` | 2 | 0.467836 | 130.734 ms | 39.220 mm |
| `corner` | 1 | 0.627668 | 97.443 ms | 29.233 mm |

The first three launches share a 4:3 direction. The last points directly toward the corner at a 2:1 ratio. All start at 0.6 m/s. The 2 ms replay first displays rest at 384, 192, 132 and 98 ms respectively. The solver divides the stopping step into sliding and stationary time, so the distance and impulse include only the appropriate fraction of sliding.

## Analytical checks

For unit travel direction **u**, friction is **−μMg u** while sliding. The forward and sideways components share one force limit. In the first run they are −10.04544 N and −7.53408 N, giving 12.5568 N in total. The independent reference evaluates every sample directly from the launch speed v₀ with t limited to v₀/(μg). Travel is v₀t − μgt²/2. The final distance is v₀²/(2μg) and sliding dissipates all 1.44 J of initial kinetic energy.

With no angular acceleration the ground force passes through the combined mass center. The pressure center moves μH **u** ahead of its vertical projection, where H is 0.21375 m in the braked examples. Rotate that displacement into the sole frame and compare it with the 120 and 60 mm half-dimensions. At the side limit two corners carry 13.08 and 65.40 N. At the corner limit one carries 78.48 N. Beyond either limit the solver returns an error before committing motion. Diagonal tipping and the following impact remain open.

The total force and two pressure coordinates leave one freedom in the four corner loads. We choose the nonnegative distribution with the smallest sum of squared loads. The solver adjusts the diagonal load transfer. The reference independently fixes the two positive-side totals and minimizes over the remaining corner. Individual corner loads depend on that choice. Force, pressure and momentum balance follow from the equations of motion.

`step_braked_ankle_plane` holds the current angle for one interval. Both links must already move together without rotation on a flat, non-bouncing contact. The hinge force on the foot is the negative of the shank's mass fraction times the ground force. The brake supplies the moment about the hinge axis needed to keep the shank at a fixed angle. It does no work. In the first run the brake supplies 1.506816 N·m while sliding. A separate test leans the shank to check the gravity torque that remains after stopping.

The unpowered `step_moving_ankle_sequence` also supports diagonal translation when the hinge passes through the shank mass center. A free, offset hinge can pitch during braking and needs a coupled rotational solve. The brake is explicit, applies only to the requested interval and rejects queued motor effort.

Across 3,150 steps in 40 trials at 2, 10, 50 and 100 ms, the largest discrepancies were 2.93 × 10⁻¹⁶ m in position, 4.27 × 10⁻¹⁴ N at a corner and 4.79 × 10⁻¹³ N·m in brake torque. Tests cover all four quadrants, a 0.43 rad rotation, stops at and 1 ns either side of a tick, pause, reset and a frictionless floor. Eight trials exceeded a support limit by 10⁻⁷ in friction coefficient and left the scene unchanged.
