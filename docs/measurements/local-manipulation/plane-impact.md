# When does the ball bounce?

The ordinary solver reported the first impulse in the wrong step in 60 of 336 trials. The opt-in sphere and plane solver reported it in the correct step in all 336. At the sample just before a collision, the two balls can be almost indistinguishable in position while moving in opposite directions.

![Two gz-web-rs replays at 2 ms. The ordinary ball has already bounced in the second trial, one nanosecond before the expected impact.](plane-impact.jpg)

[Measured errors and both replay traces](plane-impact.json) · [Solver](../../../crates/gz-physics-rapier/src/plane_impact.rs) · [Independent reference](../../../crates/gz-sim-cli/examples/plane_impact/reference.rs)

## Run the comparison

Run these commands from a source checkout. The example writes every measured sample to standard output and returns an error on a missed, duplicated or mistimed impact or an out-of-tolerance trajectory or load.

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example plane_impact > plane.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example plane_impact
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib plane_impact
```

The independent reference starts with a chosen impact time and works backward to the initial height and speed. Both worlds receive the same initial conditions. The solver never receives the target time. A 2 kg sphere of radius 0.1 m approaches a fixed horizontal plane at 2.5 m/s. The cases combine four step sizes, zero or 9.81 m/s² downward acceleration, three restitution coefficients (0, 0.6 and 1) and 14 impact times. These include initial tangency, 125 µs and each of the four step lengths with offsets of −1, 0 and +1 ns. Each world runs for 20 ms. The comparison samples every public step.

| Step | Ordinary first impulse in wrong step | Event solver first impulse in wrong step | Largest ordinary height error | Largest event solver height error |
|---:|---:|---:|---:|---:|
| 2 ms | 6 / 84 | 0 / 84 | 5.254 mm | 5.56 × 10⁻¹⁷ m |
| 1 ms | 12 / 84 | 0 / 84 | 2.714 mm | 1.67 × 10⁻¹⁶ m |
| 0.5 ms | 18 / 84 | 0 / 84 | 1.410 mm | 2.23 × 10⁻¹⁶ m |
| 0.25 ms | 24 / 84 | 0 / 84 | 0.731 mm | 5.00 × 10⁻¹⁶ m |

The ordinary solver exposes the step that reports a reaction. It gives no exact impact timestamp. The common comparison therefore uses the first interval with a positive normal impulse. A collision belongs to the interval ending at the collision time, with initial tangency assigned to the first advancing step. The ordinary solver's largest impulse error was 10 N·s in one step and 0.03925 N·s or less over the full run. A correct total can hide an impulse applied too early.

The new solver's maximum timestamp error was below 10⁻¹⁷ s. Maximum errors stayed below 3 × 10⁻¹⁵ m/s in speed, 2 × 10⁻¹⁵ N·s per step and 6 × 10⁻¹⁵ N·s over the full run. The example checks time to 10⁻¹² s and height, speed and impulse to 10⁻¹⁰ in SI units. These small numerical errors measure agreement with an idealized model.

## How the solver advances time

`MultiFidelityBackend::step_sphere_plane(ball, floor, dt)` finds the closing root of `gap + v t + a t² / 2 = 0`, reverses normal speed according to restitution and advances through the remaining time. A single impact contributes `m (1 + e) |v_in|`. Flight times under constant downward acceleration form a geometric series after the first bounce. The solver sums completed flights and accounts for steady support after the ball settles. The public impulse equals the change in vertical momentum less the impulse from external forces. Repeated bounces, release from support, applied forces and impacts on either side of a boundary have separate backend tests.

The [Bevy test](../../../crates/gz-sim-cli/examples/plane_impact/tests.rs) installs this method in the physics phase with one solve per advancing tick. Pause preserves commands and the last reaction. Reset replays the initial drop. Both bodies report equal and opposite reactions. The method publishes integrated loads without creating native manifold points.

These trials use an isolated, centered, nonspinning dynamic sphere and a fixed horizontal halfspace. The [next comparison](oblique-impact.md) extends the solver to lateral motion with friction and spin. Initial penetration beyond coordinate roundoff, warm native contact pairs, constraints and unsupported dynamics are rejected before stepping. The ordinary solver and robot defaults remain unchanged. Articulated contacts remain outside this method.

## Watch the two recordings

[Start gz-web-rs](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [two portable recordings](plane-impact-replays.tar.gz) and serve one of them from the repository root.

```sh
mkdir -p plane-view
tar -xzf docs/measurements/local-manipulation/plane-impact-replays.tar.gz -C plane-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  plane-view/bounce/replay --server --replay --web-viewer 9002
```

[Open the local viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Select the right camera preset and zoom out once. Pause and step from the beginning to 2 ms. The left ball is the ordinary solve, the right ball uses event timing. The gauges show signed height error, elapsed time and vertical velocity. The white marks indicate the reference.

* In `bounce/replay`, impact occurs at 1 ms. By 2 ms the ball should already have risen 1.495 mm. The ordinary center is 1.496 mm too low.
* Restart the server with `plane-view/edge/replay` to move impact to 2.000001 ms. At 2 ms the event solver is still falling at 2.50 m/s. The ordinary ball is rising at 1.49 m/s. The elapsed time gauges visually coincide at this scale.
