# When the toe slides and when it grips

A 2 kg foot on a moving 3 kg lower leg lands on the same corner with the same motion in all three runs. The ground turns the foot as it pushes up, so the toe can move sideways faster than it did on the way down. With enough friction the sideways speed drops to zero at the instant of rebound.

![Three gz-web-rs recordings show how toe speed changes before and after the 20 ms impact](frictional-ankle.jpg)

[Measurements](frictional-ankle.json) · [Rust contact solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/coulomb.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/frictional_ankle/cone.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [recordings](frictional-ankle-replays.tar.gz) from the simulator checkout and serve the three landings.

```sh
mkdir -p friction-view
tar -xzf docs/measurements/local-manipulation/frictional-ankle-replays.tar.gz -C friction-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  friction-view/comparison/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Use Shift+3 and F, then zoom out one tick. Follow the yellow toe markers. From top to bottom, the gauges show normal impulse, friction impulse magnitude and current sideways speed. To isolate the two frictional cases, restart with `friction-view/pair/replay` and reconnect.

## Reproduce the comparison

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example frictional_ankle > frictional-ankle.json
RUSTC_WRAPPER= cargo test --locked --release -p gz-sim-cli --example frictional_ankle
RUSTC_WRAPPER= cargo test --locked --release -p gz-physics-rapier --lib box_plane::moving
```

The Rust example writes the full frame history. The checked-in results summarize the runs. At 20 ms the corner arrives moving sideways at 0.4 m/s and down at 1.8 m/s. A restitution coefficient of 0.65 gives an upward speed of 1.17 m/s in all three trials.

| Measured at impact | Orange, frictionless | Teal, sliding | Blue, sticking |
|---|---:|---:|---:|
| Friction coefficient | 0 | 0.22 | 0.75 |
| Ground normal impulse (N·s) | 3.728 | 4.802 | 8.637 |
| Friction impulse magnitude (N·s) | 0 | 1.056 | 4.888 |
| Ankle impulse magnitude (N·s) | 1.264 | 1.986 | 4.651 |
| Outgoing sideways speed (m/s) | 3.419 | 2.652 | < 10⁻¹⁴ |
| Kinetic energy lost (J) | 1.174 | 3.123 | 3.675 |

The independent calculation predicts a sticking threshold of **0.5659834** for this pose and incoming velocity. The toe still slid at a coefficient one millionth below that threshold and stuck one millionth above it at all four step sizes. Sticking here lasts only for the impact. By 44 ms the blue toe is 32.7 mm above the plane and moving sideways at 0.705 m/s.

## Equations and independent checks

The [moving ankle](moving-ankle.md) solver maps a three-dimensional ground impulse J at the corner to the change in corner velocity W J. Each column of W comes from applying a unit impulse in that direction to the coupled leg and foot. This keeps the cross terms that make friction affect vertical rebound and the force through the ankle.

Let n denote the normal component and t the two tangential components. The combined friction coefficient μ is the smaller of the two authored coefficients. The normal equation enforces v⁺ₙ = −e v⁻ₙ. Eliminating it gives

```text
J₀ = −(1 + e) v⁻ₙ / Wₙₙ
Jₙ = J₀ − Wₙₜ Jₜ / Wₙₙ
u  = v⁻ₜ + Wₜₙ J₀
B  = Wₜₜ − Wₜₙ Wₙₜ / Wₙₙ
v⁺ₜ = u + B Jₜ
```

First solve B Jₜ = −u. If Jₙ is positive and ‖Jₜ‖ ≤ μ Jₙ, the corner sticks. Otherwise solve (B + α I) Jₜ = −u for positive α with ‖Jₜ‖ = μ Jₙ. The solver uses Newton iterations inside a bracket with bisection as a fallback. Sliding friction points opposite the outgoing slip. Zero friction takes the original scalar path.

The reference uses [six simultaneous constraints](../../../crates/gz-sim-cli/examples/moving_ankle/reference.rs) on two separate rigid bodies. It measures the response to prescribed horizontal impulses and searches the outgoing slip angle for a consistent direction. It never uses the solver's reduced mass matrix or multiplier. The example checks both links' momentum, the contact moment and hinge couple, and the change in energy against J · (v⁻ + v⁺) / 2. The solver refuses any resolved jump that would add kinetic energy beyond roundoff. Tests cover an elastic landing and a backward-moving 9 kg leg for which the combined constraints would add energy. Both bodies and the joint remain unchanged on refusal.

All 36 comparisons passed at 2, 1, 0.5 and 0.25 ms. Cases include a swinging foot, an inclined axle, an impact inside a step and arrivals one nanosecond either side of a boundary.

| Quantity | Largest absolute error |
|---|---:|
| Normal impulse | < 1.60 × 10⁻¹⁴ N·s |
| Friction impulse | < 1.46 × 10⁻¹⁴ N·s |
| Sliding friction limit | < 8.89 × 10⁻¹⁶ N·s |
| Outgoing tangential velocity | < 6.59 × 10⁻¹⁵ m/s |
| Ankle impulse | < 1.39 × 10⁻¹⁴ N·s |
| Average ankle force, 20 steps ending at impact | < 1.47 × 10⁻¹¹ N |
| Energy balance through rebound | < 1.38 × 10⁻¹² J |

## Scope

`MultiFidelityBackend::step_moving_ankle_plane` remains opt-in. This comparison uses one isolated corner strike against a fixed horizontal plane with the leg clear of the floor. Its report includes the horizontal impulse and corner velocities on both sides of the impact. The reported effective mass describes the response to a purely normal impulse. The angular impulse and mean ankle force include friction. The normal reaction query continues to report only the normal load.

This is an instantaneous rigid impact model. The [edge landing](edge-ankle.md) extends it to two simultaneous contacts. Peak force, sole deformation and resting support remain outside this model. General robot stepping is unchanged.
