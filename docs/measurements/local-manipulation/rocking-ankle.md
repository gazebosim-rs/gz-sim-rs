# Rocking from heel to toe

A 2 kg foot starts flat under a 6 kg lower leg. The ankle motor lifts the heel and then lets it fall. When the heel returns at 37.018 ms, it takes 0.4930 N·s of upward impulse. The toes have stayed on the ground the whole time, yet they take another 0.4083 N·s. Both impulses are needed to stop the foot rotating while the lower leg keeps moving.

![Two gz-web-rs runs with a magnified clearance trace and the measured and predicted landing impulses](rocking-ankle.jpg)

[Measurements](rocking-ankle.json) · [Rust event solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/returning.rs) · [Independent impact calculation](../../../crates/gz-sim-cli/examples/rocking_ankle/returns.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082 and unpack the [two recordings](rocking-ankle-replays.tar.gz) in the simulator checkout.

```sh
mkdir -p rocking-view
tar -xzf docs/measurements/local-manipulation/rocking-ankle-replays.tar.gz -C rocking-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  rocking-view/heel/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, then zoom out one step. Scrub from 36 to 38 ms for the first return. The vertical gauges magnify the 0–1.6 mm clearance. The horizontal gauges show instantaneous support forces from 0 to 120 N. Yellow marks the center of pressure and larger dots flash on impact. Restart with `rocking-view/toe/replay` to reverse the motion.

## Four landings in a single run

The motor applies +12 N·m for 16 ms, coasts for 24 ms and applies −7 N·m for 50 ms. Each 90 ms cycle reverses the signs. The last cycle ends with a 34 ms coast. The two directions use the same 320 ms schedule with opposite signs throughout. Neither link is repositioned between returns.

| Returning end | Time (ms) | Heel (N·s) | Toes (N·s) | Total (N·s) | Reference (N·s) | Energy lost (J) |
|---|---:|---:|---:|---:|---:|---:|
| Heel | 37.018 | 0.4930 | 0.4083 | 0.9014 | 0.9014 | 0.05623 |
| Toes | 124.016 | 0.3386 | 0.4152 | 0.7538 | 0.7538 | 0.03908 |
| Heel | 214.400 | 0.4344 | 0.3555 | 0.7899 | 0.7899 | 0.04293 |
| Toes | 305.798 | 0.3687 | 0.4480 | 0.8167 | 0.8167 | 0.04597 |

The table uses the heel-first run at 2 ms. Totals use unrounded readings. The first return occurs inside the 36–38 ms tick. Continuous support before and after the impact contributes an additional 0.07986 N·s to that tick. The public ground reaction includes both contributions. The separate `strike` and `support` reports let callers distinguish them.

## What was checked analytically

The solver follows the planted edge until the foot's pitch returns to zero. It checks for a change of rotation direction that could hide a strike between two positive clearances. A bracketed Newton solve locates the contact. The four normal impulses are solved together, allowing a corner to lift instead of requiring a downward pull. Integration then resumes for the remainder of the tick under the same torque.

The independent calculation keeps separate horizontal velocity, vertical velocity and pitch rate for each link. With mass matrix M and constraint matrix J, the plastic jump closes two ankle velocity constraints and the two vertical edge velocities. All eight runs admitted positive impulses on both edges. For these returns the analytical solution is

```text
p = −(J M⁻¹ Jᵀ)⁻¹ J v⁻
v⁺ = v⁻ + M⁻¹ Jᵀ p
energy lost = −½ pᵀ J v⁻
```

Here p includes the ankle and ground impulses. The smooth trajectory between impacts is integrated numerically. The reference uses steps no larger than 20 µs and bisects the difference between the heel and toe heights. A separate convergence check halves the reference step from 2 to 0.25 ms against a 10 µs run. The errors in return time, edge impulses and final leg velocity decreased by more than a factor of four at each halving.

The backend also checks an upright shank against a closed-form result. Let L be the sole half-length, m the combined mass, μ the reduced mass, a and b the vertical distances of the foot and shank centers from the hinge, and I_f and I_s their pitch inertias. For a centered ankle and incoming foot pitch rate ω, define

```text
I* = I_f + μ a² − (μ a b)² / (I_s + μ b²)
```

If I* ≤ m L², the total upward impulse is m L |ω| and the lost energy is ½ (m L² + I*) ω². Above that threshold the old pivot separates. A second test raises the pivot and checks the single-edge impulse 2 L |ω| / (1/m + L²/I*).

## Reproduce the checks

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --example rocking_ankle > rocking-ankle.json
RUSTC_WRAPPER= cargo test --release --locked -p gz-sim-cli --example rocking_ankle
RUSTC_WRAPPER= cargo test --release --locked -p gz-physics-rapier --lib box_plane::moving::tests::return_tests
```

The example writes every frame. The checked-in summary covers both directions at 2, 1, 0.5 and 0.25 ms. All 32 returns occurred exactly once.

| Quantity | Largest absolute error across all runs |
|---|---:|
| Return time | < 3.28 × 10⁻¹⁵ s |
| Total impact impulse | < 1.17 × 10⁻¹³ N·s |
| Impulse at a single corner | < 3.16 × 10⁻¹⁴ N·s |
| Impact energy loss | < 1.29 × 10⁻¹⁴ J |
| Position of either link | < 5.78 × 10⁻¹⁵ m |
| Mechanical energy including motor work and impact losses | < 7.47 × 10⁻¹⁴ J |

These errors measure agreement between calculations for the same idealized model. This comparison uses planar rocking on a horizontal frictionless floor and zero restitution. One strike is permitted per public tick. If a second strike is needed, the solver returns an error without changing either body or consuming the command. Shorter ticks can resolve the two returns separately. The [next comparison](friction-rocking.md) adds sustained friction. The [airborne example](airborne-ankle.md) covers complete loss of support. Lateral rocking remains open. Ordinary robot stepping is unchanged.
