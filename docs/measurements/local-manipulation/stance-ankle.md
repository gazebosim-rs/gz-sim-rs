# From a flat landing to standing on one edge

A 2 kg foot and 6 kg lower leg land together at 20 ms. The ground delivers a 14.40 N·s impulse to stop the fall. The foot stays flat and supports 78.48 N, the weight of both links. At 60 ms an ankle motor starts turning the leg and changes how the foot carries that weight.

![Four gz-web-rs trials showing the heel and toe forces at rest and with three different ankle torques](stance-ankle.jpg)

[Measurements](stance-ankle.json) · [Rust support solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/support.rs) · [Independent reference](../../../crates/gz-sim-cli/examples/stance_ankle/reference.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [two recordings](stance-ankle-replays.tar.gz) in the simulator checkout.

```sh
mkdir -p stance-view
tar -xzf docs/measurements/local-manipulation/stance-ankle-replays.tar.gz -C stance-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  stance-view/lift/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the scene, press Shift+3 and F, then zoom out one step. Scrub from 60 to 120 ms. Orange is the heel force and teal is the toe force. Each tick on the tracks represents 30 N. Yellow marks the center of pressure. Restart with `stance-view/flat/replay` to compare standing still and shifting weight while the sole stays flat.

## What changed at the ankle

These are instantaneous forces at 120 ms. The load can exceed or fall below the resting weight because the combined center of mass is accelerating vertically.

| Torque | Heel force | Toe force | Clearance | Motor work |
|---|---:|---:|---|---:|
| 0 N·m | 39.24 N | 39.24 N | Flat | 0 J |
| +5 N·m | 7.83 N | 55.33 N | Flat | 0.422 J |
| +12 N·m | 0 N | 102.73 N | Heel 21.08 mm | 3.654 J |
| −12 N·m | 102.73 N | 0 N | Toe 21.08 mm | 3.654 J |

The initial tipping threshold is 8.386894 N·m. The horizontal hinge reaction adds a turning moment because the ankle sits 45 mm above the foot center. For this upright assembly, let M be total mass, μ the reduced mass, I the shank pitch inertia, b the 200 mm distance from hinge to shank center, a the 45 mm offset and L the 120 mm sole half-length. At the instant the torque τ starts,

```text
shank acceleration = −τ / (I + μ b²)
horizontal hinge force H = −μ b × shank acceleration
center of pressure x = (τ + a H) / (M g)
tipping torque = M g L / (1 + a μ b / (I + μ b²))
```

This threshold changes as the shank leans. With 0.01 N·m less than the initial threshold, the heel still carries load at 62.75 ms and has unloaded by 63 ms. Its impulse over that quarter millisecond remains positive. Replacing the interval with the final force times the step length would lose part of the reaction.

## How to reproduce the checks

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --example stance_ankle > stance-ankle.json
RUSTC_WRAPPER= cargo test --release --locked -p gz-sim-cli --example stance_ankle
RUSTC_WRAPPER= cargo test --release --locked -p gz-physics-rapier --lib box_plane::moving::tests::support_tests
```

The example writes every frame. The checked-in summary includes all eight cases at 2, 1, 0.5 and 0.25 ms, with arrival one nanosecond before and after a tick boundary and torques on both sides of the initial threshold. All 32 comparisons passed.

| Quantity | Largest absolute error |
|---|---:|
| Position of either link | < 6.65 × 10⁻¹³ m |
| Force at one corner | < 7.00 × 10⁻¹¹ N |
| Support impulse at one corner | < 2.43 × 10⁻¹¹ N·s |
| Center of pressure | < 2.52 × 10⁻¹³ m |
| Linear momentum balance | < 1.60 × 10⁻¹⁴ N·s |
| Mechanical energy after accounting for motor work and landing loss | < 1.36 × 10⁻¹³ J |

The solver conserves horizontal center-of-mass momentum and uses the floor constraint to set the height. It solves for shank pitch while the sole is flat and for both pitches on one edge. It bisects the interval when a normal force reaches zero and integrates the forces alongside the motion. At equilibrium the forces are constant, so their integral is exact. The independent calculation retains horizontal position, height and pitch for each link, constrains both hinge coordinates and either one or two ground contacts, and integrates with steps of at most 10 µs. A finer calculation checks convergence across the delayed release.

## Scope and reporting

`MultiFidelityBackend::step_moving_ankle_plane` remains opt-in. This phase covers sagittal motion with a transverse hinge, a horizontal frictionless floor, downward gravity and zero restitution. Both boxes must have the same local Y direction and pitch about a principal axis, with centered lateral anchors. The shank must remain clear of the ground. The foot can slide horizontally because the floor exerts no tangential force. Ordinary robot stepping is unchanged.

During support, queue a constant torque with `add_joint_effort` for each advancing tick. A pause preserves the previous reaction and queued commands. A rejected step leaves both bodies and pending torque unchanged. The solver handles transfer from the flat sole onto one edge. The [repeated rocking example](rocking-ankle.md) resolves the return as the foot rocks back. The [friction comparison](friction-rocking.md) and [airborne example](airborne-ankle.md) cover sliding and complete loss of support.

The `strike` report contains the impact only. The `support` report contains the subsequent impulse, duration, end forces and pressure center, and motor work. The two corners at each end share the load equally by symmetry. If impact occurs at the right boundary, the new support force is already available and its duration is zero. The public pair reaction combines the two impulses. The mean hinge force covers the entire tick.
