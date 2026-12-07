# How a flat foot shares a landing

All four corners touch at once. When the ankle is centered, each corner takes 5.94 N·s in the reported split. Move the ankle behind the heel and the toes receive no impulse. They still leave the floor at 2.27 m/s because the heel pushes the whole foot upward and rotates it.

![Three gz-web-rs landings with the ankle centered, shifted and behind the heel](sole-ankle.jpg)

[Measurements](sole-ankle.json) · [Rust solver](../../../crates/gz-physics-rapier/src/plane_impact/box_plane/moving/sole.rs) · [Independent calculation](../../../crates/gz-sim-cli/examples/sole_ankle/constraints.rs)

## Watch in gz-web-rs

[Start the frontend](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend) on port 8082. Unpack the [two recordings](sole-ankle-replays.tar.gz) in the simulator checkout.

```sh
mkdir -p sole-view
tar -xzf docs/measurements/local-manipulation/sole-ankle-replays.tar.gz -C sole-view
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --bin gz-sim-rs -- \
  sole-view/top/replay --server --replay --web-viewer 9002
```

[Connect to playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F). Click the viewport, press Shift+3 and F, then zoom out one step. Pause at 20 ms. The yellow dot marks where the combined upward impulse acts. The corner markers retain the landing measurements during rebound. Restart with `sole-view/oblique/replay` to see the toes lift.

## What the corner readings mean

A moving 6 kg lower leg connects to a 2 kg box foot through a free hinge. The 240 × 120 mm sole meets a frictionless horizontal plane at 1.8 m/s. At restitution 0.65, loaded corners should rebound at 1.17 m/s. The ankle offset is measured from the center of the foot in the horizontal plane. Both heel and toe pairs list the negative Y corner first.

| Ankle position (mm) | Heel pair (N·s) | Toe pair (N·s) | Toe rebound (m/s) |
|---|---:|---:|---:|
| Center (0, 0) | 5.94 / 5.94 | 5.94 / 5.94 | 1.17 |
| Shifted (−60, 20) | 6.6825 / 9.6525 | 2.2275 / 5.1975 | 1.17 |
| Near a corner (−100, 50) | 4.455 / 14.85 | 0 / 4.455 | 1.17 |
| Behind heel (−175, 12) | 10.058 / 13.291 | 0 / 0 | 2.27 |

The rigid-body equations determine the combined normal impulse and its moment. Several corner distributions can produce the same motion. For example, in the centered case, transferring 1 N·s from each corner of one diagonal to each corner of the other leaves both quantities unchanged. The solver reports the nonnegative distribution with the smallest sum of squared normal impulses. Real pressure measurements would also depend on how the sole deforms.

A zero impulse has two possible explanations here. Near a corner, one toe receives zero under this convention and still rebounds at the target speed. With the ankle behind the heel, the heel alone sends both toes upward faster than the target. Slowing them down would require the floor to pull on them.

## How the solver checks the landing

The normal response matrix W maps four impulses to four changes in vertical velocity. The solver requires

```text
b = −(1 + e) v⁻
j ≥ 0        W j − b ≥ 0        jᵢ (W j − b)ᵢ = 0
```

Only three rows are independent. The solver removes the diagonal redistribution direction (1, −1, −1, 1) and finds the smallest feasible shift along it. If no shift can keep all four impulses nonnegative, it checks each edge and vertex against all four velocity bounds. The independent calculation keeps both links' mass and inertia tensors separate. It solves five hinge constraints together with subsets of one to three corner constraints, then compares the resultant, motion and corner split.

With friction, the solver updates all four horizontal impulses together, projecting each onto its Coulomb disk and recalculating the normal loads. It starts from zero tangential impulse. The minimum squared load convention applies to the normal components only. Before committing either body, the solver checks the actual outgoing speeds, friction directions, impulse limits and total work. Failure to converge within 2,048 iterations returns an error.

## Reproduce the checks

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-sim-cli --example sole_ankle > sole-ankle.json
RUSTC_WRAPPER= cargo test --release --locked -p gz-sim-cli --example sole_ankle
RUSTC_WRAPPER= cargo test --release --locked -p gz-physics-rapier --lib box_plane::moving::tests::sole_tests
```

The example writes every frame. The checked-in summary covers ten frictionless landings at 2, 1, 0.5 and 0.25 ms, including an overhanging ankle loading only one corner, a turned foot, an oblique hinge, initial swing and arrivals one nanosecond to either side of a step boundary. All 40 comparisons passed.

| Quantity | Largest absolute error |
|---|---:|
| Impulse at one corner | < 2.71 × 10⁻¹³ N·s |
| Rebound velocity at one corner | < 4.93 × 10⁻¹⁴ m/s |
| Position of combined normal impulse | < 1.31 × 10⁻¹⁵ m |
| Ankle impulse | < 1.93 × 10⁻¹³ N·s |
| Mean ankle force, 24 steps ending at impact | < 6.13 × 10⁻¹⁰ N |
| Energy balance through rebound | < 1.35 × 10⁻¹³ J |

Separate backend tests compare a frictional landing with a planar analytical solution through the transition from sliding to grip. They reverse the box's local axes, check momentum and energy, preserve the twisting effect of friction and verify that a rejected second strike changes neither body. Bevy tests exercise pause and reset.

## Scope

The opt-in `MultiFidelityBackend::step_moving_ankle_plane` reports all four vertices in `sole`, including unloaded corners. On the bottom face local XY signs run in order (−,−), (+,−), (−,+), (+,+). The combined report includes the full ground moment about the foot center. The step requires a clear lower leg, one strike and all touching vertices closing. The [standing and rocking example](stance-ankle.md) extends a frictionless planar landing with zero restitution into sustained support. Ordinary robot stepping is unchanged.
