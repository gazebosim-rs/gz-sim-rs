<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Moving cable preview and verification

The installed robot and reference executable use the same Bevy SDF loader as the simulator. The robot controls its rail, lead screw and jaws and uses the contact readings to decide when to release. The shelf’s 1 kg plate is attached to a vertical prismatic joint. [Run the preview](../../LOCAL_CPU_PACKAGE.md#weigh-a-cable-and-place-it-on-a-moving-shelf) · [Transfer and missed grip](moving-cable.md) · [One-way sag and two-way force checks](cable-support-reference.md) · [Open the gz-web-rs recordings](moving-cable-view.md)

## Checking an off-center contact in a moving frame

The shelf’s guide constrains rotation. A separate free-receiver trial tests the rotation produced by a cable striking a finite box off center. It uses an anisotropic 2 kg receiver and a frictional two-particle cable. One run starts the receiver at rest. In its paired run both receiver and cable start with an extra (0.25, 0.5, −0.125) m/s. Changing the observer’s constant velocity should leave their relative motion unchanged.

The test compares each particle and the receiver after subtracting that uniform drift on all 800 public steps. It reconstructs the receiver’s change in linear and angular momentum against a native free-motion prediction, about the fixed beginning-of-step center used by the contact sensor. It also measures the cable’s change in momentum from its particle velocities. Test tolerances are 1 µm on the relative positions, 10 µrad/s on angular velocity, and 10⁻¹⁰ N·s and N·m·s on the respective impulse balances.

| Cable substeps | Peak impulse on box (N·s) | Peak angular impulse (N·m·s) | Largest linear residual (N·s) | Largest angular residual (N·m·s) |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0.481575 | 0.0975143 | 1.95 × 10⁻¹⁶ | 6.56 × 10⁻¹⁶ |
| 2 | 0.481518 | 0.0975000 | 1.56 × 10⁻¹⁶ | 6.39 × 10⁻¹⁶ |
| 4 | 0.481462 | 0.0974859 | 2.34 × 10⁻¹⁶ | 6.16 × 10⁻¹⁶ |

Relative positions matched to within 4 × 10⁻¹⁴ m. These are conservation and frame-invariance checks on this fixture. For absolute deformation and support-load accuracy, use the independent elastic benchmark. [Receiver test](../../../crates/gz-sim-scene/tests/anisotropic_receiver.rs) · [Elastic benchmark](cable-support-reference.md)

```sh
RUSTC_WRAPPER= cargo test --release --locked --no-default-features -p gz-sim-scene \
  --test anisotropic_receiver cable_landing_on_a_travelling_receiver -- --nocapture
```
