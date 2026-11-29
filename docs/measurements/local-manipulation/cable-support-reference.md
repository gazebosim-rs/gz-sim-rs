<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Cable sag and the load carried by a support

Two fixed ends hold a 220 mm cable span with a 22 g mass at its center. With the platform clear, the simulation gave 13.823–13.825 mm of mean sag against a prediction of 13.825 mm. Raising the platform until it supports the center limits the sag to 10 mm. The support then carries 0.1337 N of the 0.21582 N weight and the angled cable carries the balance. [Authored SDF](../../../examples/worlds/cable_support_reference.sdf) · [Six physical runs](cable-support-reference.json)

## Independent static reference

The SDF has one free particle, two pinned endpoints and two elastic links. The XPBD bending link connects the two pins, so its distance stays fixed throughout the motion. The free mass starts level with the anchors at Z = 200 mm and the solver advances under gravity. The anchors are 220 mm apart and the rest length of each elastic segment is 110 mm. For a sag of `s`, the segment length is `L = sqrt(0.110² + s²)`. Each segment tension is `T = (L − 0.110) / 0.001` newtons, with compliance in metres per newton. The vertical cable force at the center is `2 T s / L`. Solving for equilibrium against gravity gives 13.824891 mm of sag and 0.865358 mm of extension per segment.

The contact case adds a fixed 80 mm wide platform with its top at Z = 188 mm. The center particle radius is 2 mm. At equilibrium the platform bears the weight remaining after the elastic contribution at 10 mm sag. In the unloaded control the same platform is below the cable’s reach. Both use the ordinary Bevy SDF loader, a 1 ms public clock, eight XPBD iterations per soft substep and zero friction. Each row averages the last 500 ms following a 30 s settling interval. The platform force is its measured downward contact impulse divided by the public timestep. One-way coupling leaves the prescribed support fixed.

| Platform | Soft substeps | Mean sag, mm | Mean extension per segment, mm | Load on platform, N |
| --- | ---: | ---: | ---: | ---: |
| Clear | 1 | 13.823269 | 0.865156 | 0 |
| Clear | 2 | 13.824486 | 0.865307 | 0 |
| Clear | 4 | 13.824969 | 0.865368 | 0 |
| Supporting | 1 | 9.999921 | 0.453603 | 0.133622 |
| Supporting | 2 | 9.999995 | 0.453610 | 0.133668 |
| Supporting | 4 | 10.000000 | 0.453610 | 0.133680 |

Across the six runs, the largest instantaneous sag error was 3.98 µm, the largest extension error was 0.50 µm and the largest platform load error was 0.062 mN. The test checks every sample in the observation window against 50 µm for sag, 10 µm for each link extension, 1% of the free weight for load error and 1 mm/s for residual speed. These comparisons apply to a lumped central load with straight elastic segments. The robot trial below uses a free cable with mass distributed among eleven particles.

## Run the one-way reference

From the installed preview, run `./bin/cable_support_reference`. From the repository root, run the example and its regressions with the commands below. The JSON output records the analytic and measured quantities in SI units.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-scene --example cable_support_reference
RUSTC_WRAPPER= cargo test --release --locked --no-default-features -p gz-sim-scene --example cable_support_reference
```

## Independent two-way momentum checks

The moving-shelf qualification records the cable momentum, five signed impulses on the two jaws and three stations, and the shelf position, vertical velocity and commanded drive force at each 1 ms update. For the cable, the vector sum of the momentum change, the opposite of the gravity impulse, and all five signed impulses on the fixtures must be zero. For the shelf, multiplying the vertical velocity change by its 1 kg mass and subtracting the applied drive and gravity impulses gives the contact impulse received along its free vertical axis. The staggered coupling applies the previous soft tick’s load to the next rigid update. The checker compares these two independently measured signals at that offset on every tick, including the first and last loaded ticks.

Run the checker against the four output directories produced by the example. It requires a continuous trace from tick zero through 14,000, checks the case settings, and reports the weight from the held jaws, the final shelf contact, and the shelf motion and motor. Its regression uses a synthetic transfer at a known instant to reject a missing receiver reaction, a reversed contact sign, an incomplete trace and mismatched resolution labels. [Trace checker](../../../tools/physics-audit/numerics/src/bin/cable_support_check.rs)

```sh
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin cable_support_check -- target/moving-cable
```

| Robot run | Median mass from the jaws, g | Final mass from shelf motion and drive, g | Final mass left on pickup, g | Shelf travel with at least 90% of the weight, mm |
| --- | ---: | ---: | ---: | ---: |
| 1 soft substep | 21.997 | 22.000 | 0 | 19.377 |
| 2 soft substeps | 21.990 | 22.000 | 0 | 19.335 |
| 4 soft substeps | 21.995 | 22.000 | 0 | 19.263 |
| Open jaws, 2 soft substeps | 0 | 0 | 22.000 | 0 |

In each successful trial the jaws averaged their vertical loads over 4.201–4.600, 4.601–5.000 and 5.001–5.400 s. The middle estimate by magnitude is shown above. The two shelf mass estimates use the last 500 ms. Over 56,000 public updates the largest cable momentum imbalance was 7.07 × 10⁻¹⁸ N·s and the largest shelf impulse imbalance was 1.47 × 10⁻¹⁷ N·s. Shifting the shelf check forward by one material sample increases the peak discrepancy to 0.00413 N·s. These measurements confirm the delayed transfer and its sign. The real impact force history still needs calibration. [All force-balance results](cable-support-balance.json)

The standalone checker passed its two regression tests and strict Clippy. LLVM exercised 133/133 executable lines and 228/232 regions in the checker across real runs and rejected inputs.
