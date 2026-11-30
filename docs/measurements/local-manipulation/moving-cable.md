<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Weighing a cable and setting it on a moving shelf

A screw-driven gripper lifted a loose 22 g cable by 186 mm, weighed it while suspended, and carried it over a barrier. The shelf was rising at 14.2–14.3 mm/s when the cable first touched it. After the gripper opened, the shelf completed its 30 mm commanded rise and carried the entire 0.21582 N weight at rest. The open-jaw control measured zero weight, stayed at pickup, and left the moving shelf unloaded. [Watch the lift, placement and empty grasp](moving-cable-view.md) · [Exact two-substep SDF](../../../examples/worlds/local_moving_cable.sdf)

| Cable substeps per 1 ms | Mass from grip | Center rise | Greatest sag while weighing | Peak segment strain | Shelf contact | First open command | Smallest final shelf edge margin |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 21.997 g | 185.96 mm | 71.14 mm | 0.2232% | 10.650 s | 10.756 s | 25.38 mm |
| 2 | 21.990 g | 186.16 mm | 70.75 mm | 0.0831% | 10.653 s | 10.751 s | 25.15 mm |
| 4 | 21.995 g | 186.25 mm | 70.85 mm | 0.0558% | 10.658 s | 10.756 s | 25.84 mm |

The release decision uses the force the robot actually measured. The controller sums the upward forces from the two jaws and takes the median of three 400 ms averages, covering 4.201–4.600, 4.601–5.000 and 5.001–5.400 s inclusive. In the two-substep run those windows measured 0.21603, 0.21572 and 0.21313 N. This median keeps one disturbed window from setting the release threshold. An empty reading below 0.035 N prevents travel. For a gripped cable, the jaws open on the next public tick after the shelf has continuously carried at least 90% of the measured weight for 30 ms.

## How both sides of the contact were checked

The shelf is a 1 kg rigid body on a vertical prismatic joint. An upward force balances its empty weight and a position and velocity controller moves its target 30 mm from 9.5 to 12.5 s. Its finite stiffness lets the additional cable weight deflect the shelf by 0.863 mm at rest. Two independent observations give the final load. The cable's downward contact impulse averaged **0.215820 N** over the last 500 ms, and the shelf drive supplied **0.215820 N** above its own weight in each successful trial.

Each tick records cable momentum from eleven particle velocities, shelf height and speed from its rigid body, the actual actuator effort, and the five XPBD boundary impulses on the left jaw, right jaw, pickup table, receiving shelf and obstacle. The change in particle momentum equals gravity minus those five impulses. The articulated-contact implementation applies each measured boundary wrench on the following rigid solve. Along the free vertical axis, the 1 kg shelf's momentum change therefore equals drive impulse minus gravity impulse plus the **previous tick's** cable impulse on the shelf. The largest per-tick discrepancy across all four trials was below 7.1 × 10⁻¹⁸ N·s for the cable and 1.5 × 10⁻¹⁷ N·s for the shelf. A test resets while the moving shelf carries load at 10.7 s and reproduces all 10,701 observations from time zero through that contact.

These force checks cover a vertical guide with a comparatively heavy receiver and a locally coupled cable. The first touch varies by 8 ms over the three soft-step settings. Sag and extension against an independent static calculation are measured separately. [Elastic reference](cable-support-reference.md) · [Independent trace audit](cable-support-balance.json)

## Reproduce the handoff

From the installed preview, run `./bin/serial_cable --moving-support cable-run` with a fresh output directory. From the source checkout, use the following commands.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example serial_cable -- --moving-support cable-run
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  cable-run/soft2/replay --server --replay --web-viewer 11576
```

The four subdirectories `soft1`, `soft2`, `soft4` and `open` each contain the exact world, per-millisecond trace, result, native recording, independent particle positions and named replay frames. [Open the two-substep delivery in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11576%2F)
