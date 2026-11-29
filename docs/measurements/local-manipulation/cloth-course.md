<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Pick up and place a folded cloth

The arm raised an 8.4 g folded cloth **151 mm**, carried it **22.29 mm sideways**, then released it on a 200 × 180 mm table. With its jaws held open, the arm waited at the pickup pose and the table kept the full load. Each replay shows the 12 independently simulated material points and the articulated arm. To frame the lift, select the source table in the scene tree, press F with the pointer over the viewport, and scroll out until the whole arm is visible. [Watch the carry](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11578%2F) · [Watch the missed pickup](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11579%2F)

![The gripper carrying the folded orange and blue swatch](cloth-course.jpg)

## Run it locally

From the simulator checkout, run these commands with a fresh output directory. The example writes the exact SDF, measured results, body and particle poses, and a portable recording. Its command and sensor feedback run in Rust on the Bevy simulation thread.

```sh
RUSTC_WRAPPER= cargo run --locked --release --no-default-features -p gz-sim-cli \
  --example local_robot_foundations -- cloth-course target/cloth-nominal --case nominal
RUSTC_WRAPPER= cargo run --locked --release --no-default-features -p gz-sim-cli \
  --bin gz-sim-rs -- --server --replay --web-viewer 11578 target/cloth-nominal/replay
```

For the control, use `--case open-jaws`, a fresh directory and port 11579. To watch the measured runs directly, unpack the bundle and serve its replay directory with the same server command. Run the frontend on port 8082 and open the links above. [Portable recordings](cloth-course-replays.tar.xz) · [Frontend setup](../../LOCAL_CPU_MVP.md#watch-the-recordings)

```sh
mkdir -p target/cloth-recordings
tar -xJf docs/measurements/local-manipulation/cloth-course-replays.tar.xz -C target/cloth-recordings
(cd target/cloth-recordings/cloth-course && sha256sum --quiet -c SHA256SUMS)
```

## What the trials measured

Both fingers must register more than 0.05 N of measured normal force for 20 consecutive milliseconds in the pickup window. A failed pickup holds the approach pose. After a successful pickup the shoulder rotates during the lift. The gripper opens only after the table carries the load and the measured center of pressure fits inside the table's 55 mm inset. The nominal grasp confirmed at 618 ms and opening began at 3,097 ms. Over the final 100 ms, the table carried the full weight, the pads registered zero force, and the nearest finger was 75.83 mm clear. [All eight runs](cloth-course.json)

| Run (`--case`) | Cloth mass | Stiffness multiplier | Sideways travel | First opening | Peak stretch or compression |
| --- | ---: | ---: | ---: | ---: | ---: |
| `nominal` | 8.40 g | 1.0 | 22.29 mm | 3,097 ms | 0.031% |
| `light-soft` | 7.56 g | 0.9 | 22.30 mm | 3,101 ms | 0.035% |
| `light-stiff` | 7.56 g | 1.2 | 22.30 mm | 3,109 ms | 0.040% |
| `heavy-soft` | 10.08 g | 0.9 | 22.28 mm | 3,087 ms | 0.035% |
| `heavy-stiff` | 10.08 g | 1.2 | 22.28 mm | 3,095 ms | 0.027% |
| `compliant-fold` | 8.40 g | 0.5 | 22.32 mm | 3,021 ms | 0.092% |
| `edge` | 8.40 g | 1.0 | 44.43 mm | Held closed | 0.050% |
| `open-jaws` | 8.40 g | 1.0 | <0.001 mm | Pickup withheld | <0.001% |

The four crossed load and stiffness settings used the same control gains. Stiffness scales the inverse of the authored stretch, shear and bending compliance. The compliant-fold case also doubled jaw damping from 1.5 to 3 N·s/m. Its two layers contacted during landing on three measured ticks between 2,495 and 2,521 ms, delivering 17.02 µN·s of compressive impulse. The nominal swatch retained a small clearance throughout. The edge run kept the jaws closed despite 1,319 table readings above 80% of weight because the pressure location fell outside the release margin. [Loads, skin clearances and decision clocks](cloth-course.json)

Each 1 ms actuator interval contained 32 rigid/material exchanges. The audit compared the change in cloth linear and angular momentum to gravity and the three measured boundary impulses. It shifted contact moments to a common fixed origin at the table center and integrated gravity torque from the two endpoint centers of mass by the trapezoidal rule. Across all 34,400 actuator intervals the largest discrepancies were 1.58 × 10⁻¹⁷ N·s and 8.54 × 10⁻⁹ N·m·s. Independent triangle distances checked the gap between the panels at each committed endpoint. The nearest gap was 0.86 µm. Finite-box distances put the largest endpoint table penetration below 6 × 10⁻¹⁵ m. Contact can form and clear inside the 1 ms measurement interval.

The qualification covers an unpinned 4 × 3 swatch. Its two fingers act on the free material through contact, and the fixed bench receives one-way reactions. At 0.35× stiffness with the compliant-fold controller, the solver rejected an unresolved surface interaction and the command published no partial archive. Finer mesh behavior and other garments need separate qualification. The recorded p95 values include competing local development runs.

The Rust browser verifier checked all 346 frames in the two published recordings. It compared 8,650 displayed poses and shapes against the native archive and 4,152 particle positions against independent physics samples, then rewound both recordings successfully. Each trial's browser receipt travels in the bundle. [Viewer evidence and recordings](cloth-course-replays.tar.xz)

Four Rust regressions cover a missed delivery, an invalid mass, an unresolved fold and failures while writing the SDF or results. The existing sheet-jaw and finite-table setdown examples also ran successfully. LLVM covered 271 of 274 changed executable lines (98.91%) and 487 of 509 changed regions (95.68%) across the cloth example and its shared helpers relative to `696be5d`. Strict release Clippy passed.
