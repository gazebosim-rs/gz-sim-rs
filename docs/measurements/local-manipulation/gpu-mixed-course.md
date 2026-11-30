# A mixed GPU population of lifting grippers and reaching arms

One Bevy world advances 1,024 two-joint arms and 1,024 three-slider grippers on an RTX 5090. Each arm follows and reverses a commanded reach. Each gripper attempts to lift a sphere, carries it and opens its fingers. At 600 ms the two frictional test grippers held their spheres 119 mm and 115 mm above the table. The frictionless gripper and open-jaw control left theirs on the table. [Physical and timing measurements](gpu-mixed-course.json)

[![An arm reverses its reach beside two grippers. Only the frictional gripper lifted its sphere.](gpu-mixed-course.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11590%2F)

## Phases 25–36

| Phase | Delivered behavior | Measured check |
|---|---|---|
| 25. Register two robot types | One fixed-layout f64 record holds an independently articulated arm and gripper. Typed actuator commands give the arm two relative angles and the gripper three absolute slider positions. | Bad link length or sphere radius rejects the entire registration before device allocation. |
| 26. Advance both robots | The Rust GPU kernel runs the existing one-millisecond arm solver and four 0.25 ms gripper contact substeps in the same dispatch. | Separate kernels reproduce the sampled joint, payload and contact fields at every public boundary. |
| 27. Admit a whole action vector | Validate every arm angle and gripper stop bound before updating any target. | A short vector, a nonfinite angle in the last row and an out-of-range last-row lift target all leave earlier rows and both targets intact. |
| 28. Keep held targets on the device | Compare the actual command bits before uploading. | The 2,048-robot schedule has 768 resident ticks and 32 uploads per 800-tick epoch. |
| 29. Stop and restore the shared clock | Both mechanisms use the ordinary paused Bevy clock and reset path. | A paused tick produces no device measurement. Reset restores every initial state word before the next dispatch. |
| 30. Check reaching under load | A separate fine Rapier model drives the same targets from its own joint feedback. | Five arm tip paths agree within 0.162 mm throughout the reach and reversal. |
| 31. Check grasp, lift and release | A second fine Rapier model resolves both fingers and the table independently. | Maximum sphere path difference is 0.673 mm. The two lifted and two unlifted controls agree in both solvers. Normal impulses are reported separately for each surface. |
| 32. Compare the complete population | Run the corresponding independent arm and gripper Bevy worlds with the same commands on every tick. | The 800-frame digest includes every f64 field in all 2,048 robot states. It matches the fused dispatch. |
| 33. Exercise a partially full GPU workgroup | Run 65 pairs across two 64-invocation workgroups. | The last occupied row matches both homogeneous kernels and its own native controls. Reset also reproduces the entire 130-robot stream. |
| 34. Measure the complete observed tick | Time action production, command submission, Bevy stepping, dense readback and hashing all observations at 2,048 robots. | The table below gives public-step and device timing along with exact transfer counts. |
| 35. Repeat across process and epoch boundaries | Start three fresh processes and reset each mixed world once. | All six 800-tick streams have the same digest, as do the three independent two-world controls. |
| 36. Publish a native recording | Record actual arm link and gripper states on the shared clock at 20 ms intervals. | Chromium displayed all 41 frames, checked 738 poses and shapes, and rewound to the first frame. |

The fixture packs one arm and one gripper per row. It supports equal-size independent populations and a 1 ms public clock. Arm masses, lengths, goals and replan times vary by row. Grippers vary the sphere mass, pad friction, aperture and timing. Robots have independent coordinate systems. The recorded view translates three sampled mechanisms into one display for comparison. This workload uses typed physics resources in Bevy. SDF import for heterogeneous robot populations, cross-robot contact and arbitrary proportions remain open.

## Reproduce the measured run

From the Rust workspace on a machine with an f64 Vulkan GPU, name the hardware adapter and a new output directory. The qualification runner accepts 4–1,024 arm–gripper pairs. The physics library sizes its own buffers against the selected adapter. The executable writes a complete timing CSV, a result, sampled physical coordinates and a native recording. It also runs the independent homogeneous and fine Rapier controls.

```sh
RUSTC_WRAPPER= cargo run --release --locked -p gz-physics-gpu --example mixed_robot_course -- \
  'NVIDIA GeForce RTX 5090' 1024 target/mixed-robot-trial
```

To use the recorded result on a CPU-only workstation, extract it and run the ordinary replay server with gz-web-rs on port 8082. Press Play. The recording follows one arm, a frictional grasp and a frictionless grasp. Each robot was sampled from the full population. [Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11590%2F) · [Native recording](gpu-mixed-course-view.tar.xz)

```sh
mkdir -p target/mixed-robot-playback
tar -xJf docs/measurements/local-manipulation/gpu-mixed-course-view.tar.xz -C target/mixed-robot-playback
(cd target/mixed-robot-playback/gpu-mixed-course && sha256sum --quiet -c SHA256SUMS)
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-rs -- \
  --server --replay --web-viewer 11590 target/mixed-robot-playback/gpu-mixed-course/replay
```

## Numerical accuracy

The arm uses independent f64 Rapier motor torques and eight native substeps per public tick. The gripper control uses its own native joint velocities and 16 native substeps. Each actuator holds the same target for the public millisecond. Five reference rows include the first four control groups and the very last occupied row. The 0.08 kg grasp’s integrated left and right normal impulses were 4.054 and 4.064 N·s, against 3.781 and 3.762 N·s in Rapier. The largest integrated pad discrepancy across these samples was 8.05%. This difference persists even when the sphere’s trajectory closely matches. The centered-contact experiment is evaluated with the separate slip course. [Per-row impulse and motion results](gpu-mixed-course.json)


## Cost of a shared dispatch

The Ryzen 9 9950X3D host used logical CPUs 8–11 and the GeForce RTX 5090 used Vulkan f64 with driver 595.99.02. Each of three fresh processes ran two fused episodes separated by reset, then one independent two-world episode. The public tick includes generating all 5,120 actuator targets, applying the commands, advancing the Bevy physics clock or clocks, reading back both mechanisms and hashing the complete state. The separate control interleaves the two observations before hashing. CPU reference simulation, CSV writing and recording run outside the timer. Hardware use was serialized with the slip campaign.

| Execution | Median robot steps/s | Median observed p95 | Median observed p99 | Upload per episode | Readback per episode |
|---|---:|---:|---:|---:|---:|
| One dispatch and clock | 2,998,235 | 0.775 ms | 1.477 ms | 20,971,520 B | 524,313,600 B |
| Two homogeneous Bevy worlds | 2,320,648 | 0.953 ms | 1.979 ms | 11,304,960 B | 524,339,200 B |

All six mixed episodes exceeded the 10,000 robot-step/s target for this typed workload. Observed mixed throughput ranged from 2,625,132 to 3,057,659 robot-steps/s. A change in either robot’s command uploads both packed records, explaining the higher upload total. The mixed dispatch used 16 workgroups, 655,360 bytes of resident physical state and 1,310,784 bytes of explicit device buffers. These timings cover dense physics observations in one Bevy resource. They exclude publication of distinct SDF links and joint sensor components, which the earlier gripper workload measured. [All epochs and percentiles](gpu-mixed-course.json) · [SDF sensor and link benchmark](gpu-gripper-live-actions.md)

## Verification

The mixed-batch qualification ran 54 GPU library tests, including the hardware cases, and strict Clippy passed. The integrated follow-up also ran both new gripper regressions, with all 56 tests passing in one hardware-enabled invocation. Instrumented execution covered 58/58 changed mapped engine lines and 101/101 regions. The runnable example and its new support code covered 398/406 mapped lines and 839/879 regions. Invalid lane geometry, invalid actions, unsupported sizes, an absent hardware adapter and an existing output directory were exercised alongside the complete 65-pair course. Native playback through Ubuntu’s CPU-side server requires the packaged archive alone. [Per-file coverage, reset digest and references](gpu-mixed-course.json) · [Raw timings, browser receipt and recording](gpu-mixed-course-view.tar.xz)
