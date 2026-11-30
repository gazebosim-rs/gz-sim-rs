# When a suspended gripper starts slipping

A 200 g sphere started slipping at **962 ms** in both the RTX 5090 solver and an independent stiff-contact Rapier simulation. Their upward pad reactions at that instant were **1.580 N** and **1.579 N**. Both dropped the sphere onto the table at **1.142 s**. With strong grip throughout, the previous GPU integration let the sphere creep 1.136 mm in 700 ms. The new integration kept its travel relative to the pads below 0.000001 mm. [All measured outcomes](gripper-slip-course.json)

[![The GPU and CPU spheres fall between the opened fingers and table at 1.100 s](gripper-slip-course.jpg)](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11588%2F)

## Run the experiment or play the recordings

From the source checkout, use an f64-capable Vulkan adapter and a fresh output directory. Use `--case release` for the 200 g release alone. An installed optional GPU preview exposes the same `bin/gripper_slip_course` executable. A normal CPU preview can serve any captured recording. Each case contains its exact SDF, commanded joint displacements and physical readings every millisecond, measurement summary, and independent GPU and CPU replay directories. [Download both recordings for all twelve fixtures](gripper-slip-course.tar.xz)

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features --features gpu-batch \
  -p gz-sim-cli --example gripper_slip_course -- 'NVIDIA GeForce RTX 5090' \
  target/gripper-slip --cpu-contact-hz 1200
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli \
  --bin gz-sim-rs -- --server --replay --web-viewer 11588 target/gripper-slip/release/replay
```

The native CPU recording is `release/cpu-replay`. With gz-web-rs on port 8082, open a single tab for each replay server and press Play. [Watch the GPU release](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11588%2F) · [Watch the CPU release](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11609%2F)

## Phases 1–12

| Phase | Runnable change or physical question | Measured result and recording |
|---:|---|---|
| 1 | Drive matched three-slider mechanisms through the ordinary Bevy GPU command interface and a separate Rapier multibody world. | The independent solvers share initial joint and sphere positions to 1e-15 m, SI mass, geometry, gravity and motor command. Each computes its own drive feedback and contact impulses. All 24 recordings include the initial state. |
| 2 | Hold a suspended 200 g mass under constant preload to distinguish numerical creep from slip caused by opening the clamp. | The former solver crossed the 0.1 mm slip threshold at 762 ms with strong grip still applied. The centered update held the sphere. Play `hold/replay`. |
| 3 | Account for sustained contact impulses in the GPU position integration. | Starting from the free-motion prediction, the new kernel includes half of the contact velocity increment for carriage height, payload height and spin. It runs only when the inner faces are already touching with negligible incoming normal speed, both press on the sphere, and the corrected state clears the floor and lift stops. Boundary regressions cover separated/reimpacting pads, corners, opposite sides and travel limits. |
| 4 | Measure breakaway during a prescribed 300 ms reduction of jaw preload. | Each solver sampled its own falling payload for three consecutive milliseconds while both pads still carried load. The first of those samples was at 962 ms. The previous GPU kernel reported 762 ms. Play `release/replay` and `release/cpu-replay`. |
| 5 | Measure vertical force and loss of contact separately from displacement. | At breakaway the GPU measured 1.3163 N per jaw normal force and 1.5796 N total upward force. Rapier measured 1.3160 N and 1.5793 N. Both lost bilateral grip at 1.028 s. |
| 6 | Change pad friction while holding mass and the drive command fixed. | The 0.3-friction pads failed to suspend 200 g before weakening began. Coefficients 0.6 and 0.9 produced slip at 962 and 987 ms respectively in both solvers. See `low-friction`, `release` and `high-friction`. |
| 7 | Change payload mass at fixed friction and grip. | For 80, 200 and 350 g, the centered GPU and stiff CPU first slipped at 1,008, 962 and 904 ms respectively. The largest difference in the whole-run sphere trajectory over all twelve cases was 0.606 mm. See `light`, `release` and `heavy`. |
| 8 | Bracket the static Coulomb threshold and check negative controls. | For 200 g and friction 0.6, weight requires about 1.635 N per pad. The 1.9 N nominal clamp held and 1.4 N dropped the sphere with stiff contacts. Open and frictionless controls never established a lift. Both solvers agreed on those classifications. |
| 9 | Test a faster unloading ramp and reclose the clamp after slip begins. | A 50 ms ramp moved onset to 750 ms. Reclosing at 963 ms arrested the fall after 0.117 mm peak relative travel. The sphere finished over 114 mm above the floor. See `fast-release` and `catch`. |
| 10 | Compare a compliant native grasp with a stiff-contact reference and vary internal time resolution. | At Rapier’s default moving-contact frequency of 30 Hz the reference slipped at 925 ms in the release case and dropped the 1.9 N nominal hold. At 300, 600, 1,200 and 2,400 Hz, the release onset was 962 ms. CPU substep counts 8, 16, 32 and 64 at 1,200 Hz gave identical onset, bilateral loss and table-return ticks. |
| 11 | Measure public step cost and repeatability, including the existing 2,048-gripper workload. | Four paired processes timed the former and centered GPU paths. Repeated centered runs reproduced every public trace and both replay streams across the twelve cases. The original population and reset reproduced the previous per-tick publication digest and complete sampled-pose history. |
| 12 | Publish playable CPU/GPU trials and independently check the measurements. | The Rust verifier checked all 3,384 archived frames against the jaw and payload traces. Chromium played and rewound the GPU and CPU release, GPU held grasp and GPU catch, checking 4,512 poses and shapes in 564 frames. The verifier checks all twelve terminal outcomes and the slip, travel and impulse gates. |

## Scope of the contact comparison

The trial starts with the sphere on a plane. At 201 ms the carriage starts its lift, then after tick 700 the clamp is weakened from a nominal 6.6 N per jaw. Nominal force is expressed as displacement of the actuator's 1,100 N/m spring beyond the position at which the pad would just touch a rigid sphere. Compliance changes the force actually delivered. The GPU’s `grip_position_update="centered"` option is scoped to the parallel-gripper SDF profile. Passing `--legacy` to the example restores the previous position update for this comparison.

Slip onset is the first of three consecutive 1 ms samples with the sphere at least 0.1 mm lower relative to the jaws than at tick 700, both jaws still loaded, and no table load. Reported forces come from impulses summed over the public millisecond. In Rapier the upward pad impulse is independently recovered from the change in sphere momentum, gravity and the table reaction. The stiff CPU comparison holds all drive, inertia, geometry and friction inputs fixed, and increases only the moving-contact normal response frequency. The same comparison using the softer native model records the **1.9 N hold/drop disagreement** and up to 114.829 mm difference in whole-run position. Physical pad stiffness and friction would need measurement before applying these results to a particular robot.

The acceptance tolerances set before comparing outcomes were 3 ms onset error, 2 mm peak relative-travel error and 5% relative integrated upward pad-impulse error during the weakening interval for initially suspended loads. Across those cases, the largest differences against the 1,200 Hz CPU reference were **0 ms**, **0.052 mm** and **0.101%** respectively. Seven cases slipped, two remained suspended without qualifying slip, and three never established the initial suspended grasp. [Contact, convergence and timing data](gripper-slip-course.json)

## Latency and compatibility

Four paired release trials ran with one gripper, task affinity on logical CPU 4 of the shared Ryzen 9 9950X3D and exclusive use of the campaign’s GPU benchmark lock. The GPU timing covers the command, the public Bevy step and the committed observation. The CPU timing covers the native f64 step and sampled state. Serialization and recording run outside both timers. Median process p95/p99 was 2.453/4.717 ms for the legacy GPU and 2.255/3.761 ms for centered contact. The corresponding sixteen-substep CPU p95/p99 was 0.862/2.220 and 0.919/2.216 ms. These host timings vary with workstation load.

The original population produced the same digest before and after reset and the same sampled poses as its prior release. Its existing four-gripper archive and a fresh live recording were both checked against the current output, including all 928 poses and shapes in each. The live recorder chose different wall-clock publication instants. Both archives preserve the actual solver state at each published instant. [Existing population and recordings](gpu-gripper-live-actions.md)

The independent course verifier runs against any freshly generated stiff-reference course directory.

```sh
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin gripper_slip_course -- target/gripper-slip
```

All three affected scalar gripper regressions and strict Clippy passed. Instrumented native and hardware runs covered 323/334 changed executable lines (96.71%) and 643/676 changed mapped regions (95.12%) in the course and its affected production and native-reference sources against `b8eb56e`. The independent Rust verifier covered 163/163 executable lines and 327/331 regions (98.79%), including runs with corrupt inputs, incongruent clocks, missing poses and the incompatible compliant reference. These are changed-source and verifier measurements. [Coverage and compatibility receipts](gripper-slip-course.json)
