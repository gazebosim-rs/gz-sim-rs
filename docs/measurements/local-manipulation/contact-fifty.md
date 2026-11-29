# Fifty more local robot physics phases

Phases 51–100 extend the previous fifty-phase release with contact materials, a moving catch, single-machine warehouse pose publication and a wheeled robot that learns how far it needs to stop. Every course has a native recording and a runnable Rust entry point.

| Phases | Runnable result | Measurements and recordings |
|---|---|---|
| 51–62 | Set gripper pad stiffness and damping and compare the GPU against independent CPU contact models and static loads. | [Finite pad calibration](finite-pad-calibration.md) |
| 63–74 | Open moving jaws, detect the unsupported parcel, reclose under load, and measure the catch or miss against finer continuous dynamics. | [Moving gripper](moving-grip-catch.md) |
| 75–86 | Publish native link, local and model poses for flat rigid hierarchies and measure the full 100,000-deck simulation. | [Warehouse publication](warehouse-publish-course.md) |
| 87–96 | Measure dry and icy stops, account for spinning wheels and known latency, survey the loaded transition and brake before a marked line. | [Braking course](braking-course.md) |
| 97–100 | Run integrated regression, measure changed-code coverage, check native playback, and build and test the Linux preview from clean source. | Qualification below |

## Qualification

**97. Integrated regression.** The CPU library and integration suites for the scene, CLI and simulation core passed 1,618 tests across their supported environments. The native Gazebo clock test needs the pinned Zenoh SDK and passed in its qualified Ubuntu container. Fifteen opt-in tests were skipped by the broad CPU invocation. All 58 GPU library tests ran on the RTX 5090, including the hardware tests. The four courses also ran their targeted examples and strict Clippy checks.

**98. Changed-code coverage.** The combined LLVM counters below cover the Rust production paths and installed examples changed since `c03c58e`. Each affected crate exceeds the repository’s 95% target for both measures. The individual course guides give the scope and report the uncovered paths.

| Crate | Changed executable lines | Changed mapped regions |
|---|---:|---:|
| gz-physics-gpu | 81/82 (98.78%) | 142/144 (98.61%) |
| gz-sim-cli | 815/833 (97.84%) | 1,514/1,571 (96.37%) |
| gz-sim-scene | 227/232 (97.84%) | 356/362 (98.34%) |

**99. Native visual playback.** Chromium played and rewound five gz-web-rs recordings. The viewer checks compared 6,189 displayed poses and shapes with the native archives. Separate coarse and fine catch recordings, the calibration runs and an independent wheel survey are in the four course downloads.

[Watch the pad release](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11601%2F) · [Watch the moving catch](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11602%2F) · [Watch the warehouse](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11603%2F) · [Watch the surveyed stop](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11604%2F) · [Watch the late stop](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11605%2F)

**100. Clean installed previews.** Both packages were built from upstream source commit `88b3e07`. On Ubuntu 24.04 the installed CPU tools regenerated both braking profiles, the stop and overshoot, the surveyed load transition, the delayed catch, the missed catch and the 1,000-deck warehouse. The two catch outcomes, every adaptive/fine trace and frame, and both wheel traces matched the source runs. The existing cloth, humanoid, wheel and 100,000-deck checks also passed. On a physical RTX 5090 the installed optional GPU supplement reproduced the compliant and rigid gripper traces and recordings, the independently predicted static force, and the mixed robots' state and samples. Each package was run unprivileged with networking disabled. [CPU installation and checksums](contact-fifty-cpu-install.json) · [GPU installation and checksums](contact-fifty-gpu-install.json) · [Build the CPU package](../../LOCAL_CPU_MVP.md#build-the-installable-preview) · [Build the GPU supplement](../../LOCAL_GPU_PACKAGE.md)

These are review previews. The 100,000-deck simulation remains below the 100× design target and the full repository gate is open. The next contact release will target the first stand impact in the missed catch. [Hosted repository gate for the tested source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46294535302) · [Release roadmap](../../PHYSICS_RELEASE_ROADMAP.md)
