# Local physics release roadmap

The local Rust simulator runs rigid-body robots in a Bevy world, including contact, six joint types, commanded motion, sensor observations and reset. The public release candidate also includes the double pendulum, humanoid, gripper and local deformable examples. [Run the release candidate](LOCAL_CPU_MVP.md) · [Supported robot inputs](LOCAL_RIGID_ROBOT.md)

| Iteration | Runnable result | Qualification |
|---|---|---|
| Public candidate 7 | Install the simulator on Linux and run the same motor and gripper tasks as the release checks. | Both Ubuntu installs passed, two CPUs produced identical motion, and the measured gripper placement stayed within 0.089 mm of the continuous fine run. [Release and installation](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0-rc.7) |
| Proposed local stable release | Build the local CPU simulator and optional local GPU backend from the port’s main branch. | Run the upstream port tests, local robot and native client courses, software and physical GPU suites, both coverage profiles and clean package installs on the same source. Verify every shipped crate against the existing coverage targets, then integrate and tag. |
| Subsequent releases | Extend the qualified local robots and consider distributed physics separately. | The full integration and its recorded worker recovery tests are available on the existing review branch. [Full roadmap](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/PHYSICS_RELEASE_ROADMAP.md) |

Release candidate 7 is the first row’s measured build. The current release and its tag can be selected with the installation commands. Each subsequent iteration must retain a runnable Linux package and a reproducible robot task. [Install the published build](LOCAL_CPU_MVP.md) · [Qualification worklog](MULTIFIDELITY_WORKLOG.md)
