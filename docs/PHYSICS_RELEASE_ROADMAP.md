# Local physics release roadmap

The local Rust simulator runs rigid-body robots in a Bevy world, including contact, six joint types, commanded motion, sensor observations and reset. The v0.1.0 release also includes the double pendulum, humanoid, gripper and local deformable examples. [Run the stable release](LOCAL_CPU_MVP.md) · [Supported robot inputs](LOCAL_RIGID_ROBOT.md)

| Iteration | Runnable result | Qualification |
|---|---|---|
| Public candidate 7 | Install the simulator on Linux and run the same motor and gripper tasks as the release checks. | Both Ubuntu installs passed, two CPUs produced identical motion, and the measured gripper placement stayed within 0.089 mm of the continuous fine run. [Release and installation](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0-rc.7) |
| Stable v0.1.0 | Install the Linux x86-64 simulator, run the motor and gripper, and inspect a collision and restart in gz-web-rs. | All 20 shipped crates passed the coverage targets. Two CPUs and two GPUs qualified the build, and the public download ran offline. [Release and runnable examples](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0) |
| Wheeled robot v0.1.1 | Turn, detect sliding and brake as the wheels reach an unannounced traction change. | Compare braking distance, heading, loaded wheel slip and p95 step cost against a continuous fine run. Repeat after reset and on a dry floor. [Run the wheeled robot](measurements/local-manipulation/wheel-turn-stop.md) |
| Loaded arm and gripper v0.1.2 | Carry 100, 200 and 400 g parcels, then watch what happens when the grip weakens or opens. | Thirteen trials reproduced after reset. Measured holding and slipping forces bracketed the friction prediction at every mass. [Run the loaded arm](measurements/local-manipulation/loaded-arm-grip.md) |
| Next local robot | Place light parcels on a shelf and open the fingers when the shelf takes the load. | The moving arm already carries all three masses across 462 mm. Verify that the 100 and 200 g parcels also release reliably, while a partial or missed placement keeps the fingers closed. |
| Subsequent releases | Extend the qualified local robots and consider distributed physics separately. | The full integration and its recorded worker recovery tests are available on the existing review branch. [Full roadmap](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/PHYSICS_RELEASE_ROADMAP.md) |

Release candidate 7 is the first row’s measured build. The current release and its tag can be selected with the installation commands. Each subsequent iteration must retain a runnable Linux package and a reproducible robot task. [Install the published build](LOCAL_CPU_MVP.md) · [Qualification worklog](MULTIFIDELITY_WORKLOG.md)
