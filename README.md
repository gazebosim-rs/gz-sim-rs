<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust

Gazebo Rust runs supported SDF worlds with Bevy ECS, f64 physics, built-in
simulation systems and Gazebo protobuf messages over upstream Rust Zenoh.
The 1.2 release packages the Linux x86-64 local CPU simulator, robot controls
and recording/replay tools. The separate gzweb-rs frontend displays live worlds
and recordings.

[Download and run a robot](docs/LOCAL_CPU_MVP.md) ·
[Watch the walking robot and rocking foot](docs/measurements/local-manipulation/walking-robot.md) ·
[Cross a ridge, recover from a push and measure foot slip](docs/measurements/local-manipulation/terrain-walk.md) ·
[1.2 support matrix](docs/SUPPORT.md) ·
[Releases](https://github.com/gazebosim-rs/gz-sim-rs/releases)

Support is defined by the selected backend, build features and admitted world
configuration. The source also retains bounded Rapier f64, TPE, camera and GPU
profiles; their availability in source does not put them in every packaged
executable. Read the support matrix before selecting a profile. This release
does not claim complete Gazebo feature or SDF parity.

For a source checkout, use the pinned Rust toolchain and locked dependencies:

```sh
cargo run --locked -p gz-sim-cli -- crates/gz-sim-scene/tests/fixtures/fall.sdf --iterations 100
```

For local articulated robots, controls and gzweb-rs playback, follow the
[CPU guide](docs/LOCAL_CPU_MVP.md). The [local robot guide](docs/LOCAL_RIGID_ROBOT.md)
and [physics measurements](docs/PHYSICS_RELEASE_ROADMAP.md) describe concrete
workloads and their measured limits. The independent viewer is maintained in
[gzweb-rs](https://github.com/gazebosim-rs/gzweb-rs).

Interoperability is at the [wire protocol](docs/WIRE_INTEROPERABILITY.md).
Clients must implement the declared messages, topics, discovery and service
semantics. C++ APIs, plugins, ABI and client SDKs are outside the product contract.
DART and MuJoCo backends are retired. Existing reference data and failed runs
remain historical evidence.

Contributor guidance: [architecture](docs/ARCHITECTURE.md),
[decisions](docs/DECISIONS.md), [delivery plan](docs/DELIVERY_PLAN.md),
[testing and coverage](docs/TESTING.md) and [agent instructions](AGENTS.md).
Run `python3 scripts/verify.py` only after the complete bounded change and
independent source review. Install the staged hook with
`git config core.hooksPath .githooks`; it verifies an isolated staged tree.
Required strict coverage, staged checks and hosted CI remain mandatory.

The independent sdformat-rs, schema-only gz-msgs-rs and separately owned
[Fuel tools](https://github.com/gazebosim-rs/gz-fuel-tools-rs) remain separate
projects. The [progress tracker](https://gazebosim-rs.github.io/rewrite-progress/)
records delivery status. Earlier development checkpoints are preserved in
[the pre-1.0 README](https://github.com/gazebosim-rs/gz-sim-rs/blob/8d29774eeaa89d8f923e184de52f758cb78c06bd/README.md);
their former “current” and “Latest” labels describe their recorded dates.

Copyright (C) 2026 Open Source Robotics Foundation. Licensed under
[Apache License 2.0](LICENSE); see [NOTICE](NOTICE). Imported material retains
its original license and attribution notices.
