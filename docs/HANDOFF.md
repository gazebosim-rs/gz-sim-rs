<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust 1.1 handoff

Version 1.1.0 builds on Main `735a059f96f59a6946b4a54dc26210b9c776ef68`.
It adds [rocking impacts and a free-standing walking robot](measurements/local-manipulation/walking-robot.md)
to the Linux x86-64 CPU package. Keep the independent ankle checks separate
from the measured balance, foot loads and reset checks on the powered robot.
See [support](SUPPORT.md) and the [delivery plan](DELIVERY_PLAN.md).

Interoperability remains
[wire-only](WIRE_INTEROPERABILITY.md). Preserve Rapier f64, TPE, local CPU
multi-fidelity/XPBD, optional GPU and renderer checks. DART/MuJoCo and dedicated
C++ obligations remain cancelled; cancellation is not a passing test.

Finish implementation, meaningful regressions, documentation and independent
source review before one consolidated required verification cycle. Batch actual
failures before affected reruns. The final staged hook, strict coverage, hosted
CI and exact-source package/install/publication checks remain acceptance gates.
Preparation and inherited passes do not qualify the new release. Actual release
outcomes belong in the release evidence and maintained tracker.

Preserve frozen trees, golden data and provenance, original failed runs, pending
worktrees and the Fuel owner's work. Leave the live demo running across turns;
no automatic session expiry or stop/restart is authorized. The separately queued
optional Python delivery is outside this release.

The original development handoff, including historical M76 and earlier pending
claims, remains in [Git history at the selected base](https://github.com/gazebosim-rs/gz-sim-rs/blob/8d29774eeaa89d8f923e184de52f758cb78c06bd/docs/HANDOFF.md).
Those former “current” checkpoints do not select new work or revive retired
C++ jobs. The [decision register](DECISIONS.md) and current owner guidance govern
remaining work; unsupported retained features are not silently cancelled.
