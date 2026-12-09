<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust 1.0 handoff

The current bounded delivery releases the existing Linux x86-64 local CPU
simulator and documents the retained source profiles. Read [support](SUPPORT.md)
for the public boundary and [the delivery plan](DELIVERY_PLAN.md) for scope,
dependencies and acceptance. This is not a full-parity implementation wave.

The selected base is Main `8d29774eeaa89d8f923e184de52f758cb78c06bd`, after
accepted owned C++ source/infrastructure retirement. Interoperability remains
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
