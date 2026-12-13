<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R10 handoff: bounded compound contact attribution

R10 integrates on Main `9b0c0878b14b0c427efb580da921fc5935dd943d`, preserving
its Touchdown, sensed-terrain and restored-sensor regressions, under the owner's
2026-12-12 direction to run this milestone to completion. The unchanged R10
production/regression implementation is complete. Checked commit `115f5558` and
its normal/local DATA/exact hosted CI evidence remain frozen on base `574f78e2`;
they do not qualify this combined Source. Whole independent review precedes one
consolidated normal/strict, exact hosted CI and independent DATA cycle. Read [the contract](R10_COMPOUND_CONTACTS.md)
and [delivery plan](DELIVERY_PLAN.md). Native geometry attribution, scene
admission/sampling and server wire regressions are disjoint author tracks; Root
integrates and owns shared documentation, review and serial final operations.

Do not confuse body identity with collision child identity or use a clustered
solver manifold to invent its child. Preserve bounded geometry, original
primitive behavior, actual native child transforms and canonical wire metadata.
Finish the code/regression/docs batch and independent Source review before tests
or lint. Keep strict coverage, exact hosted CI and independent retained audits.
Record actual results in retained evidence and the maintained public tracker.

R2–R9 closeout is accepted with the explicit owner exception; browser proof stays
waived/unverified and its four failures remain. No further closed-phase browser
retry is selected. R10 changes no viewer/distribution and requires its own native
and wire proof. Preserve Fuel, frozen/pending trees, compiler targets and the live
demo; this work never authorizes ending/restarting that persistent session.

## Historical source handoff before R10

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Next-major release handoff

Gazebo Rust 1.0.0 is accepted and published from Main
`13d674dde599afb8f93580b9e2168053c55e05bb`. Preserve that release and its original
qualification evidence. The owner authorized the next major release with parallel
implementation and continuous bounded delivery on 2026-12-09.

## Incoming local physics delivery — Gazebo Rust 1.2

Version 1.2.0 builds on Main `57e9bc15bf4ce3a4754b1d61e4ede2107672530c`.
The Linux x86-64 CPU package adds [six terrain walks](measurements/local-manipulation/terrain-walk.md).
Run `./bin/terrain_walk courses --benchmark` and compare the six result files,
then open a native recording in gz-web-rs. Retain the [level walk and
rocking ankle](measurements/local-manipulation/walking-robot.md) as separate
regressions. The analytical slide and grip checks isolate the contact law.
The powered robot has measured outcomes on the specified courses.
See [support](SUPPORT.md) and the [delivery plan](DELIVERY_PLAN.md).

Its CPU-only recipe installs 23 commands; R8's separately named CPU/viewer
profile retains twenty. Keep both catalogues explicit and qualify the actual
combined Source before attributing any new package or application result.

First wave: R2 contact-sensor geometry, R3 explicit URDF loading, R4 verified
multi-step control and R5 truthful installed shutdown. The second wave integrates
R6 continuous-joint URDF trees, R7 scalar 320x240 RGB/depth and R8 the unified
twenty-tool CPU/viewer installation. Its qualified parser producer is
`9d9c8bb1efedc13d0676bf3a078be3374218d1d5`; consumer and package checks remain
separate. The completed waves now qualify together on their selected Main base
after combined source review; intermediate publication is not a prerequisite. Read
[NEXT_MAJOR_RELEASE.md](NEXT_MAJOR_RELEASE.md) and each phase guide for ownership,
dependencies, exclusions and acceptance. Source is unqualified until the complete
implementation/regressions/docs batch and independent review precede one integrated
staged hook/strict coverage/hosted CI cycle and required independent audits.
Do not run checks after each edit or repeat unchanged successful workloads.

R9 adds the independent Python wire client. Its source-bound current-server
course and separate fresh-client proof against immutable 1.0 remain mandatory;
R8 and incoming 1.x package evidence do not replace them. The separately queued
in-process Python API remains outside this slice.

Root owns integration, shared contracts, dependency/CI changes and serial heavy
execution. Each author uses an isolated worktree from the selected integration base.
Keep the tracker concise: Now, Done, Next and one actual blocker. Keep accepted
history and quality measurements source-scoped; development is not acceptance.

Use wire-only interoperability and upstream Zenoh. Retired DART/MuJoCo/Ruby/C++
work stays retired. Preserve Fuel, frozen/pending worktrees, golden fixtures and
all real failed outcomes. Leave the persistent demo running; no automatic expiry
or owner-approved restart is introduced by this development authorization.

Preserve Rapier f64, TPE, local CPU multi-fidelity/XPBD and optional GPU/renderer
checks. The incoming 1.2 terrain and walking Source does not establish acceptance
of this combined candidate. Retain the original level walk and rocking-ankle
regressions alongside the new terrain courses; qualify each actual package and
application profile through its own complete evidence.

The original development handoff remains in
[Git history at the selected base](https://github.com/gazebosim-rs/gz-sim-rs/blob/8d29774eeaa89d8f923e184de52f758cb78c06bd/docs/HANDOFF.md).
Those former current checkpoints do not select new work or revive retired C++
jobs. The decision register and current owner guidance govern remaining work;
unsupported retained features are not silently cancelled.
