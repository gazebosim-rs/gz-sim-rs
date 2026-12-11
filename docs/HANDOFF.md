<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Next-major release handoff

Gazebo Rust 1.0.0 is accepted and published from Main
`13d674dde599afb8f93580b9e2168053c55e05bb`. Preserve that release and its original
qualification evidence. The owner authorized the next major release with parallel
implementation and continuous bounded delivery on 2026-12-09.

The selected Main base now also carries the local 1.1 delivery:

Version 1.1.0 builds on Main `735a059f96f59a6946b4a54dc26210b9c776ef68`.
It adds [rocking impacts and a free-standing walking robot](measurements/local-manipulation/walking-robot.md)
to the Linux x86-64 CPU package. Keep the independent ankle checks separate
from the measured balance, foot loads and reset checks on the powered robot.
See [support](SUPPORT.md) and the [delivery plan](DELIVERY_PLAN.md).

Its CPU-only recipe installs 22 commands; R8's separately named CPU/viewer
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
R8 and 1.1 package evidence do not replace them. The separately queued in-process
Python API remains outside this slice.

Root owns integration, shared contracts, dependency/CI changes and serial heavy
execution. Each author uses an isolated worktree from the selected integration base.
Keep the tracker concise: Now, Done, Next and one actual blocker. Keep accepted
history and quality measurements source-scoped; development is not acceptance.

Use wire-only interoperability and upstream Zenoh. Retired DART/MuJoCo/Ruby/C++
work stays retired. Preserve Fuel, frozen/pending worktrees, golden fixtures and
all real failed outcomes. Leave the persistent demo running; no automatic expiry
or owner-approved restart is introduced by this development authorization.
