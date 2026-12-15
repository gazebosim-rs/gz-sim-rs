<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R14: installed synchronized RGBD and colored point clouds

The owner authorized implementation through completion on 2026-12-15. This is
one bounded increment toward the existing 2.0 robot-application milestone, with
at most five working days including independent review and required verification.
Implementation and regression Source are complete, but eleven consolidated
attempts remain failed or incomplete. The latest local native profiles completed
with faster compilation and all four pressure cases passing. The normal hook and
hosted ordinary job failed two incomplete test fixtures; hosted coverage still
exhausted its budgets. The browser displayed world/control acknowledgements and
the owned launcher exited0, but the interrupted outer caller leaves application
qualification incomplete. The next correction completes those fixtures and limits
compiler-only CI cache archives to the guardian-bound compatible namespace. Other namespaces
remain on disk. The mixed optimization policy and every gate are preserved.
Whole-window effectiveness remains UNPROVEN.
See DELIVERY_PLAN.md for exact measurements and retained failures.

Current integration: Main advanced to `eb756a08e759ea049397f28b0507f05151903734`
with the qualified humanoid return-impact change. A conflict-free unqualified
merge parent `6fb2456d12833405a99d1db0255c77032b030d00` includes both exact Main and the
prior R14 draft. The reviewed cache/fixture correction is adopted unchanged.
Integration Source review is clear; final verification remains pending. This record
does not upgrade the eleven prior failed attempts.

## Basis and explicit activation

R13 is shipped on Main `c999f33216051101fd2351418010115cecae60ad` under its
explicit owner exception. Its incomplete hosted/official gates remain waived and
unverified for R13 only; original failures remain failures. The separately
Source-reviewed verification snapshot
`2d208c6c67946064a73ec968d1bf5fa37038eea6` is an unverified ancestor contained
in this R14 candidate, not its immediate parent. The current candidate is based
on unqualified `ac7e8caf30d1a7a602c8a939294d67cb52689eed`. R14 includes the
verification changes in its final measurement;
no previous passing result transfers to the combined candidate.

Expose existing R11 synchronized RGBD and R13 XYZ+RGB through the optional
`rgb-camera` CLI feature. `--camera-rgbd-pair` requires `--camera-worker` and
conflicts with the existing independent `--camera-mixed-pair` mode.
`--camera-xyzrgb-topic KEY` additionally requires synchronized mode. With no
cloud option, keep ordinary synchronized RGBD demand and image behavior. With
it, use the existing XYZ+RGB constructor and borrowed tick/preparation methods,
then capture/pump the one synchronized cohort. Never use independent `capture_all`
for a synchronized cohort, repeat a committed physics tick, or convert Busy into
an unbounded retry. Keep the existing explicit worker-path validation.

Admission remains exactly one RGB camera and one depth camera, both 64 by 64,
co-located on the same parent link, equal rate/clip/calibration/visibility and
common nonempty frame. Preserve all R11–R13 guards and complete pre-IO rejection
of invalid bindings/topics/budgets. A new CLI mode does not broaden loaded scene
or sensor admission. Default headless and existing scalar/independent-pair modes
retain their behavior and allocate no synchronized/cloud settings.

## Installed workflow

Extend the maintained source-bound packager and launcher with explicit
`guide_generation: R14`. Its exact five ELF roles are the camera-enabled
simulator, rendering worker, drive helper, joint helper and `gz-sim-control`;
retain build graph, Source, hash, notice and installed inventory validation.
The default CPU/viewer package remains unchanged. Reuse the existing maintained
system software-Vulkan runtime and owned-process cleanup guards.

`gz-preview run --rgbd-output` selects the bundled `r14_rgbd.sdf` example and
passes the manifest-verified worker and synchronized mode to the server.
`--xyzrgb-topic KEY` is explicit and requires RGBD output. Keep scalar
`--camera-output` and lifecycle editing conflicts truthful; this increment does
not admit camera-owned scene mutation. The installed control helper supplies
external pause/reset/step operations through the existing viewer WebSocket
contract. Shutdown uses the existing owned launcher signal/retirement path; no
new remote shutdown API is selected. Perception uses canonical Zenoh topics. Launch
must work from an extracted prefix outside the Source tree. The example provides
observable nonempty RGB, metric depth, coincident calibration and an optional
organized XYZ+RGB cloud. Cloud demand alone uses the same paired acquisition.

Published bytes retain canonical `gz.msgs.Image`, `CameraInfo` and
`PointCloudPacked` metadata and acquisition headers. XYZ+RGB remains unpadded
stride15, x/y/z FLOAT32 at0/4/8 and r/g/b UINT8 at12/13/14, all4,096 slots, loaded
Gazebo sensor-local coordinates and original no-hit semantics. No ROS/PCL packed
RGB or optical-frame conversion is implied. Separate Zenoh puts remain separate
submissions without atomic delivery or receipt guarantees.

## Regression and final verification

Finish implementation, meaningful regression Source, documentation and whole
independent Source review before running tests/lint/build/qualification. Cover
CLI dependencies/conflicts and feature rejection, synchronized and optional-cloud
runtime dispatch, old-mode preservation, exact package roles and corruption
refusal, installed argument/environment wiring, and actual external acquisition,
pause/reset/repeated acquisition and truthful owned shutdown. Retain existing
real-worker image/depth/cloud numeric and lifecycle controls. Browser evidence,
where applicable to the installed world viewer, qualifies that existing world
view/control surface; no browser image/cloud visualization is claimed.

Run one consolidated required final cycle using the maintained normal staged
hook, strict production line and region coverage, exact hosted CI, independent
local/official audits and source-bound package/clean-install/application proof.
One end-to-end deadline below30minutes includes setup, builds, tests, queues,
evidence and owned cleanup; nested steps cannot renew it. Report measured total,
phase timings and the largest compile/runtime/coverage/package bottlenecks.
Timeout, incomplete checks, unknown shutdown or failed evidence remain failure;
there is no unconditional successful-runtime guarantee. Batch all observed real
failures and corrections before affected reruns. Do not weaken coverage, hooks,
retained tests or resource/fault guards to meet the budget.

No new rendering/capture pass, worker protocol, transport framework, sensor kind,
resolution, ROS2 adapter, GPU hardware guarantee, physics scope or public release
tag is selected. Preserve unmodified upstream Rust Zenoh, schema-only Messages,
Fuel, frozen/pending trees, original evidence and the owner's persistent demo.
Qualification runs remain finite; the persistent demo is not stopped/restarted.
## Current qualification status

Two consolidated attempts remain failed. The second normal hook took22m11s and
its exact hosted workflow28m02s. The pressure matrix was the largest test-runtime
cost (longest case15m01s); instrumented builds took5m28s and6m08s. Compiler-product
reuse reduced the five-role release-build batch from14m33s to4m40s including copy.
See DELIVERY_PLAN.md for the actual failures, corrections and storage blocker.
No successful complete verification below30minutes or R14 acceptance is claimed.
