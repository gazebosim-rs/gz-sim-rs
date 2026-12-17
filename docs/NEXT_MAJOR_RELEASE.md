# Current delivery: R15 integrated on Gazebo Rust 1.4.0

The owner authorized a new bounded closeout window on 2026-12-17, with reuse of
eligible passing checks, hosted CI, independent final audit and publication.
R15 commit `5b488b68d57e54d035fbd4cbe2f42f7beb225f82` passed its normal hook in
757.018 seconds and independent local DATA in 47.374 seconds on Main `32ac13ca`.
Those results remain preserved for that exact source; R15 is not accepted yet.

Main advanced to `3ec266af124ecd5b2a4d2ca39d0f8b3144d31e44`, including the
1.4.0 physics release and its CI assertion correction. This candidate preserves
that work and integrates the reviewed R15 world-hinge reaction sensor. Package
version changes require combined-source qualification; compiler caches may be
reused, but old test results do not qualify this new tree. Keep optimized test
package identities aligned with 1.4.0 and retain exact Source fingerprints.

The new window began at 2026-12-17T05:37:53.120574Z and ends after 2,699 seconds;
it must not renew silently. Complete the implementation/regression/documentation
batch and independent review before consolidated checks. Preserve strict gates,
all original failures, Fuel, pending/frozen trees, evidence and the live demo.
No new release tag or demo restart is selected.

Historical checkpoints follow; workspace WORK_LOG.md records current operations.

# Current delivery: R15 ideal world-hinge reaction sensor

R14 is accepted at Main `32ac13ca92269147c12e8c3bc238dbac20c7f63d`.
The owner selected R15 following the next-release discussion. Implement the
bounded measured force/torque contract in [R15_FORCE_TORQUE.md](R15_FORCE_TORQUE.md).
Finish the whole implementation, regression and documentation batch and independent
Source review before final checks. Reuse unchanged passing checks only where their
input closure permits; preserve strict coverage, normal hooks and hosted CI within
the under-45-minute total verification budget. The complete Source batch and independent Source review are clear.
The first qualification batch failed on two Scene regressions after 27m37s total,
including earlier compile corrections and evidence preservation. The unsupported
inertial-offset fixture and removable pose-ownership dependency are corrected
together and independently Source-reviewed. No normal, strict coverage, hosted
or acceptance pass is claimed; the corrected batch still requires qualification.
No continuation automation, new release tag, demo restart or protected-data cleanup.

Historical checkpoints below retain their original status; R14 pending text is
superseded by its accepted Main checkpoint and workspace WORK_LOG.md.

# Current selected increment: R14 installed RGBD and colored point clouds

The failed hosted run also exposed a stale24-case runtime roster. The correction
retains all24 cases and requires the new25th RGBD admission case, with missing,
failed, skipped and substituted-case controls. Hosted CI49558713485 ended failed;
all three coverage jobs exhausted their budgets on the standard runners.

R14 implementation, regression Source and documentation are complete with
independent Source review. The first final normal failed at exact staged tree
`9ea5155a7b9766162f09f430b50048aba552817e` after 1,364.38 seconds;
its actual Git exit was1 and owned cleanup completed. The independently reviewed
correction batch adds direct CLI mode conflicts, uses the authored standard
field-of-view constant and observes workers across all CLI threads. This corrected
candidate is unverified. The original failed worktree and all evidence remain
unchanged; no failing result is relabeled passing.

The separate 148 packaging/launcher tests passed in33.866seconds. Five fresh
release ELFs built in873.455seconds; provisional assembly took36.786seconds and
installed inventory verification0.877seconds. Those component results do not
establish phase acceptance. The longest completed headless pressure case took
934.78seconds; profile builds took334 and390seconds concurrently. Exact hosted
CI and all remaining acceptance gates still require actual current-source proof.

R14 is authorized for implementation through completion: expose the existing
synchronized64x64 RGBD and optional organized XYZ+RGB cloud through the explicit
camera CLI mode and a source-bound installed camera package. See
[R14_INSTALLED_RGBD.md](R14_INSTALLED_RGBD.md). The default CPU package and existing
camera modes remain unchanged. Dependencies are shipped R11–R13; candidate parent
is the independently Source-reviewed, unverified verification snapshot
`2d208c6c67946064a73ec968d1bf5fa37038eea6` over Main
`c999f33216051101fd2351418010115cecae60ad`.

R13 is closed by its explicit owner incomplete-test exception at that exact Main;
its remaining hosted/official gates are waived and unverified for R13 only.
Older R13-in-progress text below is historical. No R14 qualification, successful
sub30minute result, acceptance, Main promotion or new release is claimed.

Complete implementation, meaningful regression Source, documentation and
independent Source review, then run one consolidated final cycle. Preserve normal
hooks, strict coverage, exact hosted CI, independent audits and applicable
package/clean-install/application proof under one end-to-end deadline below
30minutes including setup and cleanup. Report actual duration and bottlenecks;
timeout or incomplete work is failure. No per-edit checks or demo restart.
Root owns operations and publication. Preserve Fuel and all original evidence.

## Historical checkpoints before R14 selection

## Current selected increment: R13 XYZ+RGB observed fixture failures; isolated Source corrections

R12 organized 64 by 64 XYZ-only cloud is accepted on Main
`114d4e1603e7dfe4d49600be4089c5f43246ee36` at
`2026-12-14T17:18:04.292967Z`. Its complete normal/strict gates, exact hosted
CI49288025424, independent local/official DATA and actual nonforced Main promotion
with exact readbacks passed. The independently reviewed Root-adopted acceptance
record is `596be8415dfe2dbc48d73aaff24ed1321ecce1bf6d567811dff67f875599714a`
(32,007 bytes). All three failed normals, failed diagnostic/setup/admission
history and unknown/unwaived warnings remain preserved. This adds no new 2.0
release, tag/assets, package/browser proof or inherited browser waiver.

Root adopted the independently reviewed R13 contract and released SOURCE
IMPLEMENTATION AND REGRESSIONS in
`/home/nkoenig/work/gazebo/rust/gz-sim-r13-regression-fixtures-20261214`,
based on accepted Main `114d4e1603e7dfe4d49600be4089c5f43246ee36`.
Dependencies are accepted R11/R12; budget at most five working days including
review and all mandatory gates. Read [the R13 candidate](R13_ORGANIZED_XYZRGB_CLOUD.md) before implementation.
Root adopted exact contract SHA
`670a48db47c8bc47d69736a63eb0109843adcb8ab01de21eebf868255553fead`
(15,236 bytes), retained as `contract-source/adopted-contract.md`. The whole
implementation/regression Source and documentation batch precedes required checks:

- One explicit programmatic organized64x64 XYZ+RGB canonical PointCloudPacked
  from the SAME existing paired capture. Preserve old RGBD/XYZ-only APIs,
  option struct literals/defaults and all 26 R12 controls. One format per family;
  no simultaneous cloud formats, extra GPU/readback/protocol/dependency.
- New XyzRgbCloudOptions and explicit separate/shared constructors, borrowed
  prepare/tick and advisory demand. Wrong mode or live format substitution must
  refuse before effects, including identical key/budget with the wrong format.
- Selected schema-valid fields x/y/z FLOAT32=6 at0/4/8 and r/g/b UINT8=1 at12/13/14,
  count1, unpadded stride15, row960, data61440. Decode arbitrary byte offsets,
  including the second point and row boundary; no ROS/PCL/native packing claim.
  Preserve exact R12 XYZ bits and actual same-cut RGB, including no-hit pixels;
  alpha is ignored, with no invented color or color-space conversion.
- Complete both16384-byte planes and maximum six-field encoded envelope must
  validate before selected puts. Keep demand freezing/withdrawal/late join,
  Info-only no-GPU cadence, one slot/cancel/Busy, committed reset/original IDs,
  absence without settings heap and shared peer ownership. Cloud Block100000us
  queue policy/default admission remains; it is not end-to-end delivery proof.

Implementation and meaningful regression Source are complete: 21 new authored
`#[test]` declarations comprise 6 CPU, 7 owner, 6 application and 2 real-worker
cases. All 26 R12 controls and older tests/fixtures/oracles remain retained.
Source counts are not executed passes or a coverage prediction.

The first R13 normal's ambiguous empty-remainder compile failure remains
frozen; its explicit `is_empty()` correction is retained. The second normal was
retired INTERRUPTED after three known renderer-primary fixture failures. Actual
Git exit is unknown; the normal records CommandInterrupted(signal15), and the
parent records controller1/reaped with invocation_returned=false and signal15.
No complete stage, full RAW set, profile counts or whole-case inventory is claimed.
The two real cases observed blue at20ms/seq0 point1891 where the authored slab
oracle expected background. Exact cause remains unproven; source-only geometry
finds this pixel only0.000299 pixel from the old blue silhouette.

This new isolated candidate changes TEST FIXTURES ONLY. Root's app fixture now
explicitly unpauses before valid ticks and expects Some(NoDemand) without
consuming a period/repeating a step; its negative before-effect checks remain.
The real fixture keeps two oblique boxes/colors but selects authored geometry
with more than a quarter-pixel clearance from BOTH sides of every projected
silhouette at BOTH4m/6m cuts, and enforces that clearance independently. All4,096
strict geometry/color/INF/stride checks,1e-4 bounds, lifecycle/deadlines and all21
R13/26originalR12 declarations remain. No pixels are skipped or tolerances relaxed;
no production or normative contract change or proven original-cause claim is made.
Both fixture corrections are independently Source CLEAR. A reviewed one-shot
exact-supervisor retirement preserved all existing exports/RAW/targets in place;
its tool0 is not a normal pass. Root's post-retirement closure observed no target/old-prefix users, races or
heavy jobs under the four retained observation limits, and both Cargo locks were
released; all 14 baseline listeners remained. Final Source/tree-pin review and
fresh launch admission still precede qualification.
This candidate remains unchecked,
without a future tree, normal/parent result, commit or acceptance.

 Root owns operations/publication. Preserve incoming physics work and all
accepted history, Fuel, targets, originals, frozen/pending trees and the persistent
manual demo. No cleanup or demo stop/restart.

## Historical source checkpoint before R13 contract preparation

## Current selected increment: R12 organized XYZ cloud cloud backpressure policy; combined Main Source review

R11 is complete and accepted on Main
`1ddf459e10453b081086a8c6e3225aa4fae8641b` at
`2026-12-14T03:09:32.020117Z`. Its normal/strict coverage, all 36 controls,
exact hosted CI, independent local/official DATA and normal nonforced promotion
with exact readbacks passed. The accepted scope is programmatic co-located
64 by 64 RGB plus metric depth from one completed software-Vulkan render, with
retained calibration, demand and lifecycle guards. The three failed courses and
unknown/unwaived warnings remain preserved. This does not publish a new version,
package or browser capability or close the broader next-major roadmap.

R12 implementation and meaningful regression Source are complete in the isolated tree
`/home/nkoenig/work/gazebo/rust/gz-sim-r12-cloud-backpressure-main-20261214`,
integrated on selected Main `55a092b71a3018dfd1d2feb5492259a8c8e743a6`.
Selected scope: one explicit programmatic opt-in producing one organized
64 by 64 XYZ-only canonical `PointCloudPacked` from accepted R11 metric depth
and calibration at the same acquisition cut. Dependencies are accepted R11 and
R7. Budget: at most five working days including independent Source review,
meaningful regressions and all mandatory gates.

Root adopted the original independently Source-cleared contract and this bounded
cloud publication-policy revision in the [R12 normative contract](R12_ORGANIZED_XYZ_CLOUD.md) and released implementation. Its adopted interface and scope include:

- Export `XyzCloudOptions { topic: String, max_message_bytes: NonZeroUsize }`;
  explicit `new_synchronized_rgbd_pair_with_xyz_cloud` and
  `new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session` constructors;
  borrowed `prepare_io_with_xyz_cloud`/`tick_with_xyz_cloud`, existing synchronized
  capture/pump and advisory cloud demand. Advisory demand returns None outside
  cloud mode or without a prepared live cloud runtime, preserving existing
  shutdown/unprepared/invalid-binding errors before query and performing no IO.
  Legacy options stay unchanged; absent families retain no cloud settings
  allocation or live resources.
- CPU-derived XYZ uses the same validated R11 paired reply. Protocol v9 and
  worker/GPU production stay unchanged. Default R11 still needs both images;
  cloud mode captures for both images OR cloud demand. Freeze selected outputs
  at admission; withdrawal of selected demand cancels/retires the whole pending
  cohort. Late joins cannot reuse its old cut. Info-only cadence has no GPU.
- Preserve the loaded Gazebo sensor-local frame: +X forward, +Y left, +Z up.
  Use `[d, -(c+.5-cx)*d/fx, -(r+.5-cy)*d/fy]`, not an implicit ROS optical transform.
  XYZ uses canonical `FLOAT32=6`, offsets 0/4/8, count 1, little-endian,
  point/row steps 12/768 and exactly 49,152 data bytes for all 4,096 slots.
  No-hit depth gives three positive infinities and nondense output; finite
  arithmetic/narrowing overflow is refused, never relabeled as no-hit.
- Initial admission preflights all five family keys and full encoded budgets
  before initial world/camera IO. Reset preserves the existing Server's committed
  reset/error behavior without rollback, then validates restored five-key/envelope
  admission before new camera IO or a following tick. Both received planes and
  every selected packet validate
  before the first image/cloud put. Keep sequence/cadence/fault/lifecycle bounds;
  separate Zenoh puts are not atomic, and no global transport registry is added.

All three failed normal courses remain frozen. The first two failed the private
field and nested-if compile/lint boundaries; the third failed one renderer
shared-peer XYZ receipt assertion. One separately retained diagnostic build
succeeded, but its shared case exited 101: cloud stamp 30 ms/sequence 1 was missing,
while the 20 ms/sequence 0 cloud's all-point checks passed. This narrows that
DIAGNOSTIC observation only; the original timeout's phase and exact transport
cause remain unknown. The earlier build-setup failure, admission refusal,
listener-closure evidence and unknown/unwaived LLVM warnings remain preserved.

Root adopted a bounded publication-policy revision: ONLY the opt-in XYZ cloud
publisher uses unmodified upstream Zenoh `CongestionControl::Block`; all four
image/info publishers and default R11 retain `Drop`. A dedicated cloud camera
peer clones the caller config and selects a 100,000-microsecond block queue wait,
accepting the upstream default 5,000,000 or exact 100,000 inputs. A defensive
null-readback branch remains, but upstream typed Config rejects explicit null; no
successfully constructed null config is claimed. Other values, including
negative/zero/custom waits, are refused before initial IO
and before a reset can commit. Shared mode uses existing WorldIo's 100,000 value
and ignores the unused camera config. Caller config, Drop wait, TCP lease,
fragmentation, batching and queue capacities remain unchanged. No cloud settings
heap survives an absent family. The 100 ms value bounds an upstream QUEUE wait,
not end-to-end put latency or delivery; a congested shared link may close
asynchronously. Local put success is not an acknowledgement or receipt guarantee.

The policy revision is adopted, with implementation/regression Source complete
and whole independent review pending. The original 22 declarations remain and
four configuration controls bring the Source map to 26 (7 CPU, 8 owner, 9 app,
2 real-worker). This is not an executed count or coverage prediction. The real
course forces upstream unicast QoS off (one pipeline), retains batch 65,535 and
data queue size 2, and asserts actual combined encoded packets exceed one batch;
all 4,096-point oracles and original 5/20/180-second bounds remain.
Final verification must use this integrated Main candidate after whole-batch
review. No new normal result, commit, strict/hosted/DATA pass or acceptance exists.

Preserve R11/M71/scalar defaults and all original numerical, deadline, resource,
fault and custody guards. No RGB packing, larger cloud, stereo, ROS 2, new render
pass, CLI/distribution/browser expansion, dependency or transport/capture
framework is selected. The contract is adopted; complete the whole implementation/regression/docs Source batch
and independent review before one consolidated normal/strict, exact hosted and
local/official DATA cycle. Root owns operations and publication. Preserve all
208 accepted records, the incoming physics work, Fuel, targets, originals,
frozen/pending trees and the persistent demo; no cleanup or demo stop/restart.

## Historical source checkpoint before R12 contract preparation

## Current selected increment: R11 synchronized RGBD

R11 now integrates on Main `4f9ecae4bb6eb5f1cf939ffaacb75055cb251eea`,
including its unchanged soft-touchdown work. R10 remains accepted at
`c5ad39b34bf2dc64acf945a114071724c361f53f`; that was R11's original selection base.
Root adopted the independently Source-cleared contract and released implementation.
The third normal retired failed at strict coverage, with no failed test rows
in the twelve retained runtime channels. Its 32 controls and actual GPU/wire
oracles passed only as components; the full normal did not pass. Meaningful
camera and worker boundary regression Source is complete and independently
reviewed: 36 declarations retain all original assertions and strict gates, with
R11 production unchanged. Final documentation review precedes Root's next
consolidated required cycle. All three failed roots remain frozen; no successor result or
qualification is claimed. R11 remains unaccepted. Follow the [R11 contract](R11_SYNCHRONIZED_RGBD.md) for
implementation. It selects programmatic-only co-located 64 by 64 RGB + metric
depth from one completed GPU render, one worker/schedule/capture cohort, strict
both-image demand and truthful zero-skew, coincident K/P/frame calibration.
Preserve M71 independent pairs, scalar 320 by 240 and all one-slot/lifecycle guards.
Dependencies are accepted R7 and R10/current Main. No CLI, distribution, browser,
point-cloud, stereo, ROS 2 or larger-pair expansion. Existing exact-source gates
and applicable real software-Vulkan camera proofs remain mandatory; no inherited
browser waiver or passing result. Root owns integration and operations.

## Historical source checkpoint before R11 selection

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Next major release: practical robot applications

## Current bounded increment: R10

The R2–R9 wave is accepted on Main `a2f7c60732b9979513cd710400431530368bb91f`
with all nonbrowser required gates passed and the owner's phase-specific
browser/control/shutdown proof exception recorded as waived and unverified.
The four failed/incomplete browser attempts remain evidence. This does not close
the 2.0 application milestone or publish a new version/distribution.

The owner directed [R10 compound contact attribution](R10_COMPOUND_CONTACTS.md)
through completion: bounded Rapier f64 primitive child geometry and canonical
Contacts, independent sensor demand and immutable collision identities. Native,
scene and wire authors work in parallel; integrate and independently review the
whole implementation/regression/docs batch before the final required checks.
The current integration base is Main `9b0c0878b14b0c427efb580da921fc5935dd943d`, including
its Touchdown changes. The complete R10 implementation must be reviewed and
qualified on this combined Source. Checked commit `115f5558` on `574f78e2` retains
its own normal/local DATA/exact hosted CI passes without qualification transfer.
R10 remains unqualified until this combined Source's actual gates pass. Historical first/second
wave selection and qualification requirements below describe their recorded
Source; they do not reopen the accepted R2–R9 phase or extend its exception.


Gazebo Rust 1.0.0 is accepted at `13d674dde599afb8f93580b9e2168053c55e05bb`.
Its source, tag, assets and support boundary remain frozen. The next major release
will connect admitted physics, robot models, perception and external control into
repeatable applications. This roadmap selects development, not release acceptance
or complete Gazebo compatibility.

The [2.0 milestone](https://github.com/gazebosim-rs/gz-sim-rs/milestone/2)
tracks application outcomes; its unchecked criteria are not completed by phase
selection or source preparation.

## First parallel wave

| Phase | Bounded result | Ownership |
| --- | --- | --- |
| R2 | Loaded contact-sensor geometry on the admitted Rapier primitive path | Rapier snapshot, scene sensor and server publication |
| R3 | Explicit URDF loading through the locked importer and existing scene admission | Robot input conversion, loader and fixtures |
| R4 | Verified bounded multi-step control over the existing operator protocol | CLI and automation regressions |
| R5 | Installed launcher reports the actual simulator shutdown outcome | Preview runtime and lifecycle regressions |

Each depends on accepted R1 and has a maximum five-working-day budget including
review and mandatory checks. Authors work in isolated trees. One integrator owns
shared scene/CLI interfaces, global documentation, dependencies and publication.
R2 and R3 may touch narrow scene-loader hooks; resolve those deltas before checks.
Integration adopted the later Main `c929f5bb01693e3d0b28819279905a1415788517`
corner-grip work before verification. The new wave receives no inherited pass
from that source movement.
Before the final combined cycle, integration also adopted Main
`c46088667dd0e374440bffa9d7bb5dd2eb324f67`, which adds the explicit anchored-ankle
continuation. Its source and retained measurements remain intact; the complete
candidate requires its own gates and receives no inherited passing result.
The successor now selects Main
`57e9bc15bf4ce3a4754b1d61e4ede2107672530c`, including the `735a059` return-impact
increment and the 1.1 workspace release identity, optional repeated-impact/foot
refinement APIs, walking/rocking examples and their retained measurements/assets.
Preserve those additions together with R2–R9. The CPU-only 1.1 recipe has 22
tools; the separately selected R8 CPU/viewer profile keeps its closed twenty-tool
catalogue. The combined candidate needs its own exact-source qualification;
neither prior failed cycles nor Main's version or historical evidence transfers
an application or coverage pass.
Do not upgrade dependencies, introduce a transport facade or broaden physics
admission merely to make an input parse. Each phase guide states exact limits.

Complete implementation, meaningful positive/negative/lifecycle regressions and
guides, then independently review the whole integrated source. Batch findings
before one consolidated staged hook, strict coverage and exact hosted CI cycle.
Reuse unchanged evidence only where existing gates permit. Product/package proof,
retained/official audits and qualified Main promotion precede acceptance. Retain
actual failures and unknowns; do not call implementation a delivered capability.

## Second parallel wave

| Phase | Bounded result | Dependency |
| --- | --- | --- |
| R6 | One to 32 links in continuous-joint URDF trees, followed by normal simulator admission | Qualify and publish the parser before changing its simulator pin |
| R7 | Scalar 320 by 240 RGB and metric depth; all camera pairs remain 64 by 64 | Existing camera worker, calibration and lifecycle contracts |
| R8 | One installation containing the twenty CPU tools and pinned browser viewer | R4 control and R5 truthful shutdown |

These three implementation batches and their combined integration have cleared
independent source review. The parser is qualified and published at `9d9c8bb`;
the simulator candidate pins that exact revision. Simulator checks and application
proofs remain pending.
These core source waves and the selected independent R9 client will share one
consolidated R2–R9 qualification cycle on the selected Main base after the active
Core run retires and all available failures are batched and independently
reviewed. No intermediate Core acceptance or first-wave publication is required.
All exact-source hooks, strict coverage, hosted checks and independent audits
remain required. Earlier failed runs stay failed; their evidence supplies no
qualification for this combined candidate. R8 still requires actual package,
clean installation and installed application/control/lifecycle proof afterward.
The parser's complete intervening delta requires consumer review; parsing a new
field does not authorize silently ignoring it during physics construction or
template spawning. In particular, explicit restitution metadata must be refused
until its runtime behavior is selected and qualified.

Shared integration preserves the first wave's explicit URDF entry point and
truthful child exit outcome. R8 passes the chosen loopback HTTP port through the
existing server-origin policy; it does not disable origin validation. R7 still
uses the separately qualified camera distribution and adds no worker to the CPU
installation. See the [camera guide](R7_SCALAR_CAMERA.md) and
[installation guide](R8_CPU_VIEWER_INSTALL.md) for exact boundaries. The
[URDF consumer guide](R6_CONSUMER_TREES.md) separates parser conversion support
from the simulator's existing backend and joint-metadata limits.

## Independent Python wire client (R9)

R9 depends only on accepted R1 and has the same maximum five-working-day budget.
It selects one thin external Python example using unmodified upstream Zenoh and
canonical generated protobufs: explicit endpoint/partition, finite Twist and
zero braking, paired root/world Clock, physical M8 Pose_V hierarchy, pause/reset
and three sequential paused one-step queries with independently observed cuts.
Boolean admission is not completion; lost mutations are not retried. See the
[R9 guide](R9_PYTHON_WIRE_CLIENT.md) for exact dependency, physical, resource and
negative-test limits. This is separate from the queued in-process Python SDK,
ROS 2 and broader external-client scope.

The mandatory normal gate uses its actual retained source-bound native-free
server executable without rebuilding it; new runtime counters stay outside that
closed prerequisite proof. A separate fresh-client application run against
immutable accepted `13d674dde599afb8f93580b9e2168053c55e05bb` is required before
claiming minimum 1.0 support. Existing 1.0 acceptance qualifies the unchanged
server prerequisite, not this client or the current simulator candidate.

R8, its package and browser are not R9 prerequisites. The client uses no HTTP
or browser and never starts/stops a server. Its standard venv, original wheels,
generated bindings, runtime/archive evidence and actual owned-process proof are
separate from R8's twenty-ELF-plus-launcher CPU/viewer distribution. A fresh venv
is not a portable environment or a clean-OS installation. R8 still requires its
own exact-source package DATA, clean Ubuntu and installed controls/browser
proofs; no camera worker is added to that CPU package.

Complete R9 source, regression code, documentation and whole independent review
before integration and the consolidated cycle. Actual current-server client
runtime proof, separate 1.0 support proof, strict coverage, staged hooks, exact
hosted CI and local/official retained DATA remain required before acceptance.
Source review, selection and earlier failed or passing evidence are not a new
passing result. Preserve all failed originals and unknown outcomes.

## Following increments

After this wave, continue with bounded scopes for compound contact attribution
and force/torque sensing; synchronized RGBD/calibration/point clouds; broader
external wire-client applications and a separately qualified ROS 2 adapter.
Select their concrete interfaces and acceptance criteria before editing.
A stock Gazebo bridge is not assumed compatible with the Zenoh wire contract.

The major-release application targets are a mobile robot using navigation,
lidar/odometry/clock/frames and repeated reset, and an articulated arm performing
perception-guided pick-and-place with contact feedback. These are proposed
acceptance targets, not current passing demonstrations. Publish accuracy and
throughput bounds for the actual reference hardware and configurations.

Keep Rapier f64, TPE, local multifidelity/XPBD and retained optional GPU checks.
DART, MuJoCo, Ruby and owned C++ client/SDK infrastructure remain retired. Use
unmodified upstream Zenoh and canonical protobufs. Preserve Fuel, pending/frozen
trees and the persistent manual demo; no stop/restart is authorized by this wave.
