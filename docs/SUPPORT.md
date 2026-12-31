<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Current delivery: Halyard support baseline / v2.7.0

The owner authorized [Halyard milestone 2](https://halyard-ai.com/natekoenig/GazeboRS/milestones/2)
through completion and shipment on 2026-12-30. Read the [current source matrix](PORT_BASELINE.md)
and [release contract](PORT_BASELINE_RELEASE.md). This bounded batch updates documentation,
traceability and release identity; it does not select later product feature work.
Halyard is the current planning destination. All earlier current/in-progress
headings below are historical checkpoints and cannot select obsolete work.
Preserve existing implementation, normal hooks, strict coverage, exact hosted
checks and independent audits. Reuse valid evidence and compatible caches only
where maintained procedures allow it. No historical browser waiver transfers.
Preserve Fuel, the live demo, pending worktrees and original verification evidence.

## Historical record and continuing architecture constraints

# R15 current bounded task and support boundary

R14 is accepted on Main `32ac13ca92269147c12e8c3bc238dbac20c7f63d`.
R15 passed local normal and independent DATA at commit `5b488b68` on Main
`32ac13ca`. Integration onto Main `3ec266af` (Gazebo Rust 1.4.0) is pending
combined-source qualification, hosted CI and final audit; R15 is not accepted.
See [R15_FORCE_TORQUE.md](R15_FORCE_TORQUE.md) for the ideal world-mounted hinge
reaction sensor, complete-step force/torque semantics, refusals and final gates.
It adds no general manipulation, contact-wrench, noise or ROS 2 claim.

Owned changes: optional solver reaction recording in the maintained Rapier fork
and adapter; Scene typed joint sensor, schedule and reset/removal ownership;
Server canonical Wrench and existing WorldIo weak leases. Regression sources are
`gz-physics-rapier` joint-reaction tests, `gz-sim-scene` force-torque tests and
fixture, and `gz-sim-server` force-torque wire/IO tests. Independent review
precedes consolidated required checks; passed unchanged checks may be reused.
The installed R14 distribution and its acceptance evidence remain unchanged.

Earlier checkpoints below retain their historical status.

## Current support boundary: accepted R12; R13 contract preparation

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

## Current source boundary: accepted R11; R12 cloud backpressure policy pending verification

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

The retained versioned release matrix below is historical; this current source
checkpoint does not add an XYZ cloud or renderer worker to any binary package.

## Historical source checkpoint before R12 contract preparation

## Current selected source work: R11 synchronized RGBD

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
R10 is accepted on Main c5ad39b3; its geometry-only scope and the published
binary/package boundaries remain distinct. The versioned support matrix below
retains its historical text; R11 supplies no new supported runtime yet.

## Historical source checkpoint before R11 selection

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust 1.2 support

## Current source development: R10

The accepted R2–R9 source at Main `a2f7c607` adds bounded ContactSensor geometry,
explicit URDF loading/trees, exact-step control, the independent Python wire
client, scalar 320x240 cameras and a separate CPU/viewer installation profile.
Its owner-waived browser/control/shutdown proof remains unverified. These source
increments do not relabel the published 1.2 binary assets described below.

[R10](R10_COMPOUND_CONTACTS.md) is in development: up to two primitive collisions
per Rapier link and two contact sensors with truthful child geometry/identity.
R10 is not yet qualified or accepted. Its own strict Source/review/runtime/wire
and coverage/hosted/audit gates remain required; there is no force/torque claim.


Version 1.2 adds [walking on finite supports](measurements/local-manipulation/terrain-walk.md) to [level walking and repeated foot impacts](measurements/local-manipulation/walking-robot.md). A supported configuration
must satisfy its backend, feature, topology, geometry, rate and resource limits.
Parsing an SDF element alone does not establish simulation or wire support.
The matrix describes source capabilities; the package section identifies what
is selected for the 1.2 binary distribution. Release acceptance requires the
recorded checks and publication evidence for the exact released source.

| Area | Admitted behavior | Boundary and guide |
| --- | --- | --- |
| Local CPU physics | f64 rigid-body simulation, local multi-fidelity scheduling, articulated robot controls and contact observations; bounded XPBD deformable examples | Fixed, revolute, prismatic, ball, universal and screw joints belong to the admitted local robot configurations. They are not a common guarantee for every backend. [Run local robots](LOCAL_CPU_MVP.md), [robot examples](LOCAL_RIGID_ROBOT.md), [measurements](PHYSICS_RELEASE_ROADMAP.md) |
| Articulated foot contact | Configured local steps resolve multiple returns of an isolated passive ankle or refine the coupled robot during approach to a fixed horizontal plane. | The analytical comparison covers a box foot with a single hinge, zero bounce and sticking transfers. The full humanoid uses the native coupled solver and is qualified for the supplied walks. |
| Terrain and recovery | The local coupled solver refines approaching box feet against registered fixed boxes. The Bevy walking controller accepts 3,000–7,000 ms steps and a level starting deck. | Six measured courses include a 2.54° ridge, millimeter steps, friction changes, a timed push and one platform drop. No guarantee for arbitrary stairs, materials, speeds, disturbances or quadrupeds. |
| Rapier | Full-f64 solver with supported loaded shapes, joints and inputs | Scene admission remains selective. Local multi-fidelity articulation coverage does not expand Rapier topology support. [Initial scene contract](SCENE.md), [joint contract](JOINTS.md), [inputs](PHYSICS_INPUTS.md) |
| TPE | Selected model kinematics and overlap observations | Top-level unjointed model subset; no gravity acceleration or collision response. [TPE loaded worlds](TPE_SCENE.md) |
| SDF and resources | Validated world construction, semantic frames, local resources and cache-only Fuel includes; admitted primitive and local mesh paths | Unsupported configurations fail explicitly. No general SDF/plugin compatibility or online asset-download promise. [Local assets](LOCAL_ASSETS.md), [robot inputs](LOCAL_RIGID_ROBOT.md) |
| Simulation and systems | Integer simulation time, pause/step/reset, model removal; configured force and joint controllers, differential drive, joint-state, pose and odometry publication | Only loaded supported system records activate built-in systems. No dynamic Gazebo plugin loader. [Headless server](HEADLESS.md), [controller IO](M9_JOINT_CONTROLLER_IO.md), [odometry](M34_ODOMETRY_PUBLISHER.md) |
| Sensors | Bounded loaded IMU, altimeter, air-pressure, magnetometer, air-speed, CPU-lidar and logical-camera families, with their configured noise/rate/demand and lifecycle rules | Family-specific configurations and counts apply. Bounded loaded Rapier ContactSensor publication is implemented, including supported compound child identity and position/normal/depth. Contact force/torque and general backend parity are not claimed; see [the current matrix](PORT_BASELINE.md). [IMU](M4_IMU.md), [lidar](M7_CPU_LIDAR.md), [logical camera](M53_MULTIPLE_LOGICAL_CAMERAS.md), [sensor scheduling](SENSOR_SCHEDULING.md) |
| RGB, metric depth and RGBD | Feature-gated `rgb-camera` source profile and separate renderer worker; finite calibrated cameras, up to 16 in a world, among them [`rgbd_camera`](AUTOMATIC_CAMERA.md#rgbd-cameras) without its cloud, and a synchronized pair, of [any size](CAMERA_CALIBRATION.md#image-sizes) up to 4,000,000 pixels | Independent mixed-pair demand/rates do not promise synchronized exposures or RGBD registration. Signed projection offsets are CameraInfo metadata, not physical stereo. Existing calibration, geometry, count, clipping and visibility limits remain. [Camera application](AUTOMATIC_CAMERA.md), [mixed pair](M71_DELIVERY.md), [projection offsets](M76_DELIVERY.md) |
| Optional GPU physics | `gpu-batch` source profile and local Vulkan compute courses | Requires the selected shader-f64 adapter/runtime and admitted scene. Hardware results apply to the recorded device and workload. [GPU package](LOCAL_GPU_PACKAGE.md) |
| Viewer and replay | Live/replay export to the separate gzweb-rs frontend; local robot journals and recorded trajectories | The browser renderer and physics backend are distinct. Playback does not prove physical accuracy or native-renderer image parity. [Run and replay](LOCAL_CPU_MVP.md) |
| Interoperability | Canonical protobuf schemas and retained golden payloads; declared topic/type/discovery metadata, services, commands, timestamps, rejection and lifecycle behavior | Only the configured finite wire contract is supported. No C++ headers, API, ABI, plugin SDK or native-client process requirement. [Wire contract](WIRE_INTEROPERABILITY.md) |

## Binary distribution

The 1.2 distribution selects the Linux x86-64 local CPU package and its maintained
robot/control/replay tools. Follow [installation and runnable tasks](LOCAL_CPU_MVP.md).
The artifact's build identity, checksums and release evidence identify its exact
contents and supported runtime. A checkout, compiler, C++ SDK or Ruby runtime is
not an installed CPU runtime requirement.

The CPU package does not imply an RGB/depth renderer worker, optional GPU course
binary, Vulkan driver or gzweb-rs frontend is bundled. Build or install each
separate profile using its guide. The historical `m70-preview` camera package and
`physics-mvp-v0.1.*` packages keep their original source identities and contents;
they are not relabeled as 1.2 binaries. Historical capability guides describe
those exact generations even when they use the word “Latest”.

## Retained limits and remaining work

The immutable 1.2 artifact did not support loaded ContactSensor publication; current source supports the bounded Rapier family described in [the current matrix](PORT_BASELINE.md). General contact backend/geometry parity remains unsupported. Local contact forces,
pressure studies and collision response are separate capabilities. The old
mixed-weld Rapier reference case is outside the current admitted loaded-world
contract; 1.2 does not claim that case has been fixed or qualified. These retained
feature intentions are not cancelled by the release boundary.

The release does not establish complete upstream test parity, arbitrary robot
accuracy, all Gazebo plugins, unrestricted SDF, physical stereo, RGBD registration,
point clouds, broad OS/GPU portability or distributed physics. Existing measured
step-size sensitivity and workload-specific accuracy limits remain applicable.
DART, MuJoCo and C++ product/client infrastructure are retired scope, not passing
checks. Historical reference data, provenance and original outcomes are preserved.

Earlier delivery documents retain historical source and qualification checkpoints.
Use this matrix for the 1.2 boundary, their detailed contracts for exact admission,
and the release's actual qualification evidence for pass/fail claims.

## Gazebo Rust 1.3 local terrain walking

The Linux x86-64 local CPU package extends the 1.2 robot examples with a
matched landing probe, a foot-placement verifier and a reference recording
for the right foot on course 1061. The optional recorder reports the native
normal and linear friction impulses on either foot by support, in world
coordinates, over each millisecond. The walking result covers this humanoid
and the measured courses. The revised controller takes longer to bear weight
on the matched landing. [Scope, results and reproduction](measurements/local-manipulation/terrain-return-load.md)

## Gazebo Rust 1.4 local humanoid weight transfer

The Linux x86-64 local CPU package includes the 1.3.0 reference for the
matched landing, a runnable two-walker replay and a scorer for sustained
support, peak normal impulses and loaded sliding. These measurements cover
the terrain-sensing humanoid with recontact cushioning enabled. The foot
took sustained weight 2 ms sooner on the matched course. The 32-course
native sweep also contains one course where both walkers lost balance.
[Results and limits](measurements/local-manipulation/earlier-foot-support.md)
