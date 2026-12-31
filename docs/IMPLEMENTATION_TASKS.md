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

# R36–R38: repeatable warehouse operations

Root owns release integration, shift CLI/recording, version metadata, documentation,
verification and publication. The shift implementation agent owns the bounded
job/controller/geometry source and regression tests in an isolated worktree.
The cache agent diagnoses retained cache availability and owns only justified
cache tooling corrections. Independent review covers the combined candidate,
scenario assertions, admission boundaries and evidence integrity before tests.
Expected evidence: required hooks/coverage, exact hosted and downstream checks,
local/official audits, isolated install, actual four-scenario runs, reset traces,
archive playback and browser proof. No checks have run for this candidate yet.

# Current delivery: R25 early syntax admission and next release

R24 is accepted at Main `3870c87848175a87d776c79b403650a0ae282647`.
The owner authorized completing the next release with R25: reject malformed owned
Python at the start of the existing final verification cycle, before expensive
Cargo/test/coverage work. Check exact staged/exported bytes, retain all existing
gates and six staged-reuse regression suites, and do not broaden historical
reuse permissions. See [the R25 contract](R25_EARLY_SYNTAX.md). Complete implementation,
regressions, documentation and independent Source review before final checks.
Integrate the separately owned walking release from actual reviewed evidence;
do not mutate or duplicate active frozen qualification. Reuse eligible evidence,
finish applicable package/install/application proof and normal publication, and
report inclusive time honestly. Preserve Fuel, the live demo and all evidence.
Workspace WORK_LOG.md records current operations; historical checkpoints follow.

# R24 current bounded task: workload-group placement

Start from accepted R23 `4786de48b6f2be17c7b5357f210ee7eef8b25ea6`.
The production author owns the fixed group maps in the existing assignment
helper. The regression author owns deterministic ownership and exact-unit proof
controls. Root owns documentation, integration, policy bindings and operations;
independent review overlaps implementation and reconstructs the ownership maps
in the maintained official audit. Complete the whole batch before tests or lint.
See [R24_GROUP_PLACEMENT.md](R24_GROUP_PLACEMENT.md). Preserve all resource and
qualification gates; measure actual timing without treating estimates as results.

Historical checkpoints follow.

# R23 current bounded task: pressure scenario balancing

Start from accepted R22 `85edf3b56c74d6725653427cc2779a3ac3cbbb4b`.
The owner authorized completion and shipment through R24. R23 owns the pressure
matrix helpers and explicit test cells, maintained local release process roster,
Cargo lease coordination, their regression tests and documentation. Root owns
integration, exact policy bindings, planning and all verification/publication.
Independent review overlaps implementation and reviews the complete batch before
any tests. See [R23_PRESSURE_CELLS.md](R23_PRESSURE_CELLS.md) for exact scenario,
resource, evidence and acceptance requirements. R24 is selected after measured
R23 acceptance; no speculative successor implementation is started now.

Historical checkpoints follow.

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

## Current bounded task: R13 XYZ+RGB observed fixture failures; isolated Source corrections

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

## Current bounded task: R12 organized XYZ cloud cloud backpressure policy; combined Main Source review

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

## Selected bounded task: R11 synchronized RGBD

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

## Active bounded task: R10 compound contact attribution

Owner: Root integrator. Integration base: Main `9b0c0878`. Budget: five working days
including review and mandatory qualification. Contract: [R10](R10_COMPOUND_CONTACTS.md).

- Native owner: `crates/gz-physics-rapier` contact geometry and direct regressions;
  preserve primitive semantics and return truthful bounded child identity/geometry.
- Scene owner: `crates/gz-sim-scene` loader, contact identity/sampling and lifecycle
  regressions; enforce two children/two sensors/128 identities/64 points.
- Wire owner: `crates/gz-sim-server` contact stream bound and real Zenoh regressions;
  preserve canonical schemas, immutable metadata and resource retirement.
- Root: integrate, document, obtain independent Source review, run one consolidated
  normal/strict/hosted/local/official cycle and publish only qualified work.

Tests are authored with the implementation, not executed per edit. Actual test IDs
and outcomes belong in the completed Source batch and retained final gate records.
The R10 implementation is complete and unchanged from checked commit `115f5558`
on `574f78e2`; its normal/local DATA/exact hosted CI passes remain scoped there.
The combined `9b0c0878` Source still needs whole independent review and its own
consolidated required gates before acceptance. Keep the earlier closed R2–R9
exception and evidence separate; preserve the persistent manual demo.

## Historical implementation task selections

## Gazebo Rust 1.2.0 — robust locomotion and terrain contact

The local physics iteration starts from 1.1.0 at `57e9bc15`. It covers Rapier
static contact response and oriented terrain queries, local multifidelity
landing refinement, the Bevy posture system and the Rust `terrain_walk` example.
Verify the existing six-step baseline, submillimeter penetration, speed,
ramps, irregular steps, friction transitions, balance after a push and
lost support. Compare analytical loads and friction, reset, replay and cost.
Run isolated regressions, independent review and the full staged, hosted,
packaging, installation and browser checks before the versioned release.
See [course results](measurements/local-manipulation/terrain-walk.md) and the
[worklog](MULTIFIDELITY_WORKLOG.md) for completed work and limits.


## Previous local physics task — Gazebo Rust 1.1.0

The [walking milestone](DELIVERY_PLAN.md) covers the Rapier plane solver,
multifidelity contact selection and two Rust CLI examples. The repeated-impact
checks in `recontact_tests` and `rocking_sequence` cover momentum, loss,
held effort and reset. The `walking_robot` checks use the existing SDF humanoid,
Bevy posture controller and native replay. Review both examples, the
[measurements](measurements/local-manipulation/walking-robot.md) and the
[worklog](MULTIFIDELITY_WORKLOG.md) before the full release checks.

## Current development: M75 per-camera visibility masks

[M75](M75_DELIVERY.md) selects camera masks and visual flags for existing 64 by 64 RGB/depth
snapshots. Low 28 user bits and the original all-visible default are admitted;
reserved high bits remain unsupported. Exact nonzero bitwise intersection selects
visuals only after full world validation and the global 128-visual bound. Generic
snapshots remain box-only with strict default visibility. Empty selected images
still render under real demand; worker, packet and lifecycle paths stay unchanged.

The base is locally qualified M74 `487f0eab`, now on GitHub's owner-requested
`review/m74-signed-camera-skew` branch together with M70–M73. M74's first full
normal/strict gate, corrected retained audit and compact consistency passed;
the original reader failure remains preserved. Its automatic hosted run
44627469212 was in progress at M75 selection, with no success inferred. All five
phases remain unaccepted; final parent, exact hosted/official and Main gates are
mandatory. M1–M69/202 slices and M65 Latest35 remain unchanged.

Complete implementation, meaningful regressions, guides and independent whole
source review before one consolidated normal/strict cycle and retained audit.
No per-edit checks, old qualification replay, CI retry or snapshot probe is
selected. Preserve Rapier/TPE, D33 retirement, Fuel work and frozen evidence.

Earlier checkpoints below retain their historical scope.

## Current development: M74 signed pinhole camera skew

[M74](M74_DELIVERY.md) adds finite, representable signed intrinsic skew to the existing
64 by 64 RGB/depth paths. Projection, inverse rays and sheared frustum corners
must agree. Explicit P retains zero-skew rendering precedence. Native CameraInfo
keeps zero offdiagonals even when rendering uses skew; that limitation remains
explicit. Other camera bounds and packet formats stay unchanged.

Development is isolated over locally qualified M73 `03f3fc9d`. Its first full
normal/strict gate, independent retained audit and consistency review passed:
1,752 headless and 1,323 overlapping renderer tests, 475 aggregate Python checks,
44 finite source examples and 18 CLI cases. M70–M73 remain private and unaccepted
while final parent reconciliation and exact hosted/official/Main gates are held.
No CI retry, snapshot probe, old native capture or browser replay is selected.

Finish implementation, meaningful regressions, guides and whole independent
source review before one consolidated full qualification cycle. Keep Rapier/TPE,
D33 retirement, Fuel work, frozen parents and all older evidence intact.

Earlier checkpoints below retain their historical scope.

## Current development: M73 explicit monocular camera projection

[M73](M73_DELIVERY.md) admits explicit zero-translation SDF projection for the existing
64 by 64 RGB/depth camera domain. Select K from explicit intrinsics or the exact
HFOV fallback; explicit P selects rendering while CameraInfo publishes separate
K and P. Absent P preserves the M72 path. Stereo translation, skew, distortion,
noise, larger targets and package distribution remain excluded.

Development is isolated over locally qualified M72 `2f3e458f`. Its complete
normal/strict gate and independent retained audit passed: 1748 headless and
1309 overlapping renderer tests,473 aggregate Python checks,43 Source finite
examples and17 CLI cases. Both earlier failures remain preserved. M70–M72 remain
private and unaccepted while final accepted-parent reconciliation, exact hosted,
official and Main gates are held. No CI retry or snapshot probe is released.

Complete implementation, meaningful regressions, guides and whole independent
Source review before one consolidated full local qualification cycle. Do not
repeat completed parent proofs. Preserve Rapier/TPE, D33 retirement and Fuel work.

Earlier checkpoints below retain their historical scope.

## Current development: M72 explicit pinhole camera intrinsics

[M72](M72_DELIVERY.md) admits explicit finite zero-skew SDF focal lengths and principal
points for the existing 64 by 64 RGB/depth camera domain. It reuses the current
projection, worker and canonical message paths; absent intrinsics preserve HFOV
fallback. Explicit projection, skew, distortion and noise remain unsupported.

Development is isolated over locally qualified M71 `f31d7155`. M71's complete
normal/strict qualification and independent retained audit passed; its three
prior failures remain preserved. M70's package/install/camera/browser proofs stay
separate. Both phases remain private and unaccepted while exact hosted recovery
and final parent/official/Main qualification are held. M72 local qualification may
proceed after complete independent Source review, but inherits all final gates.
Do not replay standalone completed M70 demo or M71 qualification jobs. The new
M72 full gate retains all inherited regressions. Finish implementation, new
regressions and guides, then independently review before one consolidated cycle. Preserve Rapier/TPE, D33 retirement and Fuel work.

Earlier checkpoints below retain their historical scope.

## Current development: M71 independent RGB and depth pair

The owner requested the next development phase on 2026-11-19. M71 adds one
explicit RGB/depth pair with independent demand, rates and lifetime using the
existing camera and Zenoh paths. Read [M71_DELIVERY.md](M71_DELIVERY.md) for the
interfaces, ownership, fixture and acceptance criteria. Existing scalar and
homogeneous-pair defaults remain strict. RGBD registration, point clouds, greater
camera counts, renderer/physics changes and package distribution are excluded.

Development is isolated over locally qualified M70 `7094a31`. M70's local package,
Ubuntu installation, camera-component, RGB and actual browser proofs and their
independent audits passed. M70 remains private and unaccepted because exact hosted
qualification and official release evidence are pending after the retained
snapshot HTTP 401 failure. No CI retry or index probe is released. M71 Source
and local qualification may proceed after complete independent Source review.
Final parent acceptance and exact hosted/official/Main gates remain mandatory
before M71 acceptance or publication. Preserve the frozen parent,
all historical failures, Rapier/TPE and the Fuel owner's work.

Earlier checkpoints below retain their historical scope.

## Current development: M70 on the retained-backend Main

D33 is complete on Main `8f13dc7446be4fded424b1eba83df4c8253d0cef`.
DART and MuJoCo adapters, dependencies and dedicated jobs are retired; Rapier f64
and TPE remain. Cancelled backend work is not counted as completed.

M70 now carries the installed camera preview into an isolated successor on that
Main. Its four Python implementation/regression leaves are unchanged from frozen
`fcd5a30dc0a8431b250cf96720db27ae597a6585`; the new parent keeps the full D33
retirement. Four manifest-bound ELFs, 41 finite examples, optional camera output,
the native-free default robot and the six accepted viewer files remain the scope.
No Rust, dependency, renderer or protocol change is selected.

Complete independent Source review before one consolidated normal/strict coverage
cycle. Same-head hosted CI and independent audits precede source publication;
fresh source-bound release/package/install and actual robot/camera evidence
precede M70 acceptance. Old fcd5 results retain their historical scope and do not
qualify this successor. Browser access to `http://127.0.0.1:8082` still needs the
explicit owner approval required by automatic review; no browser retry is released.
M1–M69 and 202 slices remain accepted. M65 remains Latest with 35 examples.

Earlier checkpoints below retain their historical scope.

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
## Current development: M69 two calibrated depth cameras

M1–M68 and 201 reviewed slices are accepted at Main
`24ea62519d0a671f789e6b3fc98bd2b72de18ae2`. M68 passed its full normal,
strict coverage, independent local DATA, [exact hosted CI](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/44077798140)
attempt 1, durable-original collection, official DATA and Main readback.
The [acceptance record](M68_ACCEPTANCE.md) keeps the repaired signed-input
lineage and historical failures distinct. Its nine-body metadata archive is
published; the fixed stager precedes unchanged signature, hash, size and package
record verification. M65 remains public Latest with 35 installed examples and
the unchanged viewer bytes and budgets.

[M69](M69_DELIVERY.md) adds exactly two independently demanded calibrated
depth cameras, with separate image/info demand and 10/20 Hz Source controls.
Existing scalar and RGB-pair APIs stay strict. The implementation, meaningful
regression Source and provisional lane reviews are complete in this successor
over the actual accepted M68 parent. The first normal on `733835b6` failed
at a stale registry count (40 versus 41); its strict correction remains.
The second normal on `b04a0c3b` failed after 2054.903 seconds at one new depth
Busy control: 498 Python and 2052 headless checks passed; renderer checks had
1304 passes and one failure. This is partial evidence, not qualification.
The test expected Busy after pumping a deliberately invalid worker, although
an asynchronous worker error can arrive first. The actual returned variant
was not printed and remains unknown. This isolated successor checks typed
Busy at admission before pumping, then requires the errored owner to leave
its peer's exact clock and publication intact, matching the retained RGB
control. Production code, fixtures, tolerances and accepted tests stay exact.
Preserve both failed trees and originals. No corrected check has run here.

The Source census carries 37 inherited Python declarations and two new M69
Python declarations. M69 authors 12 Rust controls (three headless, ten renderer,
one overlap), plus two separate renderer support instances. Its finite registry
has 41 Source entries and its auxiliary camera registry has 14; none of these
Source counts is an executed pass count or an installed-example count.

The complete correction has independent Source review. Its one selected Rust
leaf formatter passed with every source byte and mode unchanged. Close final
snapshot, census and procedure bindings, then run one consolidated full normal
and strict coverage retry. Reuse all formatting evidence; no per-edit checks.
Independent local DATA, exact hosted success, durable originals, official DATA
and Main promotion remain mandatory before M69 acceptance. Do not stage, commit
or publish an unreviewed candidate; no per-edit verification rounds. No mixed
RGB/depth pair, RGBD, noise, point cloud, physics, dependency, SDK, framework or
worker-distribution expansion is selected.

Preserve all frozen trees, historical evidence, current signed-input guards,
Fuel work and other owners' pending work. Root serializes heavy work. M70 remains
an unselected read-only installed-worker proposal.

Earlier checkpoints below retain their historical scope.

## Current M60: current installed two-robot preview

M60 is integrated on provisionally locally qualified, unaccepted M59
`7f849bd3e6b1d9842bdde415d9f2923e09ef0b0e`. M59 passed the full normal
(2,013 headless and 1,176 overlapping renderer tests, 449 Python checks and strict
coverage) and independent retained DATA, including four byte-exact RAW comparisons
and 33 finite examples. All six earlier failed normal runs remain preserved.
M60’s eight package, launcher, sender, regression and guide leaves have independent
Source review and are adopted without replacing a changed parent leaf. No M60
check, build, package, installation or browser result is claimed.

The package retains the default M19 robot and accepted viewer bytes, and copies
all 33 maintained finite examples with their existing relative assets. The
installed launcher gains a verified example selector; the finite drive helper
gains an optional concrete topic while preserving its existing defaults and
braking behavior. Physics, configuration math, dependencies and viewer rendering
are unchanged.

The exact M59 fixture and every parent repair are retained. Complete whole
integration Source review before one consolidated formatter and the unchanged
mandatory normal, strict coverage and independent retained audit. Do not run
checks between edits.

Then complete source-bound builds, notices and actual ELF dependency collection,
assembly and relocation audits, one supported clean Ubuntu installation, and a
fresh live browser demonstration. The installed M58 and M59 finite examples must
run; both M59 robots must receive independent installed-helper commands, produce
actual motion and canonical encoder odometry, and demonstrate Play/Pause/Reset
and owned shutdown. Proof-only host SDK tools are not installed dependencies.

Accepted predecessors, exact hosted CI, official audits and ordinary Main and
release readbacks remain required before acceptance or publication. M1–M42 and
175 slices remain accepted; M40 remains Latest. The required hosted snapshot
recovery is unconfirmed, and no CI retry or workaround is released.

The owner requested November 15 closeout. This is a calendar target, separate
from the five-working-day phase budget and retained quality gates. Root owns
integration and serial operations; independent Source preparation and review
continue in parallel. See [M60_DELIVERY.md](M60_DELIVERY.md).

Earlier checkpoints below retain their historical scope.


## Current M59: two independent differential-drive robots

M58 is provisionally locally qualified at `173b31d2`: its full normal passed
1,981 headless and 1,161 overlapping renderer tests, 448 aggregate Python checks,
strict coverage and 32 finite examples. Independent retained DATA passed with all
four byte-exact RAW comparisons. Seven normal failures and both failed readers
remain retained. This is local qualification, not hosted or release acceptance.

The sixth M59 full normal retired with actual exit 1 after 1,798.811 seconds.
It completed 449 aggregate Python checks and native-free/RGB qualification,
including 33 finite examples. Headless execution passed 2,011 tests with zero
failures and five existing ignored controls. Both corrected removal paths and
the three-second motion/wire observations passed. Renderer was not reached.

The strict changed-line gate stopped at Scene's 363 covered lines out of 391;
it requires strictly greater than 95 percent. All twelve headless crate-wide
coverage gates passed. Server's 700/721 changed-line result is derived only from
retained coverage, not an executed later gate or qualification. Full coverage,
normal success and independent retained DATA have not passed for M59.

All six failed originals remain retained. Attempts 1–3 stopped at lint/compile;
attempt 4 failed the one-second motion observations; attempt 5 passed the
three-second observations but used the unsupported local removal API. Attempt 6
passed the supported blocking-removal RPC and all headless runtime assertions.
None of these partial results is a full M59 pass or hosted acceptance.

Two additional Scene regression cases for the coverage gap are Source-complete
and independently reviewed.
Their current Source obligation is 30 feature headless/15 overlapping renderer
controls plus two separate headless support controls: 32/15 combined. These are
Source declarations, not new measured passes; run 6 used the earlier 30/13 set.
Complete final batch review and one affected formatter before another full
unchanged normal and independent retained DATA audit.
No gate is active. Existing resource floors, assertions and limits are unchanged;
no deletion, eviction, focused trial or native campaign replay is authorized.

M60's package, launcher, regression and guide Source is independently ready.
Its proof-only procedures remain held for genuine qualified inputs and results;
final integration waits for actual M59 normal and independent DATA success.

Complete Source, meaningful regressions and guides; batch review findings before
one affected formatter and the full unchanged normal/coverage gates, then an
independent retained DATA audit. See [M59_DELIVERY.md](M59_DELIVERY.md).
M1–M42/175 accepted slices and M40 Latest remain unchanged. Hosted Ubuntu snapshot
recovery, accepted predecessors, official audits and Main/readbacks still gate
acceptance/publication. No CI retry or workaround is authorized.

Earlier checkpoints below retain their historical scope.

## Current M55: complete correction batch after the second normal run

The second full normal returned actual1 in 1696.864 seconds: four cases across
three targets. The complete logs, partial packet and unqualified tree465548 are
retained at refs/qualification/m55-normal-attempt2. Coverage is incomplete; no
M55 local qualification is claimed. The first compile failure also stays failed.

The Source correction batch preserves the queued-wrench refusal on articulated
models, then uses the existing backend body-wrench API for the same physical
motion witnesses. Reset preparation preserves valid topic-remap compatibility
while validating original owner/channel identity before IO. The selected-joint
fault control observes the earlier global joint fault, full unchanged cache bits,
no new enqueue and terminal reset refusal; later sampling is not assumed to run.
All remaining assertions, native/literal bytes and strict gates remain unchanged.

Complete independent Source review and affected formatting before one full
normal/strict retry and independent retained local DATA. No successful native
campaign, fixture generator, literal audit or RAW comparison is replayed. M56
isolated Source work can proceed on qualified unaccepted M54; its final parent
waits for actual M55 normal/DATA and complete repair/overlap adoption. Accepted
M1–M42/175 slices and M40 Latest are unchanged; hosted/official/Main gates remain.

Earlier checkpoints below retain their original historical scope.

## Current M55 correction: observed Pose ID comparison

M55's complete implementation, meaningful regression Source and guides passed
independent review. The scoped reference capture, native DATA, immutable export
and literal DATA passed separately: 10 configurations, 40 inputs/calls, 65 vectors
and 95 Pose/Header records. The original DSO-input rejection remains preserved;
no SDK or provider was rebuilt. Read [the delivery contract](M55_DELIVERY.md) for scope.

The first full normal run failed during Clippy test compilation after 190.704
seconds, before Rust tests or coverage. Two diagnostics refer to one assertion:
the decoded protobuf ID is u32 and the retained fixture ID is u64. The reviewed
correction losslessly widens the actual ID for the same equality. Every wire,
value, numerical, cadence and lifecycle assertion remains unchanged. No runtime,
protobuf schema, fixture or native evidence changes. The complete failed tree,
logs and actual exit remain retained as unqualified evidence.

The single consolidated formatter passed before that run. Corrected Source,
documentation, provenance and the retained-failure retry procedure must pass
independent review before one affected full normal/strict coverage retry. No
Rust test, coverage or independent successful results audit is claimed for M55.
The original captured 95 inputs stay frozen; Root alone releases serial jobs.

M54 is locally qualified at d140e51e: 1,886 headless and 1,117 overlapping renderer
passes, 403 aggregate Python checks and 28 finite examples. M1–M42/175 accepted
slices and M40 Latest remain unchanged. M43–M54 are release-pending. Required
accepted predecessors, exact hosted success, independent official audits and
Main/readbacks still precede acceptance. Snapshot recovery is unconfirmed.

Earlier checkpoints below describe retained historical work.

## Current M54: batched corrections after the first full normal run

M54's first full normal run returned 1 after 1,680.7 seconds. Exactly two headless
cases failed: the new immutable Lidar-identity fixture changed an XML closing tag
while replacing its topic; the robot-sensor regression detected changed legacy
collision-error precedence. The original tree, logs, partial staged packet and
unqualified preservation ref remain intact. No M54 local qualification is claimed.

The XML correction targets only the complete topic element. The Server correction
preserves legacy constructor/reset typed errors while retaining full Lidar
identity, original/prepared binding and endpoint validation before publisher IO.
Finish the complete correction, regression Source and documentation with
independent review before one affected formatter and full normal/strict retry.
No test assertion, tolerance, reserved family or mandatory gate may be weakened.

Native component capture and independent native and fixed-literal DATA remain
valid and are not repeated: ten configurations, thirty captured scans and 3,096
present ranges. See [the reference](../planning/reference/m54-multiple-lidars.json)
and [delivery contract](M54_DELIVERY.md). M55 Source work remains in separate
checkouts; its integration waits for actual M54 normal and retained DATA success,
all repairs and overlap review. Root alone releases serial heavy work.
M1–M42, 175 accepted slices and M40 Latest remain unchanged. Hosted qualification,
official audit, accepted predecessors and Main/readbacks still precede acceptance.

Earlier checkpoints below describe retained historical work.

## Current M53 captured component and fixed-literal evidence

The fresh original SensorFactory component campaign and independent retained
native DATA passed. All 29 child stages completed successfully. Two modes retain
ten configurations, forty explicit camera WORLD-pose/full-model-map inputs,
forty received image/frustum pairs and eighty canonical messages across 51 mapped
libraries. The immutable fixture generation and independent fixed-literal DATA
also passed. See [the reference provenance](../planning/reference/m53-multiple-logical-cameras.json)
for the helper, exact commands, provider identities and original evidence.

The reference bypasses base scheduling and establishes no original Sim System,
ECM gathering, native demand, lifecycle or Physics equivalence. The empty map is
a direct component input, not a loaded ownerless world. Preserve the failed
fixed System diagnostic, the first precompile controller failure and all M30
original evidence. No SDK/provider was rebuilt or old campaign replayed.

The numeric and exact-wire Rust consumers are authored alongside the loaded-world
physical, independent-demand/cadence, reset/removal and endpoint controls. These
seventeen Source declarations are not measured passes. Complete independent
integration review and one consolidated formatter before the full normal hook,
strict coverage and independent retained local DATA. No M53 Rust/Python/coverage
or release result is claimed. M52 remains the latest locally qualified parent;
M1–M42 acceptance, all 175 accepted slices and M40 Latest remain unchanged.
Earlier checkpoints below retain their original historical scope.

## Current M53 independent logical-camera Source development

M53 is selected under [the delivery contract](M53_DELIVERY.md) and
[behavior guide](M53_MULTIPLE_LOGICAL_CAMERAS.md): zero through eight independent
otherwise-supported loaded Rapier logical cameras, preserving the existing
128-model-origin cap, frustum arithmetic, full relative poses, paired canonical
outputs, demand, scheduling, reset/removal and strict refusal domain. Scene,
Server/reference and Root work in disjoint checkouts; SDF independently reviews
completed Source batches. No M53 product check, formatter or native capture has
run. Complete bounded implementation, regressions and guides before the one
consolidated verification; all coverage and publication gates remain unchanged.

The exact local parent M52 `1ed59a73` passed full normal in 2046.562 seconds and
independent retained local DATA: 1848 headless and 1096 renderer tests with overlap,
403 aggregate Python tests and 26 finite examples. All strict coverage gates
passed; changed Scene lines are 18/18 in both profiles and Server is 116/118
headless, not 100 percent. Four raw comparisons ran once LAST. The first normal
compile failure and first reader path-binding failure remain preserved. This is
local qualification, not acceptance. M1–M42, all 175 accepted slices and installed
M40 Latest remain unchanged; hosted qualification is still externally held.

M53's fresh numeric and dual-wire reference will use the original SensorFactory
component directly, matching M30's accepted reference API. It grants no native
Sim System/ECM, demand/scheduling, reset/removal or Physics equivalence; actual
Rust physical/lifecycle controls remain mandatory. The fixed System/object input
diagnostic failed because its exact candidates were absent, without proving
global absence. A new fixed component-only identity/alias/static-metadata check
passed actual Root zero: 1401768-byte historical component match, ten needed names
and 35 saved reachable metadata nodes, no RPATH/RUNPATH. This is input evidence,
not a native sample, loader-equivalence proof or permission to build a provider.
Keep every original success/failure and frozen worktree. Earlier checkpoints
below are historical and do not describe current pending work.

## Current M52 native and fixed-literal evidence

The new original Magnetometer System campaign returned actual Root zero in
24.871 seconds, and its independent retained native DATA audit passed. All 34
child stages succeeded. It retained 12 configurations, 501 explicit SENSOR WORLD
pose and constant WORLD field inputs, and 42 received canonical packets across
339 mapped library paths. The 119 System calls are helper-summary and pinned
Source attestations, not invented individual call records. All 58 genuine
missing-spherical warnings and complete owned Console logs are retained. No SDK,
component or System provider was rebuilt; no native Physics or RNG/demand parity
is inferred. Current349, the two separate link providers, the exact magnetometer
component and original M17 System provider remain distinct guarded roles.

Actual fixed-literal generation and independent literal DATA also passed. The
immutable fixture copies all 501 inputs, 42 borrowed actual outputs, 459 inputs
without a matching packet and one active-peer removal event. None does not prove
an internal update or draw was skipped. The retained native component bound is
1e-15 Tesla, separate from live geometry's 1e-18 and exact full-wire obligations.
Observed numeric and canonical-wire consumer Source is independently reviewed;
no M52 Rust/Python/full normal/coverage/local-audit pass has happened yet.
Complete the consolidated Source review and formatter before one full normal
hook with every strict gate. Prior accepted phases, M40 Latest and all accepted-
predecessor, exact hosted/official and Main/readback boundaries remain unchanged.
Older checkpoint text below retains its original historical scope.

## Current delivery: M52 independent loaded magnetometers

M52 source development is active under [the reviewed contract](M52_DELIVERY.md)
and [behavior guide](M52_MULTIPLE_MAGNETOMETERS.md). Admit zero through eight
otherwise-supported loaded Rapier magnetometers with independent immutable
identity, metadata, endpoint, demand, samples and noise/reset ownership. Preserve
the existing constant WORLD field, inverse sensor WORLD rotation, Tesla units,
XYZ noise and strict bounds; do not add geodesy or another sensor/backend domain.

Source preparation began over qualified but unaccepted M50 623faca6. The new
integration checkout adopts locally qualified M51 ea921f58/tree4a29e5df after its
actual complete normal hook and independent retained DATA passed. M51 recorded
1828 headless and 1085 overlapping renderer profile passes, 403 aggregate Python
tests and 25 finite examples. All strict gates passed. These are parent evidence,
not M52 qualification. Preserve the three failed M51 attempts and every earlier
failure, original capture, pending worktree and Fuel owner change.

Root owns shared query/registration/guides and serial execution. Disjoint Scene
and Server/reference source work must finish implementation, regressions, docs
and independent whole review before consolidated verification. M52 current
provider inputs, fresh original-System native/literal DATA, observed controls,
full normal/strict coverage and independent local DATA remain pending. No M52
formatter, test, metadata, provider or reference operation has run. The finite
26th example appends to the exact old 25; it is not a browser/install proof.

M1–M42 and 175 slices remain accepted; M40 remains installed Latest. The actually
accepted predecessor, exact hosted success, independent official DATA and normal
Main/readbacks still govern publication and acceptance. Hosted snapshot recovery
has not been demonstrated; no retry, probe or workflow workaround is released.
Earlier checkpoint records below are retained in their original historical scope.

## Current M51 retained native evidence

One fresh original AirSpeed System pair/eight/active-peer-removal capture returned
actual Root zero, followed by independent retained native and fixed-literal DATA.
The immutable fixture preserves twelve configurations, all 331 explicit sensor
WORLD-pose, POINT-WORLD velocity and WORLD-wind inputs, 55 actual canonical
AirSpeed packets and 276 inputs without a matching packet. The 79 System calls
are summary and pinned-method attestations; missing packets reveal no internal
update, noise-draw or deadline state. Signed differential pressure is valid.

See `planning/reference/m51-multiple-air-speeds.json` for the actual procedures,
commands and provenance. No SDK/provider was rebuilt or capture repeated. The
new Scene exact-scalar/independent-geometry and Server exact-wire consumers are
being reviewed before one consolidated formatter and full normal/strict coverage
pass. No M51 Rust, Python, coverage, hosted or release qualification is claimed.
M1–M42 remain accepted; M40 remains installed Latest. All accepted-predecessor,
hosted, official and Main gates remain mandatory. Earlier checkpoints below are
historical records.

## Current M51 complete core Source checkpoint

M51 core Scene, Server/reference and Root identity/query/shared-registration/
example/guide Source passed independent whole review. Scene admission extends
zero through eight validated consumers while preserving the existing scalar,
wind, noise and lifecycle bodies. Server ownership/reset validation compares the
whole immutable blueprint and metadata before publisher IO. No M51 formatter,
test, lint, Cargo metadata, provider or native campaign has run.

This checkout uses exact locally qualified, unaccepted M50 623faca6/tree9f617.
Its full normal and independent local DATA passed: 1809 headless and 1075 renderer
profile passes with overlap, 403 aggregate Python tests and 24 finite examples,
with all strict gates. The first normal and two reader failures remain retained;
the original wrench deadline cause is unknown. Source preparation on M49 4ccd
is retained separately; the integrated candidate preserves all M50 changes.

Current original AirSpeed System/component inputs require a separately reviewed
bounded contract before execution. Historical successful M26 provider metadata
and M41 component91 evidence retain their distinct scopes. New original-System
multiplicity capture, independent native/literal DATA and observed consumers
remain pending. Complete the bounded Source/regression/docs review before one
consolidated qualification; Root alone releases heavy work. Accepted-predecessor,
exact hosted/official/Main/publication gates and the CI hold remain unchanged.
M1–M42 remain accepted and M40 remains installed Latest.
Earlier checkpoints below are historical.

## Current M50 normal failure and test-only correction

The first complete normal hook failed after 1622.437 seconds at an existing
Server wrench-admission test's five-second wait. Its generic diagnostic cannot
identify which of nine waits failed; the actual cause remains unknown. Both
lint stages and all 403 aggregate Python tests passed earlier. The native-free
and RGB reports, 24 finite examples and new headless pressure numeric/wire
controls are retained partial evidence, not full qualification. Headless coverage
finalization, renderer qualification and independent local DATA were not reached.

The reviewed test-only batch labels every wrench wait and prints existing
counters, ingress statistics, elapsed time and epoch on failure. The existing
post-reset readiness barrier now witnesses all three publishers before they are
used, under the same five-second limit. This strengthens readiness coverage; it
does not establish the earlier failure's cause. Production code, payloads,
numerical assertions, deadlines, test-thread settings and native/literal fixtures
are unchanged. Preserve failed tree `ff22f5c4` and every original result/log.
One complete affected normal retry requires final Source/tree/procedure review;
no separate target trial, native replay or accepted result is supplied.
Earlier checkpoints below are historical.

## Current M50 retained native and literal evidence

The fresh original AirPressure System capture and both independent retained
native and fixed-literal audits returned actual Root zero. The checked-in fixture
retains all 441 sensor WORLD-pose inputs, 42 received pressure/variance packets
and 399 inputs without a matching packet, across twelve configurations and
three modes. The 104 System calls are summary and pinned-method attestations;
missing packets do not expose internal update, noise-draw or deadline state.
Reference altitude remains zero; initial sensor height is not subtracted.

See `planning/reference/m50-multiple-air-pressures.json` for the exact program,
commands, provider inputs and provenance. No SDK/provider was rebuilt or capture
repeated. Scene numeric and Server canonical-wire consumers are being completed
before final independent Source review and one consolidated normal/strict coverage
pass. No M50 Rust, coverage, hosted or release result is claimed. M1–M42 remain
accepted, M40 remains installed Latest, and all release gates remain mandatory.
Earlier checkpoints below are historical.

## Current M50 original-System reference outcome

One reviewed fresh AirPressure System campaign returned actual Root zero in
23.920 seconds, with all 33 child stages successful. It retained three modes,
twelve configurations, 441 actual sensor WORLD-pose input rows and 42 received
canonical pressure packets. The 104 System calls are helper-summary and pinned
method attestations, not 104 fabricated individual raw observations. All current
349 inventory guards, the two link-provider inputs, exact pressure component and
retained original System provider remained bound. No SDK/provider was rebuilt.

Independent native and fixed-literal DATA, observed consumers and the full M50
Rust/normal/coverage checks remain pending. This is controlled original-System
input evidence, not native Physics, RNG/demand equivalence or release acceptance.
Every prior Source checkpoint below is retained as history.

## M50 current Source integration checkpoint

The reviewed contract is clear. Scene admission/lifecycle regression Source,
Server identity/reset/canonical regression Source, the original-reference helper
and live C++ peer, and Root's borrowed identity query are integrated after whole
independent Source review. Runtime model/noise/packet/publisher bodies and old
controls remain preserved within the exact approved change scope. The finite
24th-example and peer/verifier integration Source is authored for final review.
No M50 test, formatter, native capture or qualification has run.

Reference preparation found the pressure Sensor library outside M49's existing
349-node inventory. A separately reviewed bounded component identity/alias/static
dependency diagnostic must establish that additional exact input before any
reference release; all existing 349 and separate link-provider guards remain.
Actual native/literal DATA and later observed consumers remain held. M49 stays
frozen locally qualified, with release acceptance still requiring hosted/official
and Main evidence. Earlier Source-selection text below is historical.

# Current development: M50 independent loaded air-pressure sensors

M49 is locally qualified at `4ccd4f06` with full normal and independent retained
DATA passed: 1791 headless and 1066 renderer tests with overlap, 403 aggregate
Python tests, 23 finite examples and every strict coverage gate. Its original
failures remain preserved. M1–M42 remain accepted; M40 remains installed Latest.

M50 selects zero through eight independent air-pressure sensors in the existing
loaded Rapier domain. Read [M50_DELIVERY.md](M50_DELIVERY.md) for closed behavior,
exact dependencies, disjoint leases and acceptance criteria. Contract review
precedes authorship. No M50 implementation or execution is claimed. Root owns
shared seams and serial heavy work; Scene and Server/reference Source may proceed
in parallel after the contract is clear. Accepted-predecessor and all hosted,
official and Main gates remain mandatory; no CI retry/probe is released.

The earlier checkpoints below are retained historical records.

## Current M49 named-type fixture correction (2026-11-12)

The corrected fixture export and independent literal DATA both returned actual
Root zero. The exact named `NativeCase` alias replaces only the long `CASES`
type declaration; all five structs and the entire constant value body are
unchanged. All 441 inputs, 42 observed packets and 399 inputs without matching
packets remain bound to the same passed native DATA. No native capture, native
DATA audit, numerical assertion, packet byte, lint allowance or threshold changed.

The corrected fixture/provenance are integrated, with both old and new readers,
outputs and actual receipts retained. The first normal run remains failed at
Clippy; no M49 Rust test or coverage pass is claimed. Independent correction
review and the affected full normal retry remain required. Runtime consumers
and all formatted production Rust stay unchanged, so no formatter rerun is
selected. Earlier checkpoints below are historical records.

## Current M49 qualification failure and bounded correction (2026-11-12)

The first complete normal attempt stopped at Clippy after 182.222 seconds.
The generated reference fixture's five-part `CASES` tuple declaration triggered
`type_complexity`; product tests and coverage were not reached. Preserve failed
tree `b023aaa1`, its qualification ref, original method, logs, packet and actual
exit-one receipt. No native or literal DATA result is relabelled.

The available failure batch contains this one declaration issue. A reviewed
successor generator will give the same tuple a named `NativeCase` alias, and
the fixed-literal reader will admit exactly that declaration. All five record
structs, 441 inputs, 42 output values and canonical bytes remain unchanged.
This uses no lint allowance or threshold change. New export and literal DATA
outputs and actual exits are required before fixture replacement and one
affected full normal retry. No new native capture or native DATA audit is needed.

Earlier checkpoints below are retained historical records.

## Current original-system reference outcome (2026-11-12)

The corrected fresh capture returned actual Root zero in 24.204 seconds with
all 34 child stages successful. It recorded three modes, twelve configurations,
441 input rows and 42 received canonical packets, with 104 System calls attested
by the helper summary and pinned method. All 349 SDK identities and the two
separately pinned link providers stayed guarded. Independent retained native
DATA and fixed-literal DATA then passed with actual Root zero. The checked-in
fixture preserves all 441 inputs, 42 observed packets and 399 inputs without a
matching packet. The latter do not expose internal update, noise-draw or deadline
state. Scene numeric and Server exact-wire observed consumers are being completed
before one consolidated normal/strict coverage pass; no M49 Rust result is claimed.
See `planning/reference/m49-multiple-altimeters.json` for the pinned original
capture, generator, independent readers and actual Root receipts. Preserve
both earlier failed controllers and every original packet; none is relabelled
successful or merged into the fresh capture. The lifecycle correction retains
the removal marker through original System updates, then physically removes the
entity, with the unchanged five-second actual publisher-retirement assertion.

The earlier selection and failure checkpoints below are historical records.

# Current development: M49 independent loaded altimeters

Read [M49_DELIVERY.md](M49_DELIVERY.md) for the bounded scope and exact leases.
This checkout starts at clean local M48 a204d94b, whose full normal hook and
independent retained DATA passed: 1773 headless and 1057 renderer profile passes
with overlap, 403 aggregate Python tests and 22 finite examples. All strict
coverage gates passed; changed Scene lines are 57/58, not 100 percent.
M49 implementation, helper and peer Source passed independent review; no Rust,
full-normal or coverage result is claimed. Its first original-system reference
controller failed after a successful helper compile and pair child at a strict
mapped-library inventory check. All339 saved library paths were inspected: two
explicit link-recipe providers, libdw and libelf, were outside the existing349
SDK node set. The original failure is retained; exact supplemental inputs and
procedural review are required before a separately released retry.
M1–M42 remain accepted, M40 remains Latest, and M43–M48 stay unaccepted.
Actual accepted predecessor, hosted/official and normal Main/readbacks still
precede publication/acceptance. No CI retry/probe/workaround or eviction.
Preserve every frozen tree and original failed attempt.

The earlier delivery checkpoints below are historical records.

# Current development: M48 IMU world-heading references

[M47](M47_DELIVERY.md) passed its complete provisional local normal hook in
2062.426 seconds and independent retained DATA at clean commit `f27a37fd`:
1757 headless and 1047 renderer profile passes with overlap, 403 aggregate
Python tests and 21 finite examples. Strict coverage passed; changed Scene
production lines were 152/155. All original failed attempts remain retained.
M47 is locally qualified, not accepted. M1–M42 remain accepted and M40 remains
the installed Latest. Hosted qualification and publication of M43–M47 are still
blocked; no retry, snapshot probe or workaround is released.

[M48](M48_DELIVERY.md) selects heading-aware ENU/NED/NWU and CUSTOM/world IMU
orientation references in a closed metadata domain. The new isolated checkout
starts at exact local M47 `f27a37fd`; every frozen predecessor remains intact.
Independent contract and complete implementation review passed. The fresh
original Sensors/Math capture completed in 32.537 seconds with all 89 stages
successful; independent native and fixed-grammar literal DATA passed for all
44 configurations and 264 packets (240 orientation-present, 24 absent).
Audited fixture consumers are integrated for final Source review. Rust tests,
lint, strict coverage and the complete normal hook remain pending. Preserve the
strict gates and actual
accepted-predecessor/hosted/official/Main requirements before publication.

The third normal attempt stopped after 4.166 seconds at the required formatting
check, before compilation or tests. Root had omitted formatting the completed
Server assertion correction. One affected Server formatter pass then completed
in 0.685 seconds, changing only that file's layout. Assertion values, inputs,
production code and fixtures remain unchanged. Preserve the failed `96426233`
source and its original method/log/result; all three actual failures stay failed.
The complete normal hook, strict coverage and independent local DATA still need
a successful actual result. No native reference or DATA reader is repeated.

The second complete normal attempt failed after 1600.379 seconds with two
headless test failures, after both Clippy runs and all 403 aggregate Python
cases passed. One new Scene test compared a held 100 Hz reading to the current
moving pose; its correction preserves all 21 strict geometry checks using the
actual acquisition pose, with exact held-sample and 1/10/20 ms cadence assertions.
One Server test expected a loader refusal for decimal `1e-310`, which the pinned
parser rejects first. That original input now requires exact parser InvalidValue
and conversion diagnostics; five loader-refusal cases remain, and normal degree
input `1e-306` adds the actual subnormal-radian loader boundary. Production code,
numerical bounds and native/literal fixtures are unchanged. Preserve the failed
`e6eeb0a4` source, all logs and partial evidence. No successful full normal,
renderer/strict coverage or local DATA result is claimed. No reference, reader
or formatter is repeated; a separately reviewed full retry remains required.

The first complete M48 local normal hook failed after 84.164 seconds at
required Clippy compilation, before tests or coverage. Rust E0502 identified
an immutable borrow of spherical metadata extending across later model mutation.
The correction stores one owned metadata snapshot during loading and borrows it
only for validation. Values, reference arithmetic, all assertions and every
native/literal fixture are unchanged. Original failed tree `47840d61`, logs and
packet remain retained. No native capture, data reader or formatter is repeated;
a separately reviewed complete normal retry remains required.

The earlier checkpoints below remain historical; their pending-result wording
does not override the actual M47 local outcome recorded above.

# Current development: M47 Gaussian odometry velocity noise

[M46](M46_DELIVERY.md) passed its full provisional local normal hook and
independent retained local audit at clean commit `cca6b07d`: 1735 headless and
1034 renderer profile passes with overlap, 402 aggregate Python tests, 20 finite
examples and all strict coverage gates. Both prior failures remain retained.
It is not accepted or publicly qualified. M1–M42 remain accepted and M40 remains
the installed Latest release; M43–M46 hosted/publication closeout remains blocked.

[M47](M47_DELIVERY.md) implements finite nonnegative Gaussian velocity noise
for the existing Two/Three OdometryPublisher, with native covariance and unchanged
physical pose. The complete Source, regressions and guides passed independent
review, and the single formatter passed. Fresh original-component capture and
independent retained native DATA passed: 16 modes, 18 configurations, 1418 inputs,
1316 triples and 3948 packets. The reviewed current-provider update preserves the
historical baseline; all 349 current nodes and 337 loaded providers were checked.
At this pre-verification source checkpoint, Rust tests, lint and the full normal
hook remain pending; scoped native DATA does not supply that qualification.
No CI retry/probe, acceptance waiver, package/browser refresh or Fuel work is
selected. Accepted predecessor and all normal hosted/official/Main gates remain
mandatory for publication and acceptance. See the M47 contract for both retained
pre-child failures and the precise current-provider baseline.

The first full normal hook returned actual exit one after 178.137 seconds at
required Clippy compilation, before tests or coverage. One retained M46 Server
replay initializer omitted the newly required `gaussian_noise` field. The complete
21-constructor/alias inventory found no further omission. Its correction adds
only `Default::default()` noise to that initializer, preserving every original
numeric and wire assertion. The failed source/tree/logs remain retained; no
native reference, audit or formatter is repeated. A separately reviewed complete
normal retry is still required; no Rust or coverage pass is claimed.

The older checkpoints below remain historical, with original evidence preserved.

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

## Current bounded task: M46-ODOMETRY-ROTATION

The second normal attempt passed both required Clippy runs, then ran 402 Python
cases with one failure: the mocked finite-example invocation assertion still
expected 19 rather than the selected 20. The correction keeps an exact 20-run
assertion, the original nineteen-source prefix and every per-source check.
Runtime profiles and feature numeric tests were not reached. Both failed
attempts remain retained; no native/literal evidence is repeated.

The first complete normal attempt stopped at required Clippy before tests or
coverage: `clippy::neg_multiply` rejected `value * -1.0`. The reviewed correction
uses unary `-value`, preserving every admitted finite value and signed-zero bit,
with all subsequent arithmetic and assertions unchanged. The original failed
source tree, packet and logs remain retained. No lint suppression or native/data
replay is selected. The corrected full normal pass is pending separate review.

M46 implementation and regression Sources have passed independent leaf review.
Fresh original-system capture and independent native/literal audits passed for
30 modes, 32 configurations, 1,020 calls and 858 triples (2,574 canonical messages).
The audited fixture and reviewed numeric/encoder consumers are integrated.
Complete integration review now precedes one full normal/strict local pass.
Rust checks and all hosted/publication prerequisites remain pending; reference
proofs do not supply Rust acceptance.

Read [M46 delivery](M46_DELIVERY.md). Develop finite local/global rotational
odometry offsets over exact locally qualified M45 `e66c21e7` in the new isolated
worktree. M45 full normal and independent local audit passed; neither that
provisional result nor the M46 selection supplies acceptance. M1–M42 remain
accepted at `73e03b9f`; M43–M45 hosted/publication closeout remains pending after
snapshot setup failure. No retry or probe is released.

Light owns the Scene production/private test leaf, new public regression leaf,
example and feature guide. Messages owns new Server regression and native-peer
leaves plus the bounded native case design. Root owns shared registration,
qualification, approved old-negative dispositions, planning/status and serial
execution. SDF independently reviews the whole Source. Preserve all old native
fixtures and every unrelated assertion. Complete implementation, meaningful
regression Source and docs, batch review fixes, then one consolidated pass.
The actual native and literal audits passed before fixture insertion. Rust
qualification remains pending; no package/browser refresh is selected.

## Historical M45 pre-qualification checkpoint: M45-IMU-CUSTOM-WORLD

Read [M45 delivery](M45_DELIVERY.md). This integrated candidate uses exact locally
qualified a08f0b50, preserving all containment repairs; accepted Main remains 73e03b9f.
The prior Source lane 9a is preserved. M43/M44 exact hosted/official and publication
are pending after the fresh snapshot TLS/select setup failure. No retry is released.
Reviewed timing amendment 5d823a75 permits one provisional full LOCAL qualification
only after complete Source/integration/tree/runner review and serial Root release.
Actual accepted predecessor, exact hosted/official and Main/readbacks still govern
publication and acceptance. No original proof is relabelled or transferred.

The standalone original-component capture and native/literal DATA passed for 14 new
configurations and 84 calls. The exact fixture/provenance copies are inserted. Light
and Messages completed the two new private native consumer leaves; SDF reviewed
their complete Source. Root owns append-only cfg hooks and shared Source/docs,
complete integration review and serial release. No M45 Rust check has run. Preserve
every old fixture/test body, strict bound and actual failure; no placeholders.

M45 admits effective CUSTOM angles with explicit world parent while preserving
legacy initial-relative bits and named frame arithmetic. Its new development
example becomes the nineteenth finite CLI qualification input; M44's eighteen
archived examples and package bytes remain unchanged. M45 selects no new
package or browser refresh. Keep actual physical-force, lifecycle, canonical
wire, strict coverage and exact hosted checks before acceptance.

## Historical source preparation: M43-IMU-REFERENCE and M44-INSTALL

Read [M43/M44 delivery](M43_M44_DELIVERY.md). M41/M42 are accepted at
Main `73e03b9f` after exact hosted CI and independent official DATA. This is the
actual parent for the continuing wave. Source preparation overlapped closeout;
native capture, tests, builds and installation still require complete independent
source review and Root's serial release.

Light owns the private Scene `imu_reference.rs`, its private and public
regression leaves, the M43 example and feature guide. Messages owns the Server
`imu_reference_frames.rs`, transport peer and separate component-reference C++
leaves. Captured-value fixture and encoder replay follow actual independent
native/literal DATA, without placeholder expected values. Root owns shared
Scene admission/reset-test disposition, peer registration and retained-profile
requirements, packaging and its regressions/guides, and canonical integration.
SDF reviews complete batches and test intent independently.

The finite native case table is agreed before oracle authorship: 17 fresh
configurations and six prospective forced updates each, with direct WORLD
inputs and actual native sensor-axis setter values recorded separately. Named
references reject spherical metadata; CUSTOM preserves legacy bits/admission.
Required controls cover all named frames, actual motion, disabled orientation,
noise/covariance preservation, demand/pause/rate, reset/removal and canonical
shutdown. M44 requires fresh eighteen-example, three-executable distribution,
clean installation, force/feedback and default robot browser evidence. Neither
scope is accepted by source completion or by an earlier phase's evidence.

## Historical bounded task: M38-ODOM3D

Accepted parent: `6d2d53209174e3398b79909553e4fc5fd7fe05e8`.
Implement the noiseless 3D ground-truth odometry contract in
[M38_DELIVERY.md](M38_DELIVERY.md). Light owns Scene leaves/tests/example/guide;
Messages owns the Server canonical peer and scoped original-system native
helper/cases/fixture; Root owns shared configuration and registration, CLI/
profile/retention requirements, integration and records. SDF independently
reviews semantics and test integrity. Agree exact arithmetic, type seams and
finite native cases before runtime edits. The implementation and actual native
fixture are now integrated; the guide names concrete controls. Original-system
capture and independent native/literal DATA passed. Rust tests/lint and full
qualification have not run. Finish whole Source review before the consolidated
mandatory verification.

The older current-task descriptions below are historical checkpoints.

# Implementation work packets

Each packet is a bounded assignment. Split broad packets by the named system or
test family before implementation; do not give an agent “port all sensors” with
no acceptance boundary. IDs below are stable coordination labels, not GitHub
issue numbers. No task is implemented merely because it appears in this plan.

Every packet follows AGENTS.md and produces an evidence record containing owned
files, upstream test IDs, dependency decisions, code revision, exact check commands,
results, coverage, relevant benchmark data, reviewer, and unresolved limits.
The task author cannot independently retire tests or approve coverage exclusions.

## Historical atomic M21–M25 task checkpoint (superseded)

[M21_M25_DELIVERY.md](M21_M25_DELIVERY.md) supersedes serial intermediate-parent
qualification with one new complete candidate over accepted M20. Every per-phase
functional/native criterion, mandatory normal/strict/exact-hosted check and fresh
M25 distribution/install/four-example/browser/shutdown proof remains required.
Two preserved hosted LLVM SIGBUS failures have unknown cause. Aligning debug info
and adding bounded resource diagnostics does not establish a cause fix.
Root owns integration/shared planning/CI/publication; existing source and procedure
owners keep their narrow leases. Preserve all old trees and evidence. Complete
independent Source review before the consolidated verification, serialize heavy
work, publish actual results to the tracker and continue after acceptance.

### Historical M10-CREDIT contract (closed; preserve evidence)

The initial M10 candidates passed required checks, but actual browser acceptance
failed. The qualified diagnostic viewer confirmed event-queue overflow. This
bounded correction uses the existing browser bridge, not a new transport or
runtime. Root owns `crates/gz-sim-cli/src/web/socket.rs`, the new credit contract
and real-socket regression sources, their parent test-module declaration and
M10 documentation. The viewer owner implements the matching maintained Session
and PrimitiveBackend contract; a separate reviewer checks both complete batches.

Only lifecycle clients opting into publication credit gain the one-flight
normal-publication handshake. Existing no-credit protocols, the 64-event queue,
64-event drain, world request ordering and exact committed replies remain intact.
Ready parsing must work while a world reply is pending; same-connection reset
must preserve an already validated transport token. No simulation wait belongs
in this network backpressure path. See [the exact contract](M10_WORLD_LIFECYCLE.md).

New regression families cover strict credit JSON and token exhaustion, paused
and advancing native worlds, command-before-Ready, delayed committed replies,
reset-before-old-Ready, query negatives and reconnect isolation. Keep all retained
assertions. Complete implementation, regression source, docs and independent
source review before one consolidated required pass per affected repository.
This historical packet required actual stable browser spawn/remove/state/reset
and reconnect observations. They passed at the revisions in M10_ACCEPTANCE.md;
source review or CI alone never constituted acceptance. Preserve all earlier
failures and frozen trees; this section does not authorize requalification.

## Foundation and reference tasks

| ID | Depends on | Assignment | Exit evidence |
| --- | --- | --- | --- |
| REF-01 | None | Verify all main-branch baseline SHAs, dependency compatibility, licenses, build flags, native versions; create immutable reference environment | Baseline lock and reproducible build/run instructions; clean source hashes |
| REF-02 | REF-01 | Enumerate runtime tests across CTest/gtest/Ruby/Python/GPU/backend combinations; reconcile static inventory | Complete ledger schema and expanded entries; baseline results and blocked cases |
| REF-03 | REF-01 | Capture balanced robotics benchmark suite and hardware/environment | Raw samples, variance, accuracy baselines, proposed budgets ratified |
| PHY-00 | REF-01 | Record Avian/Rapier evaluation; enforce full-f64 gate and probe prioritized Rapier | Reproducible precision/capability evidence, exact versions/features, selected backend ADR; no invented performance conclusion |
| API-01 | REF-02 | Freeze minimal IDs/time/frames/errors, SDF resolver, message/transport and Fuel integration contracts | Contract fixtures; independent repos compile without Bevy; no reverse dependency |
| QLT-01 | REF-02 | Implement staged-tree pre-commit, profile matrix, CI, coverage accounting, ledger checks | Known-bad fixtures fail; exactly 95% fails; missing profile fails; no false success from empty code |
| CORE-01 | API-01, QLT-01 | Create minimal Cargo workspace, f64 values, stable IDs, simulation epochs and clock | Unit/property tests >95%; no-render dependency closure; documented toolchain/Bevy pairing |
| EXT-01 | Superseded by D26 | Retired external system-loader task; implement ACT-01 instead | Record explicit dispositions for loader-only tests; retained system behavior remains required |

## Independent repository tasks

| ID | Depends on | Assignment | Exit evidence |
| --- | --- | --- | --- |
| MSG-01 | REF-01, API-01 | D29: preserve canonical proto definitions, imports/options, tags/defaults and notices; remove the repository runtime after consumer migration | Schema hashes/import closure, standard protoc validation and consumer-owned generated binding checks |
| MSG-02 | Superseded by D29 | Stop custom runtime/reflection/conversions/CLI/codec parity and optimization | Explicit dispositions; retain consumer schema/wire semantics; no library-completion claim |
| SDF-01 | REF-02, API-01 | XML/schema infrastructure and minimal validated semantic world/model/link/joint/sensor | Includes/frames/defaults/error cases and C++ differential tests |
| SDF-02 | SDF-01 | Complete version conversions, nested/merge/frame/inertia/import/export semantics | Full retained sdformat ledger, fuzzing and large-model benchmarks |
| NET-01 | Superseded by D28 | Stop gz-transport-rs and ZeroMQ protocol implementation | Preserve historical evidence; remove consumer dependency through ZEN-01 |
| NET-02 | Superseded by D28 | Stop standalone transport runtime, parity and CLI work | Retained simulator networking/logging requirements map to focused Zenoh consumer tasks |
| ZEN-01 | MSG-01, API-01 | In gz-sim-rs, use upstream Zenoh directly; replace legacy transport and packaged Messages dependencies | Pinned Zenoh/proto/codegen inputs; real C++ Zenoh pub/sub/query/reply; bounded queues, reset/removal/shutdown, schema fidelity, strict owned coverage and equal-work measurements |
| FUEL-01 | API-01; Fuel owner readiness | Consume existing Rust API, offline cache/resource identity, cancel/error contract | Local fixture integration; pinned owner-provided revision; no reimplementation |

SDF, Fuel and schema maintainers own their repository tasks. ZEN-01 belongs to
gz-sim-rs; it does not create a transport successor. gz-sim-rs owns acceptance at the
integration boundary. P0 contract coordination can proceed before any producer
is complete. QLT-01's policy must be applied in each independent repository.

## Runtime and physics tasks

| ID | Depends on | Assignment | Exit evidence |
| --- | --- | --- | --- |
| CORE-02 | CORE-01 | Bevy schedules, world ownership, spawn/remove transactions, pause/step/reset | Priority/load-order, deferred-command, timestamp, epoch, multiworld isolation tests |
| ACT-01 | CORE-02, LOAD-01 | Built-in system demand from loaded world/models; activate/retire schedules and owned resources on structural lifecycle transitions | Absent-system zero invocation/allocation/worker/endpoint controls; last-consumer teardown; dependency/shared-consumer behavior; reactivation/reset/multiworld and equal-work CPU/memory evidence |
| PHY-01 | CORE-01, PHY-00 | Capability API, normalized construction/command/state/query contracts | Tested unsupported-feature diagnostics; no template-framework port |
| PHY-02 | PHY-01 | TPE behavior port using reusable geometry | Upstream TPE motion/contact/lifecycle tests and benchmark |
| PHY-03 | — | Cancelled by owner D33: DART product backend | Historical evidence retained; no further implementation or parity requirement |
| PHY-04 | — | Cancelled by owner D33: MuJoCo product backend | Historical evidence retained; no further implementation or parity requirement |
| PHY-05 | PHY-00, PHY-01, CORE-02 | Built-in Rust engine adapter and explicit stepping/precision | Capability probes, accuracy tests, sync overhead and deterministic-profile evidence |
| SENSOR-01 | CORE-02, PHY-01 | Sensor scheduler, streams/seeds, shared models, IMU first | Rate/pause/reset/noise/frame tests and timestamp correctness |
| IO-01 | CORE-02, MSG-01, ZEN-01 | Clock/pose publication, commands/services and bounded transport integration | Actual C++ Zenoh client interoperability; ordering/backpressure/shutdown cases |
| LOAD-01 | SDF-01, FUEL-01, CORE-02 | Validated semantic scene to ECS/backend construction; local/offline resources | Original world fixtures, failure atomicity, frame and ID checks |
| SLICE-01 | LOAD-01, PHY-02, PHY-05, SENSOR-01, IO-01 | First complete exact-step SDF world | P2 report with C++ comparison, >95% code coverage, performance data and remaining scope |

D33 cancels PHY-03 and PHY-04. PHY-05 (Rapier f64) and PHY-02 (TPE) remain;
no active task depends on completing a retired adapter.
Temporary SDF bridges require explicit removal tasks. Existing ZeroMQ/runtime
consumer pins remain historical transition inputs until ZEN-01 replaces them.

### Active bounded continuation

Root owns the LOAD-01/IO-01 world Light pose follow-up: Scene child construction,
Server hierarchy validation/publication, renderer refusal and lifecycle/real C++
peer tests. It depends on accepted SDF `13adde94`, existing pose ownership and
Zenoh codegen contracts. Native reference source, commands and library hashes are
checked in; [WORLD_LIGHT_POSES.md](WORLD_LIGHT_POSES.md) records prior-reviewed
assertion transitions and exact remaining qualification. This does not advance
B03, SDF radiometry, original-system completion or performance acceptance.

## Assets, rendering, and complete sensors

| ID | Depends on | Assignment | Exit evidence |
| --- | --- | --- | --- |
| ASSET-01 | LOAD-01 | URI policy, decoded cache, mesh/material/animation loaders | Collada/STL/OBJ/glTF and relative-resource fixtures; hashes/provenance |
| ASSET-02 | ASSET-01 | Terrain/DEM, heightmaps, geospatial/environmental data | CRS/origin/nodata/scale and sensor sampling fixtures |
| RENDER-01 | CORE-02, ASSET-01 | Bevy offscreen scene extraction, f64/frame/origin conversion | No-window GPU test; large-coordinate transforms; scene lifecycle and readback cancellation |
| RENDER-02 | RENDER-01, SENSOR-01 | RGB/depth/RGBD, calibration, distortion, wide-angle | Analytic projection/range tests, image fixtures, no hidden temporal postprocessing |
| RENDER-03 | RENDER-02 | Segmentation, bounding boxes, thermal and visual effects needed by retained features | Label/geometry/thermal checks and mapped upstream assertions |
| SENSOR-02 | SENSOR-01 | Force/torque, pressure/speed, altimeter, magnetic, NavSat/logical/contact | Model/noise/units/frame tests and backend capability errors |
| SENSOR-03 | RENDER-01, PHY-01 | CPU/GPU lidar and collision-versus-visual query semantics | Range/intensity/clipping fixtures and per-sample acquisition timestamps |
| SENSOR-04 | SENSOR-02, ASSET-02 | DVL, environmental and remaining sensor models | Complete sensor ledger; deterministic environmental sampling and error behavior |
| SENSOR-05 | RENDER-03, SENSOR-03, SENSOR-04 | Multi-sensor scheduling, overload, lockstep, cancellation | Exact sample counts, bounded buffers, reset epochs, CPU/GPU coverage and soak |

## Simulator system families

`planning/system-migration.json` assigns every one of the 78 inspected system
directories to a work family. The assignment is provisional organization; all
entries remain `not_migrated`. For each system, enumerate SDF parameters, default
behavior, topics/services, components/outputs, backend requirements, reset behavior,
fixtures, and tests before converting it.

| Family | Main dependencies | Acceptance focus |
| --- | --- | --- |
| SYS-CONTROL | SLICE-01, physics joints | Drive/controller commands, limits, odometry, actuation timing, reset |
| SYS-DYNAMICS | Physics forces/contacts, residual math | Aero/hydrodynamics, buoyancy, propulsion, slip, energy and battery behavior |
| SYS-SENSOR | Sensor packets | Sensor registration/configuration, topics, frames, labels and timing |
| SYS-WORLD | CORE-02, IO-01, ASSET-01 | Commands, scene/pose/state, attachment, lifecycle, labels and world services |
| SYS-COMMS | IO-01, ZEN-01 | Acoustic/RF/perfect communications, endpoint and triggered publishing semantics |
| SYS-MEDIA | RENDER-03, ZEN-01, ASSET-01 | Recording, replay, exporting, effects and scene assets; no GUI dependency |
| SYS-EXTENSION | API-01, ACT-01 | Retained external-language workflows and lifecycle mapping; no dynamic simulation system loader |

Family completion requires all its directory entries and associated tests, not
just one representative implementation. Split each family into individual system
or tightly coupled system packets for independent implementation/review.

## Non-system features and release tasks

| ID | Depends on | Assignment | Exit evidence |
| --- | --- | --- | --- |
| WORLD-01 | CORE-02, IO-01 | Server configuration, world services, entity factory, assets, multiworld lifecycle | Public API/service inventory mapped; concurrent lifecycle tests |
| WORLD-02 | WORLD-01, SYS-WORLD, ZEN-01 | Levels, performers, distributed stepping/state and resource behavior | Baseline distributed/levels tests; partition/disconnect/recovery and exact-step evidence |
| LOG-01 | ZEN-01, IO-01, SYS-MEDIA | State and transport recording/replay, format migration | Existing logs readable, ordering/time/seek/reset and output fidelity tests |
| SCRIPT-01 | API-01, WORLD-01 | Inventory Python workflows; choose focused bindings and migration path | Retained Python tests/workflows; no accidental GIL on numerical hot paths |
| CLI-01 | IO-01, MSG-01, ZEN-01, SDF-02 | CLI grammar, discovery/dispatch, version/help, package ownership | Retained simulator/SDF/Fuel command assertions ported; no standalone Messages/transport CLI |
| GUI-API-01 | WORLD-01, RENDER-01 | External GUI scene/control/asset/sensor protocol and version negotiation | Separate minimal protocol client tests; snapshot/delta resync; no GUI implementation |
| MATH-01 | REF-02; domain demand | Audit every math header; reuse or implement documented semantic gap | Complete reuse map, exact tests, no redundant generic math library |
| PERF-01 | REF-03, SLICE-01 onward | Profile and optimize measured bottlenecks continuously | Equal-work before/after evidence; representative release targets met |
| PKG-01 | CLI-01, all backends | Linux packages, native dependency discovery, feature bundles and install layout | Clean-machine install/run; no gz binary conflicts; reproducible versions |
| QUAL-01 | All retained scope | Full parity/coverage/performance/lifecycle/release matrix | P7 acceptance report; no unrun required cases or unexplained exclusions |

MATH-01 is incremental: do not build an unused port of the entire math library
before a simulator slice needs it. Requirements for public standalone math behavior
remain tracked in the ledger even when not used by the first slice.

## Assignment template

```text
Task ID and concrete behavior:
Prerequisites and current contract versions:
Owned files/modules and shared interfaces affected:
Upstream SHA, source, test IDs, and fixture hashes:
Reuse decision and any missing library semantics:
Implementation and failure/lifecycle cases:
Required configurations and exact check commands:
Performance probe and accuracy budget, if relevant:
Evidence artifacts and reviewer:
Remaining blockers and next bounded task:
```

Keep worktree/file ownership explicit when several contributors work at once.
Integrate shared interfaces before dependent implementations. An agent may not
change a producer contract solely to make its own consumer tests easier.

## Historical cancelled continuation (D33): free-root serial three-body DART

Root owns a bounded LOAD-01/PHY-03 consumer follow-up in `joints.rs` and new
Scene tests. The accepted backend already supports a contact-free free root with
two serial revolute children. Admit only that topology, preserve the existing
world-rooted two-link case, construct constraints in parent-first order and keep
public joint declaration identities. Retain branch, cycle, world-rooted
three-link, larger-tree, limits and other-backend refusals. Tests must cover
reversed declarations, actual backend comparison, loaded reset and removal. No
old refusal assertion changes before independent disposition review. No new
backend contact admission, B03, multiple collisions or native SDF parity claim.
Implementation and test-code findings are batched in this candidate; final source
review and consolidated qualification are pending. See
[SCENE_FREE_THREE_BODY.md](SCENE_FREE_THREE_BODY.md).

### Cancelled by D33 — PHY-03 / SLICE-01: bounded DART compound collisions (historical)

Root owns Scene loading and regression controls; the physics owner owns the
existing DART adapter and concrete shared physics contracts. Work is isolated
from accepted Main. Reuse pinned DART ShapeNodes on one BodyNode, existing shape
validation, resolved explicit inertia, transaction/reset machinery and numerical
bounds. Admit one to three primitive shapes with link-local transforms in DART;
keep the centered-COM restriction and all other backend refusals. Validate every
collision's geometry, surface and pose and retain each child's density metadata.
One body/ID represents a link; collision entities keep their declaration IDs.

Complete implementation, regression code, native comparison and independent
source review before one consolidated mandatory verification pass. Meaningful
controls cover final-shape refusal, local bounds, native body/shape semantics,
loaded reset/removal and unchanged other-engine refusals. B03 still needs offset
COM and full trajectory/equal-work evidence; this task does not accept it.

### Cancelled by D33 — PHY-03 / SLICE-01: explicit offset COM for DART compounds (historical)

This follow-up is isolated from the qualifying centered-COM feature. The physics
owner extends the existing explicit-inertia COM, origin-conditioning and velocity
semantics to every local primitive; Root owns Scene integration. Scene admits
resolved nonzero COM only for DART solid links, including the existing single
collider path. Other engines and planes keep their prior refusal. No new solver,
aggregate inertia, dependency, numerical threshold or runtime system is added.

Complete source, regression code, native observer source and independent review
before verification, and wait for the parent feature's acceptance. Native origin
velocity and COM velocity must be distinguished explicitly. Preserve old tests;
propose exact same-input stronger-positive transitions for independent review
before any fold. B03 loading, full native trajectories and equal-work evidence
remain separate acceptance requirements; do not infer them from this guard.

### Cancelled by D33 — PHY-03 / SLICE-01: atomic two-edge serial construction (historical)

The offset-COM prerequisite is accepted at `e55356c8`. This next bounded feature
adds one cold DART operation for three isolated dynamic free bodies and two
serial revolutes. Candidate preparation uses mature native skeleton cloning;
all final contact, velocity, grid and conditioning guards remain. Complete
readback/metadata precede the live swap and two-ID commit. Reset retains only
accepted pair grouping; partial removal must preserve the existing paths.
Root owns Scene integration and declaration identity. Independent source review
approved the exact B03 construction/reset transition, not its execution or
acceptance. Actual native B03 observations are available, while the new direct
wrench/contact/reset reference has one successful reviewed-source capture,
with independent raw/source/library audit passed. Finish all
source and data review before one consolidated mandatory gate; performance and
general topology/contact support remain separate.

### Historical cancelled adapter continuation (D33) — SDF-02 / PHY-03: adopt the checked radian constructor correction

Root owns the isolated `work/producer-euler-adoption` consumer batch. It retains
the independently reviewed child-frame serial construction and fresh-reference
changes from the failed 361-second qualification without editing that attempt's
tree or observations. The producer's native radian-Euler constructor difference
is confirmed by source; its role in B03 divergence remains unproven.

Owned integration paths are the dependency revision and lock source,
`sdfb246_admission.rs`, and adoption/handoff documentation. The seven supplemental
inputs retain their order and URI. Omitted density and an explicit identity
collision pose gain reviewed positive physical, metadata and lifecycle controls;
the other five producer negatives and manual-density policy remain unchanged.
No DTO, backend admission, system scheduling or transport rewrite is required.

The corrected producer `c94da539` passed its mandatory local gate, exact hosted
run `41417270384` and independent official audit before public Main publication.
Only then did this candidate change the manifest revision and lock source;
accepted simulator Main remains on `13adde94`. Complete independent review of
the combined consumer source before one consolidated mandatory verification pass. Retain all fresh B03 fields,
ticks and `1e-12` bounds, existing native and real C++ Zenoh controls, strict
coverage and exact hosted qualification. Neither producer acceptance nor this
source migration completes B03 or equal-work performance acceptance.

### Historical cancelled adapter continuation (D33) — SDF-02 / PHY-03: adopt native joint semantic-pose evaluation

Root owns `work/producer-joint-pose-adoption`, preserving the failed constructor
adoption source and observations. Owned additions are the minimal producer
revision/lock update to accepted `f0d05146`, the Scene child-frame query selection,
and adoption/handoff documentation. The producer passed exact hosted run
`41438358157` and independent official audit before publication. Complete source
review, then one consolidated mandatory simulator gate. Preserve every fresh B03
field, tick and `1e-12` bound, existing guards and strict coverage. Real C++ B03
interop follows accepted motion; performance remains a separate unmatched scope.

The first joint-pose consumer gate (`ad718fbf`) passed strict B03 motion but failed
at a later serial lifecycle identity helper after 367 seconds. Root's
`work/serial-public-identities` correction owns only that helper and factual docs,
retaining the failed source/evidence and every lifecycle assertion. Independently
review the complete correction before one affected mandatory rerun; no separate
preliminary test or lint is required.

The subsequent `f4db5841` gate passed serial lifecycle but failed at the two
analogous B03 world-light inventory loops. Root's `work/b03-public-identities`
correction batches both loops with the same strict public-identity helper and
source review of other new tests for this class. All retained assertions remain;
finish review before one affected mandatory pass, without preliminary checks.

### IO-01 / PHY-03: Gazebo C++ B03 interoperability

Root owns the next source slice on accepted Main `8ebb02db` (exact hosted
`41447340434`, independent official audit passed). Owned files are server
`tests/native.rs`, `tests/clock_client.cc`, `docs/B03_NATIVE_INTEROP.md` and these
handoff/task updates. The external Gazebo C++ peer must receive actual six-phase
clock/local-pose snapshots through control/reset, reconstruct body world poses
with maintained native math and compare the accepted fresh reference at unchanged
bounds. Retain all existing peer modes, assertions, new file-backed diagnostics,
strict coverage and pinned SDK verification. Upstream Rust Zenoh is used directly
and unmodified; this is interoperability testing, not a C++ transport port.
Complete final source review before one consolidated local gate, then exact
hosted qualification and independent official audit before acceptance.

### REF-03: configured physics-only B03 comparison

Root owns `work/b03-physics-benchmark` on accepted `43cf8e69`. The owned slice is
one Rust Scene example, one public native physics actor/reference, one concrete
benchmark driver and its protocol controls, and benchmark/handoff/task docs.
It excludes Server/transport/IO and keeps earlier contextual actors unchanged.
Explicit unlimited per-pair contacts match the Rust plain-ODE selection without
changing product defaults. Bind source-established settings honestly; require
actual common DART/ODE libraries, full physical ownership and all 16200 values
across 100 frames at `1e-12` before any timing. Report original-default compatibility
separately; full-Server equal work remains open. Complete Source review before
one consolidated build/protocol/correctness/timing qualification and required
normal hook/hosted checks. These checks and independent official audit passed;
baseline and CI correction `e829be51` are accepted after exact hosted `41481267132`.

The configured local batch and independent data audit passed full100 correctness;
its measured window shows Rust 2.043246 times slower than native. Actual paired
observations/build/maps/timing proof is retained in the compact reference archive
and measurement summary. Required local, hosted and independent official
qualification is complete. No additional timing or unchanged successful
protocol/native build replay is required.

### Historical cancelled adapter optimization (D33) — PERF-01: per-pass articulated contact factorization

Root owns integration in `work/contact-factorization`; the physics owner supplied
`joint_state.hh`, `bridge.cc`, appended static-contact regression controls and
[DART_CONTACT_FACTORIZATION.md](DART_CONTACT_FACTORIZATION.md). The candidate
reuses validation and LLT factorization only within one immutable contact query
pass, keyed by skeleton. No persistent state, numerical threshold, response
expression or supported topology changes. Existing test assertions, fixtures,
baseline measurement summary and observation archive remain unchanged.

Production and regression source review is complete. Root updated the benchmark's
source-established bridge binding and documented the historical baseline boundary;
these changes passed independent source review. The first candidate gate failed on the historical native header binding before
replay compilation; three new regressions passed, later checks and final coverage
remain unrun. The correction preserves the exact original oracle and header in
an explicit output-only replay projection, with source/dependency rejection
controls. Baseline and CI correction `e829be51` are accepted after exact hosted
run `41481267132` and independent official audit, and that parent is integrated.
Complete independent correction review before the affected required gate.
Only after correctness passes may a newly built, source-bound actor enter one
reviewed equal-work comparison. No measured hotspot or speedup is claimed yet.

The REF-03 configured baseline is now accepted at `e829be51`: complete local
checks, exact hosted `41481267132` and independent official audit passed. It
retains 924 headless, 546 renderer and 249 tooling checks. The accepted immutable archive reports the slower Rust result without relabeling
failed snapshot attempts. Broader P0 and full-Server performance remain open.

### SDF-02 / LOAD-01: accepted primitive inertia consumer adoption

Root owns `work/sdf-capsule-inertia-adoption`, based on reviewed simulator `f136e821`.
Owned files are Cargo.toml/Cargo.lock (exact accepted producer pin only), the new
Scene primitive-inertia regression and selected native fixture, this task/handoff
entry and [SDF_PRIMITIVE_INERTIA_ADOPTION.md](SDF_PRIMITIVE_INERTIA_ADOPTION.md).
Adopt only producer `a44bf8be`: centered cylinders/capsules and its earlier bounded
posed box/sphere support. Do not implicitly adopt the later translation candidate.
Retain all runtime/backend admission and density semantics; check inherited native
mass/tensor and four-backend force/reset/removal behavior without changing old tests.
Complete independent source review before one required gate. Parent `f136e821`
is accepted; coordinate actual disk usage with the running renderer gate. No compiler, tests, lint or native capture has run.

This integration also publishes the independently reviewed contact-factorization
measurement appendix (`reference/contact_physics_measurement.json`, its separate
141-member observation archive and `docs/CONTACT_PHYSICS_MEASUREMENT.md`). The
measured simulator/producer identities remain `f136e821`/`f0d05146`, distinct from
the new consumer pin. Original baseline evidence stays immutable. Both source
batches are complete before the same required consumer integration gate; no new
or repeated timing batch is implied.

### RENDER-02: bounded programmatic metric depth (qualification correction)

The renderer owner has completed calibrated 64x64 box depth readback using Bevy's
actual stored depth texture and projection inverse. Root integrates accepted
consumer parent `c5dd02c0` and coordinator documentation; executable/test payloads
remain the reviewed renderer files. The first full gate's 549 renderer passes
include all three new depth tests, but regions 1009/1066 failed the strict
per-crate threshold. A reviewed append-only lifecycle/admission/completion-error
test batch preserves production code, old assertions and numerical bounds.
Complete this final source batch before one affected normal gate, exact hosted
qualification and independent official audit. No corrected result is assumed.
Near-plane intersections and full loaded/native depth sensor behavior remain open.
