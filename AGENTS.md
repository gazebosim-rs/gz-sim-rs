# Current delivery: Halyard child 002 — mesh and plane camera sensing

The owner authorized continuing [milestone 3](https://halyard-ai.com/natekoenig/GazeboRS/milestones/3)
on 2026-12-31, with **one PR for the whole child** (issues 23, 24 and 28).
PRs 107 and 108 are already merged into Main; preserve that implementation.
Close the remaining independent geometry/occlusion and reset/worker-shutdown
acceptance gaps through the existing loader, worker and canonical image topics.
See [the child contract](docs/MESH_PLANE_CAMERA_RELEASE.md).

This candidate is stacked on baseline PR124 at `a8474523b0339201da53aafcacc3ddc6def56c4e`.
The owner approved the first child's browser exception on 2026-12-31: browser
qualification is WAIVED BY OWNER and UNVERIFIED for H1 only. Original blocked
attempts remain unchanged. Both children will ship together as v2.7.0 after
normal integration, required checks and release admission; neither is accepted yet.
The integration preserves Main OBJ materials and Collada support at `6b7b70f9`.
H2's installed RGBD geometry/reset/shutdown proof is separate from browser proof. Keep PR124 and its
frozen evidence unchanged. Integrate and publish only through the normal Main
route after dependencies and all applicable gates clear. Do not transfer an old
browser waiver. Tests and lint run after the complete implementation, regression,
documentation and independent source-review batch. Reuse eligible evidence and
warm caches; preserve Fuel, pending trees, original evidence and the live demo.

## Historical delivery records

# Current delivery: Halyard support baseline / v2.7.0

The owner authorized [Halyard milestone 2](https://halyard-ai.com/natekoenig/GazeboRS/milestones/2)
through completion and shipment on 2026-12-30. Read the [current source matrix](docs/PORT_BASELINE.md)
and [release contract](docs/PORT_BASELINE_RELEASE.md). This bounded batch updates documentation,
traceability and release identity; it does not select later product feature work.
Halyard is the current planning destination. All earlier current/in-progress
headings below are historical checkpoints and cannot select obsolete work.
Preserve existing implementation, normal hooks, strict coverage, exact hosted
checks and independent audits. Reuse valid evidence and compatible caches only
where maintained procedures allow it. No historical browser waiver transfers.
Preserve Fuel, the live demo, pending worktrees and original verification evidence.

## Historical record and continuing architecture constraints

# Current delivery: v2.6.0 repeatable warehouse operations (R36–R38)

The owner authorized completing this release on 2026-12-24, based on published
Main `74ca0c844ee28ef770108a28c8a1204d6391d651`. Deliver bounded job queues,
physical outbound and return deliveries, fair crossing reservations and complete
shift recordings with deterministic reset. See docs/R36_SHIFT_RELEASE.md.
Preserve all existing workflows, walking, Fuel, frozen evidence and the live demo.
Finish implementation, regression source, documentation and independent review
before consolidated verification. Reuse valid evidence and warm compiler caches;
retain hooks, strict coverage, hosted CI, independent audits and installed proof.
Browser proof is required; v2.5's exception does not transfer. Publish only after
Main integration and maintained release admission. Report inclusive elapsed time
and actual cache conditions; 45 minutes is a performance goal, not a waived gate.

# Current delivery: v2.5.0 coordinated warehouse traffic (R33–R35)

The owner authorized this release through completion on 2026-12-24. Base Main
is `5a096583acc043b3018d27e8258c1e20a4dcb618`, the published v2.4.0 release.
R33 adds two robots sharing a predefined conflict zone with deterministic
reservation and yielding. R34 adds temporary-obstacle recovery and bounded
permanent-blockage outcomes. R35 records coordination and measured separation,
with complete reset and exact same-build replay comparison.

Preserve existing navigation, walking, Fuel, pending trees and the persistent
demo. Scope excludes general planning, SLAM, arbitrary fleets and physical
payload reaction forces. Use actual DiffDrive motion, odometry and lidar.
Finish implementation, regressions, documentation and independent review before
consolidated checks. Reuse eligible evidence and warm caches; preserve strict
coverage, hooks, exact hosted CI, audits and installed application proof.
Browser proof remains required unless the owner explicitly waives it for v2.5.0;
no prior waiver transfers. Integrate into authoritative Main before tagging and
pass trusted-Main release admission before publication. Report elapsed time,
including failed attempts and waits. The 45-minute verification target is a goal.

# Current delivery: v2.4.0 warehouse navigation (R30–R32)

The owner authorized this release through completion on 2026-12-23. Base Main is
`7e674f7ee75bd71e49fcc2cb6c9eaef778bf909e`, the shipped v2.3.0 warehouse release.
Preserve integrated payload/walking work, Fuel, the live demo and pending trees.

R30 adds bounded waypoint routes with turns, configured pickup/drop-off points,
arrival tolerances and mission timeouts. R31 adds lidar-based temporary-obstacle
stops and resumption on a fresh clear scan, with a bounded permanent-blockage
outcome. R32 adds clear/temporary/permanent scenarios, exact same-build reset
comparison, first-field diagnostics and mission visibility in recorded archives.
Use actual DiffDrive dynamics, odometry and lidar. Cargo remains kinematic;
no general path planning, SLAM, ROS/Nav2, physical lifting or payload reaction
forces are claimed. Additional walking development is outside this release.

Bound CI efficiency changes to measured serialization in authenticated coverage
object decoding. Retain every producer, RAW input, coverage threshold and audit.
Complete implementation, regression source, documentation and independent review
before one consolidated verification cycle; batch actual failures before affected
reruns. Reuse eligible evidence and warm compiler storage. Require normal hooks,
strict coverage, exact hosted/downstream checks, independent local/official audits,
fresh installed scenarios and browser proof unless explicitly waived for v2.4.0.
The v2.3.0 browser waiver does not transfer. Integrate into authoritative Main
before tagging and pass trusted-Main release admission before publication.
Report inclusive timing including failures and waits; 45 minutes is a goal.

# Owner guidance: releases must be integrated into Main (2026-12-23)

Before every source release, require the target commit to be an ancestor of live
canonical origin/main, matching tagged workspace version, and exact successful
tagged downstream qualification. Run `python3 scripts/release_guard.py --tag TAG
--downstream-run RUN_ID` from trusted Main; local Main refs are insufficient.
This admission does not replace exact simulator qualification (including only
maintained eligible reuse), independent local/official audits, normal hooks or
reviewed publication. Follow docs/RELEASE_POLICY.md and the installed server
rulesets; never publish directly from an unintegrated review candidate. Preserve
existing immutable tags. Do not claim these controls resist intentional changes
by administrators or authorized workflow editors.

# Current delivery: R26 / v2.2.0 wheeled workflow

The owner approved completing v2.2.0: drive, sense, reset and replay. Build on
accepted Main `60dacb3ee13342fed8d068ec50fb95df59d5826a`, preserving its eleven-step
walking work and the immutable v2.1.0 source tag. Implement one differential-drive
course with lidar-triggered braking, observable odometry, reset repeatability,
recorded sensor observations and gzweb playback, plus documented live controls.
Bound verification-efficiency work to evidence-backed renderer cache retention;
retain every test, coverage threshold, audit and normal publication gate.

Complete implementation, regression source, documentation and independent review
before one consolidated verification cycle. Reuse eligible evidence and warm
caches; do not relabel prior-source results. Forty-five minutes is a performance
goal. Include setup, waits, failed attempts and reporting in honest elapsed time.
Use existing check/audit/publication procedures. Preserve Fuel, the live demo,
frozen and pending worktrees, compiler products and original evidence. Do not
stop or restart the owner's persistent demo. See docs/R26_WHEELED_RELEASE.md and
workspace WORK_LOG.md for current scope and actual progress. Historical records
below remain historical, not current blockers.

# R25 Main integration and phase closeout

The v2.1.0 source release is published at `7b0e8dbe466c72d4fcff293dd973a468aa41741a`.
This bounded closeout integrates that qualified source with Main
`6e4c42e0318ff6a4a8e340b3e1f55dc0f6483cc3`, preserving its newer longer-walking
implementation, regressions and measurement artifacts unchanged. The release tag
and original evidence remain immutable; no new release tag is selected.

Finish independent review of the combined source before required verification.
Reuse eligible exact evidence and the warm compiler cache; the new combined
product tree needs its own required qualification. Complete local and official
independent audits, exact hosted checks, normal Main publication and actual Main
reuse/downstream proof before marking R25 accepted. The 45-minute target remains
a performance goal. Record elapsed time including integration, waits and retries.
Preserve Fuel, the persistent demo, pending worktrees and all original evidence.
Workspace WORK_LOG.md records actual results; historical checkpoints follow.

# R25 release integration on current Main

The release candidate includes Main `a363705f36caf9b39cfcde1c3db6f50641ed34e3`:
DiffDrive servos, zero-torsion surface admission, opt-in Fuel model downloads and
the accepted sixty-minute CI policy. Preserve those changes together with R25
and the walking release. Current aggregate/recovery proof windows follow that
accepted Main policy; original failed runs remain failed and consumed recovery
approvals are not renewed. Forty-five minutes remains a performance goal, not
an aggregate delivery deadline.

The prior exact `70ffe149` hosted run passed twelve producers and core coverage;
one producer failed downloading its build cache before tests, blocking renderer
aggregation. The correction allows ten-minute simulator cache restoration inside
the same sixty-minute job budget, with the one-minute segment guard unchanged.
The new dependency inputs require a separate compiler-cache namespace. Preserve
the old cache and evidence; copied compiler products are acceleration only.
Complete integration, regressions, documentation and independent Source review
before consolidated verification, final audits and source v2.1.0 publication.
See workspace WORK_LOG.md for actual operations. Historical checkpoints follow.

# R25 release blocker: current CI capacity

The first combined hosted run at `092b9074` failed on cold-build deadlines;
local normal, independent local audit and downstream checks passed at that exact
source. The release remains unaccepted. Correct current per-job watchdogs and
downstream cache churn as a bounded batch, preserving historical recovery limits
and every test/coverage gate. The original frozen candidate and evidence remain
unchanged. Complete independent Source review before consolidated verification.
See the R25 contract and workspace WORK_LOG.md for actual operations and results.

# Current delivery: R25 early syntax admission and next release

R24 is accepted at Main `3870c87848175a87d776c79b403650a0ae282647`.
The owner authorized completing the next release with R25: reject malformed owned
Python at the start of the existing final verification cycle, before expensive
Cargo/test/coverage work. Check exact staged/exported bytes, retain all existing
gates and six staged-reuse regression suites, and do not broaden historical
reuse permissions. See [the R25 contract](docs/R25_EARLY_SYNTAX.md). Complete implementation,
regressions, documentation and independent Source review before final checks.
Integrate the separately owned walking release from actual reviewed evidence;
do not mutate or duplicate active frozen qualification. Reuse eligible evidence,
finish applicable package/install/application proof and normal publication, and
report inclusive time honestly. Preserve Fuel, the live demo and all evidence.
Workspace WORK_LOG.md records current operations; historical checkpoints follow.

# Current delivery: R24 workload-group placement

R23 is accepted at Main `4786de48b6f2be17c7b5357f210ee7eef8b25ea6`. R24 applies fixed
per-group permutations after the unchanged cost-based CI assignment: CLI keeps
its labels, primary rotates nonzero labels once, and scene rotates them twice.
Keep shard zero, every whole test unit, its identity and order, all assertions,
process limits, coverage and evidence unchanged. This spreads the longest group
units across different runners without adding work or CPU slots.
See [the R24 contract](docs/R24_GROUP_PLACEMENT.md). Complete implementation, regression
source, documentation and independent review before one consolidated required
verification cycle. Reuse warm caches and valid evidence; retain hooks, strict
coverage, hosted CI, independent audits and exact Main reuse/downstream proof.
Report actual inclusive time and measured changes, including regressions; the
placement estimates do not promise a wall-time speedup. Preserve Fuel, the live
demo, pending/frozen trees and original evidence. No new package or tag is selected.
Workspace WORK_LOG.md records current results. Historical checkpoints follow.

# Current delivery: R23 pressure workload balancing; R24 follows

R22 is accepted at Main `85edf3b56c74d6725653427cc2779a3ac3cbbb4b`. The owner authorized
work through R24 without stopping. R23 partitions the unchanged pressure matrix
into nine explicit friction/load cells under the existing two process slots.
Retain all 27 physical scenarios, cold/reset comparisons, assertions and evidence;
keep CPU leases until the worker batch retires. See [the R23 contract](docs/R23_PRESSURE_CELLS.md).
Finish implementation, regressions, documentation and independent source review
before one consolidated verification cycle. Reuse valid evidence and warm caches;
retain hooks, strict coverage, hosted CI, independent audits and Main reuse proof.
Measure actual timing, including all waits and publication. After R23 acceptance,
select R24 from measured remaining work and complete it under the same gates.
Preserve Fuel, the live demo, pending/frozen trees and original evidence. No new
tag or package is selected. Workspace WORK_LOG.md records current results.

# Current delivery: R22 bounded streaming object decode

R21 is accepted at Main `a7cfec412961250caccdc4aa7dc31ca506b8b263`.
R22 removes the intermediate expanded-tar write/read while preserving every
archive/member/object proof and process/resource guard. R21 measured decode at
219.309 seconds of the core verifier's 435 seconds, with one archive per profile.
See [the R22 contract](docs/R22_STREAMING_OBJECT_DECODE.md). Finish implementation, regressions,
documentation and independent review before one consolidated required cycle.
Reuse valid checks and warm caches; report actual stage changes and inclusive
elapsed time without assuming a speedup. Keep all gates and Main reuse proof.
Preserve Fuel, the live demo, frozen/pending trees and evidence. No new package
or tag. Workspace WORK_LOG.md records actual checkpoints; history follows.

# Current delivery: R21 measured CI finalization stages

R20 is accepted at Main `cb1291eba6e57b4ff2752132cb298e639ba3c5ae`.
Independent retained-evidence review corrected the initial concurrency proposal:
R19/R20 selected one archive per profile, not four. R21 adds bounded fixed-label
timing to existing finalization logs so the next optimization targets measured
work. See [the R21 contract](docs/R21_AGGREGATION_TIMING.md). No speculative concurrency or
speedup claim. Complete implementation, regressions, docs and independent review
before one consolidated required verification cycle; reuse valid evidence and
warm caches. Retain all hooks, coverage, proof, resource, audit and publication
gates. Report inclusive timing; preserve Fuel, the persistent demo, pending/frozen
trees and original evidence. No new package/tag. WORK_LOG.md records checkpoints.
Historical delivery records follow.

# Current delivery: R20 actionable bounded CI authentication

R19 is accepted at Main `839a6cd807f9947660d66f5df082437e9364fe09`. R20 adds sanitized
API authentication diagnostics and narrowly bounded transient-failure handling
under the existing deadlines; invalid identity/proof stays fail-closed.
See [the R20 contract](docs/R20_CI_AUTHENTICATION.md). Finish implementation, regression source,
documentation and independent Source review before one consolidated required
verification cycle. Reuse valid evidence and warm caches; preserve normal hooks,
strict coverage, hosted CI, independent audits, actual Main reuse and all resource
guards. Report honest inclusive time; 45 minutes is a goal, not a renewable
operation deadline. Preserve Fuel, the live demo, pending/frozen trees and original
evidence. No new package or tag. Workspace WORK_LOG.md holds actual checkpoints.
Historical delivery records follow.

# Current delivery: R19 sustainable compiler-cache footprint

R18 is accepted at Main `475bd9826d0085251bc5a6278a4c64908e878197` with all fifteen Main jobs
reusing exact review evidence in 38 seconds. R19 removes duplicate renderer
compiler-cache writes while retaining independent fresh test/coverage cohorts.
See [the R19 contract](docs/R19_CACHE_FOOTPRINT.md). Finish the implementation, regression
and documentation batch plus independent Source review before one consolidated
required cycle. Preserve normal hooks, strict coverage, hosted CI, independent
audits, actual Main reuse, all resource/fault guards and original evidence.
Reuse valid evidence and warm compiler products. Report inclusive elapsed time;
the 45-minute target is a goal, not an aggregate stop deadline. Preserve Fuel,
frozen/pending trees and the persistent demo. No new package or release tag.
Workspace WORK_LOG.md records actual operations. Historical checkpoints follow.

# Current delivery: R18 reliable CI reuse discovery

R17 is accepted on Main `6e47c5eb63c22a423121337328340fa503084b56`.
R18 fixes bounded exact-SHA review-run discovery while retaining all proof gates.
See [the R18 contract](docs/R18_CI_REUSE_DISCOVERY.md). Finish implementation, regressions,
documentation and independent Source review before one consolidated required
cycle. Reuse valid evidence and warm compiler products; confirm actual Main
reuse. Preserve normal hooks, strict coverage, exact hosted CI, independent audits,
finite resource/operation guards, Fuel, the live demo and all original evidence.
The 45-minute target is a goal, not an aggregate stop deadline. No new package/tag.
Workspace WORK_LOG.md records actual operations and inclusive elapsed time.
Historical checkpoints follow.

# Current delivery: R17 verification workload balancing

R16 is accepted and shipped on Main `618137ee58c2e8ed1bf24fae7bb1932ced26acb0`.
R17 changes only deterministic assignment of complete CI execution rosters.
See [the R17 contract](docs/R17_VERIFICATION_BALANCING.md) for scope and gates.
Implementation, regressions, documentation and independent Source review precede
one consolidated verification cycle. Keep all tests, strict coverage, exact
object/RAW provenance, normal hooks and hosted/local audits. Reuse warm caches
and unchanged evidence only where maintained gates permit. The 45-minute target
is a goal, not an aggregate stop deadline; finite operation guards remain.
No package/tag, demo restart or protected cleanup is selected.
Workspace WORK_LOG.md records operations. Historical checkpoints follow.

# R16 integration on current Main — 2026-12-21

R16 is integrated on Main `993aa9fb924fd8ffe25a4d09549db621e628527c`, which
includes the existing 2.0.0 release, downstream embedding/plugin claims,
committed protobuf descriptor and FW22 world-system admission. Preserve all of
that accepted work. This phase adds the bounded fixed-joint reaction sensor;
it does not create another 2.0 release or select a new package/tag.

The original R16 candidate49074039 passed local normal/strict coverage in17m55s
and local audit in49s. Hosted50132648982/1 had twelve successful producers and
successful core aggregation; renderer shard0 exhausted its finite budget after
a cache miss, and renderer aggregation consequently failed. Those records stay
at their original identity. Main's intervening product/compiler changes require
one combined-source verification cycle after complete integration review.
Reuse compiler products where compatible; do not claim old tests qualify this
new tree. The45-minute duration remains a goal, not an aggregate stop deadline.
Keep finite resource/fault/cleanup guards, original evidence, Fuel and the demo.

Historical checkpoints follow.

# Current delivery: R16 world-fixed reaction sensing

R15 is accepted on Main e86a2836e49941384ee6b662877c937a904fd9ec.
The owner authorized R16 through completion: see docs/R16_FIXED_FORCE_TORQUE.md.
Implementation, regressions and independent Source review precede one consolidated
normal, strict coverage and hosted verification cycle, then independent audits
and normal publication. Reuse warm caches and eligible unchanged evidence.
The owner clarified that 45 minutes is a performance goal, not an aggregate stop
deadline. Keep finite operation, resource and cleanup watchdogs. Preserve Fuel,
the live demo, pending/frozen trees and original evidence. No new package or tag.
Workspace WORK_LOG.md records current operations. Historical delivery statuses
and aggregate-window instructions below are superseded by this checkpoint.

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
bounded measured force/torque contract in [R15_FORCE_TORQUE.md](docs/R15_FORCE_TORQUE.md).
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

# Owner guidance: 60-minute complete verification (2026-12-16, raised 2026-12-22)

The owner directed: “A complete test run can take 45 min”, later raised to 60
minutes. This supersedes the
previous below-30-minute requirement for future R14 verification. Use one total
window of at most 60 minutes, including setup, queueing, builds, tests, audits,
evidence retention and owned cleanup. Existing 60-minute work/hosted deadlines
leave final retention time inside the complete window; nested phases cannot renew
it. Retain caching, four-way hosted execution, all tests and quality gates, short
fault/cleanup watchdogs, resource guards and protected data. No historical failed
run becomes a pass, no active deadline is extended, and this is not a gate waiver.

# Current selected work: R14 installed RGBD workflow

The owner authorized R14 implementation through completion on 2026-12-15.
Use docs/R14_INSTALLED_RGBD.md for the selected CLI, installed camera package
and repeatable acquisition/control/shutdown scope. Finish implementation,
regression Source, documentation and independent Source review before the one
consolidated final verification cycle. Report its full measured duration and
bottlenecks; the shared end-to-end deadline is at most45minutes and a timeout
remains a failure. R13 is closed by its owner exception at c999f332; the
verification snapshot2d208c6 remains unverified until the combined R14 gates pass.
Keep required hooks, coverage and hosted checks, frozen evidence, Fuel and the
persistent demo. No continuation automation is selected.

## Historical verification-only authorization (superseded by R14 authorization)

# Current selected work: verification below 30 minutes

The owner resumed only the testing/verification redesign after closing R13 on
Main c999f332. Keep R13's owner exception and original evidence unchanged.
The new requirement is a total verification duration below 30 minutes, including
setup and cleanup, without renewing the budget per phase. Complete this bounded
implementation, meaningful regressions, documentation and independent Source
review before one consolidated check cycle. Preserve all required tests and
strict coverage unless the owner explicitly changes their cadence. A timeout or
incomplete run is a failure, never a passing speedup. Keep the normal hook and
hosted gates, fresh RAW and Source identity checks. Cache build products only;
use owned, exclusive cache lanes and bounded independent scheduling. No new
product phase or continuation automation is authorized. Preserve Fuel, frozen
qualification trees, compiler targets and the persistent demo.

## Historical Source checkpoint

# Current selected delivery: R12 accepted; R13 XYZ+RGB observed fixture failures; isolated Source corrections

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
review and all mandatory gates. Read [the R13 candidate](docs/R13_ORGANIZED_XYZRGB_CLOUD.md) before implementation.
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

# Current selected delivery: R12 organized XYZ cloud cloud backpressure policy; combined Main Source review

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
cloud publication-policy revision in the [R12 normative contract](docs/R12_ORGANIZED_XYZ_CLOUD.md) and released implementation. Its adopted interface and scope include:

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

# Current selected delivery: R11 synchronized RGBD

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
qualification is claimed. R11 remains unaccepted. Follow the docs/R11_SYNCHRONIZED_RGBD.md for
implementation. It selects programmatic-only co-located 64 by 64 RGB + metric
depth from one completed GPU render, one worker/schedule/capture cohort, strict
both-image demand and truthful zero-skew, coincident K/P/frame calibration.
Preserve M71 independent pairs, scalar 320 by 240 and all one-slot/lifecycle guards.
Dependencies are accepted R7 and R10/current Main. No CLI, distribution, browser,
point-cloud, stereo, ROS 2 or larger-pair expansion. Existing exact-source gates
and applicable real software-Vulkan camera proofs remain mandatory; no inherited
browser waiver or passing result. Root owns integration and operations.
The contract-adoption prerequisite is fulfilled. Finish the correction's whole
Source/documentation review before Root formats, freezes and binds the successor
for one consolidated required cycle. Do not run per-edit tests/lint/builds or
infer a passing result from Source review. Preserve the failed original tree and
evidence, Fuel, targets, pending trees and the persistent manual demo.

## Historical source checkpoint before R11 selection

# Current delivery: R10 bounded compound contact attribution

The owner directed R10 implementation through completion on 2026-12-12.
Read docs/R10_COMPOUND_CONTACTS.md, docs/DELIVERY_PLAN.md and docs/HANDOFF.md.
Integration base: Main 9b0c0878b14b0c427efb580da921fc5935dd943d.
Preserve its Touchdown, sensed-terrain and restored-sensor regressions alongside R10.
The checked R10 candidate 115f5558 on Main 574f78e2 retains its own normal, local
DATA and exact hosted CI passes; those do not qualify this combined Source.
Implementation is complete, but finish whole independent Source review before
one consolidated normal/strict, exact hosted CI and local/official DATA cycle.
Accepted R2–R9 remains at a2f7c607; its exception does not extend to R10.

Scope is Rapier f64 geometry attribution for one or two finite primitive collision
shapes per link, at most two contact sensors and 128 total collision identities.
Preserve the 64-point bound, canonical Contacts, independent demand/schedules,
immutable collision identity, reset/removal and effect-free unsupported rejection.
Use existing native compound construction and upstream Zenoh; add no solver,
transport, plugin or packaging framework. Do not expand meshes, joints, materials,
TPE or force/torque scope. Contact-free admission and legacy primitive behavior
remain intact. Complete implementation, regression source, docs and independent
review before one consolidated normal/strict/hosted/local/official check cycle.
Root alone releases and watches jobs. Do not run per-edit tests, lint or builds.

R2–R9 was accepted under the explicit owner browser-proof exception; that closed
phase remains waived/unverified, with all four failed attempts preserved. It does
not waive R10's gates. Preserve frozen trees, targets, Fuel and the persistent
manual demo. Current parent AGENTS.md owner guidance remains applicable.

## Historical source guidance for the accepted R2–R9 wave

# Current delivery: next-major release, R2–R9

Gazebo Rust 1.0.0 is accepted and published at commit
`13d674dde599afb8f93580b9e2168053c55e05bb`. Keep its source, assets and evidence
frozen. The owner authorized parallel next-major implementation on 2026-12-09
and selected the independent R9 wire client on 2026-12-10.
Read docs/NEXT_MAJOR_RELEASE.md, docs/DELIVERY_PLAN.md and docs/HANDOFF.md.

The first wave covers contact sensing, explicit URDF loading, exact-step
automation and truthful installed shutdown. The second integrates qualified URDF
trees, scalar 320x240 cameras and the unified twenty-tool CPU/viewer installation.
The parser producer is qualified at `9d9c8bb1efedc13d0676bf3a078be3374218d1d5`;
simulator consumers and packages require their own exact-source qualification.
Keep all phase guides' limits; in particular, scalar cameras admit 64x64 and
320x240, every pair stays 64x64, and the CPU package ships no camera worker.

R9 depends only on accepted R1. Read docs/R9_PYTHON_WIRE_CLIENT.md: one thin
external Python example uses upstream Zenoh and eleven canonical generated
schemas for finite Twist/zero braking, paired root/world Clock, physical M8 pose,
pause/reset and three sequential one-step controls with observed cuts. Explicit
endpoint/partition are mandatory; the client never owns server startup/shutdown.
No R8, browser, HTTP or in-process SDK prerequisite is introduced. Its prepared
venv and retained runtime evidence are separate from the R8 package.

Root integrates shared contracts and owns heavy verification releases. Finish
code, meaningful regression source, documentation and whole independent review.
After the active Core run retires and its complete available failure batch is
reviewed, integrate corrected R2–R8 and reviewed R9 for one consolidated required
normal cycle. No intermediate Core acceptance or gate reduction is required.
Preserve mandatory staged hooks, strict coverage, exact hosted CI and local/
official audits. The normal gate requires actual client proof on its retained
source-bound server; a separate fresh-client run against immutable 13d is
mandatory before claiming minimum 1.0 support. R8 package, clean installation,
installed controls and browser/lifecycle proofs remain separate obligations.
No source review or old evidence grants new acceptance. No per-edit checks,
inherited qualification, new reporting framework or weakened admission.
Continue to the next useful bounded phase after acceptance.

Preserve Fuel, frozen/pending trees, original evidence and the persistent manual
demo. Never stop/restart that demo without owner confirmation. DART, MuJoCo, Ruby
and owned C++ interoperability/infrastructure remain retired under current owner
guidance; historical statements below do not revive them.

## Architecture

For M12 integration, package ordinary copied files and explicit source/build
identities. Installed execution must not require the development checkout, RAM
symlinks, a compiler, native physics SDK or remote asset service. Serve the
existing viewer only on its admitted loopback origins and fail occupied ports
without touching their owners. Keep physics authoritative, canonical commands
and all accepted live/replay protocols unchanged. Document the actual binary
profile, system-library closure, browser requirements and limitations. Include
project and applicable dependency/asset license notices in the distribution.

- D28/D29 supersede earlier transport/Messages scope: keep sdformat-rs,
  gz-fuel-tools-rs and schema-only gz-msgs-rs independent. Use upstream Zenoh
  directly; no gz-transport-rs target, ZeroMQ compatibility, successor transport
  facade, custom Messages runtime, reflection framework, message CLI or codec work.
  Consumers generate bindings from pinned proto sources with maintained tools.
  Preserve historical work; migrate consumers before removing old runtime trees.
  Do not edit the active Fuel rewrite without an explicit handoff from its owner.
- Put simulator, sensors, physics integration, and residual math in this Cargo
  workspace. Do not copy the old repository layout into four isolated ports.
- Use Bevy ECS for entities, queries, change tracking, resources, and scheduling.
  Do not recreate EntityComponentManager or build a second general-purpose ECS.
- Use Bevy rendering. Do not port gz-rendering, Ogre, or gz-gui. Keep the server
  usable without a GPU, window, or renderer dependency enabled.
- D33 retires DART and MuJoCo product backends and all their pending work. Keep
  Rapier f64 and TPE. Preserve historical reference evidence and Fuel work. Do not
  implement Bullet or Bullet Featherstone. Backend limitations must be explicit.
- Do not introduce gz-cmake, gz-utils, gz-tools, gz-plugin, or gz-common successor
  repositories without an approved architecture decision. Preserve required
  behavior through standard libraries, dependencies, and focused workspace code.
- Reuse mature Rust libraries before writing general-purpose algorithms. Record
  the exact missing semantics and tests before adding residual math or utilities.
- Keep independent repositories free of Bevy and simulator dependencies. Shared
  value types must not create a dependency cycle through this monorepo.
- Build simulation systems into this workspace. Do not implement a dynamic system
  plugin loader, native system C ABI, extension host or replacement gz-plugin.
  Recognized legacy SDF plugin records are configuration for built-in systems.
- Activate systems only for loaded world/model requirements. An absent system has
  no scheduled callbacks, per-tick polling, owned heap state, workers or endpoints.
  Maintain demand through load/spawn/remove/reset transitions; release resources
  after the last consumer and reconstruct them outside stepping when needed.
  An empty query or a per-tick run condition alone does not meet absence criteria.
- Use f64 for authoritative physical state, SI units, explicit frame conventions,
  and integer simulation timestamps. Rendering transforms are derived data.
- Keep network, filesystem, and GPU waits outside the simulation's critical step.
  Bound queues and buffers; make overload behavior observable and tested.

## Correctness and evidence

- Preserve behavior, file formats, transport protocols, and existing test intent.
  New Rust APIs are allowed. Do not recreate the C++ API by default.
- Trace each upstream test to an unchanged harness, faithful Rust port, or an
  explicitly reviewed disposition. Keep fixtures and assertion strength. Missing
  hardware, skipped tests, and unimplemented features are not passing results.
- Production Rust line and region coverage must each be strictly greater than
  95%, for the workspace and every production crate. Follow `docs/TESTING.md` for
  feature coverage, exclusions, native code, shaders, and local/CI enforcement.
- Never weaken tests, inflate coverage with meaningless execution, delete hard
  code from the denominator, or alter numerical tolerances just to get a pass.
- Add meaningful negative, boundary, lifecycle, and regression cases. Fuzz parsers
  and ABI inputs. Test real backends as well as fakes.
- Measure performance against the pinned C++ implementation with equal settings.
  A backend change, reduced fidelity, or fewer sensors is not a rewrite speedup.
- Keep unsafe code in small audited boundaries. Document each unsafe invariant.
  Do not use unchecked Send/Sync to make a native engine fit Bevy scheduling.
- Do not allow Rust panics or C++ exceptions to cross an FFI boundary. Follow the
  chosen library's failure contract; unrecoverable native faults are not caught
  by catch_unwind. Test ownership, destruction, and concurrent shutdown.
- Run the required hooks and CI checks. Do not use `--no-verify`, skip failing
  jobs, or call an unavailable check successful. Report the exact limitation.

## Code and comments

- License original project code and documentation under Apache-2.0. New crates
  inherit the workspace license. Preserve imported license and attribution notices.
- New source files use `Copyright (C) YEAR Open Source Robotics Foundation` and
  `SPDX-License-Identifier: Apache-2.0`, after any shebang. Use the creation year;
  preserve original notices and years on imported material. Include LICENSE and
  NOTICE in distributions.
- Write ordinary, idiomatic Rust. Use concrete types and small cohesive modules.
  Add traits and indirection only for a real boundary or multiple implementations.
- Use names that express units, frames, and ownership where ambiguity matters.
  Avoid cryptic abbreviations, gratuitous one-liners, and repetitive wrappers.
- Keep code and comments concise, direct, and human. Comments explain a reason,
  invariant, unit convention, or non-obvious tradeoff; do not narrate the code.
- Document public contracts, failure modes, and safety requirements. Avoid filler,
  promotional language, generated essays, and speculative future abstractions.
- Use typed library errors. Reserve unwrap/expect for tests or a locally proven
  invariant with a clear explanation. Do not hide partial failure with defaults.
- A TODO needs a task ID, owner, and completion condition. No success-returning
  stubs or placeholder features in accepted milestones.

## Work protocol

1. Claim a bounded task from `docs/IMPLEMENTATION_TASKS.md`. Record owned files,
   dependencies, test IDs, and expected evidence before editing.
2. Read the relevant upstream code and tests at the pinned SHA. Documentation can
   be stale; confirm behavior in code and a reference run.
3. Inspect existing dependencies and modules before adding another implementation.
4. Implement one reviewable vertical slice. Update its test mappings, capability
   records, documentation, and benchmarks in the same change.
5. Run applicable checks and attach exact commands, versions, and results. State
   what remains unrun. Do not claim end-to-end success from a unit-only result.
6. Have a different reviewer examine semantics, test integrity, unsafe code, and
   performance evidence. The task author cannot approve their own test retirement
   or coverage exclusion. The reviewer need not be another AI agent.
7. Commit only owned changes. Do not reset another contributor's work. Changes to
   shared contracts need coordinated review before consumers are updated.

Completion means the task's acceptance evidence exists and required checks pass;
it does not mean only that the code compiles.

## Live progress

Update [the public tracker](https://gazebosim-rs.github.io/rewrite-progress/)
when a bounded task starts, a reviewed slice is accepted, a blocker changes, or
verification evidence changes. Follow the tracker repository's `status-contract.md`
and use its `scripts/update-status.py` to publish only `gz-sim-rs` status. Keep
local reports in ignored `artifacts/`. Repository agents own their own reports.
Reviewed increments do not complete broad plan packets; coverage is not progress.
The coordinator alone updates phase acceptance and individual system status.

## Continuation after explicit resume

The owner paused work on 2026-11-02. Do not resume implementation, agents,
checks or publication of pending feature candidates without explicit resume.
After resume, prioritize the current weekly delivery in DELIVERY_PLAN.md;
standing reviewed/checked publication authorization still applies. The
coordinator owns simulator/browser integration and phase acceptance. Choose
bounded work that advances the runnable milestone, not unrelated broad parity.
Keep required gates and accepted behavior intact; notify the owner about a
shipped milestone, a meaningful failure or a genuine product decision.

## Owner guidance (2026-10-27)

These answers from the owner apply to every agent, Claude or ChatGPT.

- Keep the real gates: tests, coverage above 95% per crate, the staged
  pre-commit hook, hosted CI, real C++ interoperability and preserved upstream
  test intent. Do not add process on top of them: no frozen proposal files,
  hash-bound review receipts, CPU/disk slot reservations, versioned reruns of
  the same check, or archiving every failed build. Keep `artifacts/` small.
- The coordinator may commit and push reviewed work to main, publish dashboard
  status, and edit sdformat-rs, gz-msgs-rs and gz-transport-rs. Never edit
  gz-fuel-tools-rs. List non-regenerable files for the owner before deleting.
- Ask the owner only for real product or dependency decisions, such as which
  native library build to depend on or what to reject; record each answer in
  DECISIONS.md. Make routine engineering choices yourself.
- Write status and reports in plain sentences. Earlier compressed shorthand
  could not be read by the next agent or the owner.

## Lessons from the P2 and P3 work

- Review catches real defects. Every adapter needed several fix rounds before an
  independent reviewer approved it. Give the reviewer the code and the author's
  claims to verify, not your conclusion, and have it re-check each fix commit.
- Native libraries differ by build. A test that passes against one library on
  `LD_LIBRARY_PATH` may abort against the pinned one (DART assertions). Pin the
  runtime library (DT_RPATH, run-time `dladdr` check) and test which file loaded.
- Treat a process abort from admitted input as a blocking bug, including inside
  third-party code. Search for them with child-process fuzz tests at the
  admission bounds, not only with hand-picked cases.
- Compare against the native engine before calling a behaviour a bug: the DART
  divergence reproduced exactly in the native plugin.
- Parity fixtures need the generating program, exact command and library
  hashes checked in, and must regenerate byte for byte.
- Lazy or batched work must not move a failure from the call that caused it to
  a later step; admitted edits must always compile and step.
- Changed-line coverage counts build scripts. Keep `main` in build.rs to one
  line over a tested function, and test it the way Cargo runs it.
- Measure performance claims against the native plugin with equal settings, and
  include the scene's real access pattern (queries after each edit), not only
  the easy case.
- Parallel agents each work in their own git worktree on separate crates. The
  coordinator owns shared files (workspace members, Cargo.lock, scene, CLI, CI)
  and lands each piece as one squashed commit through the hook.

