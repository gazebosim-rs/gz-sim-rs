<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Current delivery: Halyard child 002 — mesh and plane camera sensing

The owner authorized continuing [milestone 3](https://halyard-ai.com/natekoenig/GazeboRS/milestones/3)
on 2026-12-31, with **one PR for the whole child** (issues 23, 24 and 28).
PRs 107 and 108 are already merged into Main; preserve that implementation.
Close the remaining independent geometry/occlusion and reset/worker-shutdown
acceptance gaps through the existing loader, worker and canonical image topics.
See [the child contract](MESH_PLANE_CAMERA_RELEASE.md).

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

# Current delivery: v2.3.0 warehouse missions (R27–R29)

The owner authorized the proposed next release through completion on 2026-12-23.
Base Main is `23dc5b4810739b265ae965a5367e2a9b73787850`, preserving payload
carrying, walking work and the accepted release-admission corrections.

R27 supplies a bounded, validated simulation-step command timeline and recorded
inputs. R28 supplies two separately sensed robots delivering kinematically carried
payloads on defined warehouse lanes, plus an independently obstructed route and
full reset. R29 supplies first differing step/field diagnostics, mission/payload
visibility and the documented launch, complete, record, reset and reproduce flow.
The mission is a simulation example, not general navigation or a robot safety system.
No SLAM, ROS/Nav2, physical lifting or payload reaction force is claimed.

Complete the whole code, meaningful regression and documentation batch and
independent review before consolidated verification. Reuse valid evidence and
warm caches under existing gates. Require normal hooks, strict coverage, exact
hosted/downstream checks, independent local/official audits, installed application
and actual browser proof. No prior browser waiver transfers to this release.
Integrate into authoritative Main before immutable v2.3.0 publication through
the maintained release-admission route. Preserve Fuel, the persistent demo,
frozen/pending work and original evidence. Report inclusive elapsed time,
including failures and waits; 45 minutes is a performance goal.

# Current delivery: R26 Main integration and release ancestry

The v2.2.0 source release remains immutable at
`3ba53e63f9086146bb459c7d0769b690ba2067c6`. The owner now requires releases to be
in Main. This bounded integration merges that release into Main
`7bcd9c863136924e936b421d8531f21b061f438b`, preserving its FW3 change admitting
256 DiffDrive robots and indexed ownership checks, plus the newer FW12 twelve-step
walking controller, independent verifier, regressions and recorded measurements.
The accepted earlier walking work and immutable v2.1.1 release remain intact. Keep FW3 in the Unreleased
changelog; do not rewrite v2.2.0 history or move its tag. Future publication must
verify that the release commit is contained in current remote Main.

The combined source needs independent review and its required normal staged
hook, strict coverage, exact hosted checks, local/official audits and Main
publication/readback before R26 phase acceptance. Reuse eligible unchanged
evidence and warm caches; prior source results do not qualify changed bytes.
Finish implementation, regressions, documentation and review before testing.
The prior source-release browser proof remains WAIVED BY OWNER / UNVERIFIED;
its blocked attempt remains blocked, with no browser DATA pass. That exception
does not waive gates for new changes or future releases. No new release tag is
selected by this integration.

Include failed attempts and publication work in elapsed time. Preserve Fuel,
the persistent live demo, pending/frozen worktrees, compiler products and original
evidence. Workspace WORK_LOG.md records current actual checkpoints. Historical
source-release scope follows and does not replace this integration scope.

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
reuse permissions. See [the R25 contract](R25_EARLY_SYNTAX.md). Complete implementation,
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
See [the R24 contract](R24_GROUP_PLACEMENT.md). Complete implementation, regression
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
keep CPU leases until the worker batch retires. See [the R23 contract](R23_PRESSURE_CELLS.md).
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
See [the R22 contract](R22_STREAMING_OBJECT_DECODE.md). Finish implementation, regressions,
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
work. See [the R21 contract](R21_AGGREGATION_TIMING.md). No speculative concurrency or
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
See [the R20 contract](R20_CI_AUTHENTICATION.md). Finish implementation, regression source,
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
See [the R19 contract](R19_CACHE_FOOTPRINT.md). Finish the implementation, regression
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
See [the R18 contract](R18_CI_REUSE_DISCOVERY.md). Finish implementation, regressions,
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
See [the R17 contract](R17_VERIFICATION_BALANCING.md) for scope and gates.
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

R15 is accepted and shipped on Main `e86a2836e49941384ee6b662877c937a904fd9ec`.
Full review CI50106984800 passed44m22; independent official audit passed5m01
with five byte-exact RAW comparisons; Main CI50121598365 reused all15 jobs in40s.
All earlier failed attempts remain failed. Workspace WORK_LOG.md holds the exact
closeout and inclusive timing (2h32 current continuation,14h23 elapsed wall span).

The owner authorized the next bounded phase through completion with a much
shorter iteration. [R16_FIXED_FORCE_TORQUE.md](R16_FIXED_FORCE_TORQUE.md) selects
one ideal world-mounted fixed-joint sensor using native six-axis impulses.
Implementation, regression source, docs and independent review precede one
consolidated qualification cycle. Prepare maintained audit callers in parallel;
reuse warm caches and valid evidence, preserve every required gate and report
actual elapsed time. The45-minute target is a goal, with finite operation guards.
No new package/tag/viewer workflow, demo restart or protected cleanup is selected.

Historical checkpoints follow; their pending R15 states are superseded above.

# R15 aggregation correction: retain actual executing objects

Recovery CI `50102340445` failed both finalizers after the thirteen original
producer jobs had passed. The failed finalizer artifacts are retained. The
object consistency check rejected differing sizes and hashes across independently
built shard binaries; their other compiler metadata matched. The correction
retains and validates each actual executing object, including CLI subprocesses
and distinct physical copies of split test roots. Original follower artifacts
omitted executed child bodies, so fresh hosted producers are required; reuse
the branch build caches and unchanged local product checks. Preserve strict
coverage, runtime-worker identity and original provenance. Complete independent
review and affected verification, then audit and publish. The 45-minute target is not a stop rule.

Historical checkpoints follow.

# R15 closeout: preserve passing tests and recover coverage aggregation

The owner clarified on 2026-12-17: “The 45 min test duration is a goal to reach
not a strict deadline.” Continue R15 through verification, independent audit and
publication without another aggregate timing window. Finite job, operation and
cleanup watchdogs remain; report all actual elapsed time and retain failures.

Exact product commit `9dd3e4cc83db3622e46433ba860d02bb6b7e05de` passed its
normal staged hook in 769.667 seconds and independent local audit in 49.936
seconds. Hosted run `50090190719`, attempt 1, completed all thirteen producer
jobs successfully and retained their thirteen artifacts. The two coverage
aggregation jobs refused admission under the obsolete shared deadline before
processing inputs; the whole run remains failed, not accepted.

This bounded correction changes verification orchestration only. Authenticate
and reuse the exact original producer evidence, run both aggregation jobs and
fresh orchestration regressions, then complete independent official audit and
normal Main publication. Preserve all product/compiler/coverage inputs and
strict gates. R15 is source-only; its unchanged installed-package/viewer
applicability remains as recorded in R15_FORCE_TORQUE.md. No new package or tag
is selected, and no acceptance is claimed until the actual remaining gates pass.

Historical checkpoints below retain their original timing policy and outcomes;
this clarification supersedes their aggregate stop rule for R15.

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

# R14 selected runtime object correction

Recovery run49936313680 reached aggregation and failed the compiler-object
identity gate. The headless graph matched across all four producers. Renderer
metadata also matched, but unused server executable copies differed in SHA;
one actually executed core renderer shard3 GPU binary had no matching body in
the retained shard0 object bundle. The failed run remains failed. LLVM mismatch
warnings remain recorded and unclassified; no coverage pass is inferred.

The bounded correction refreshes only core renderer shard3 and authenticates the
other twelve original producer passes. Each executed binary must match an
explicitly selected, retained object body; complete execution-unit coverage,
Cargo metadata, profiles and strict RAW aggregation remain mandatory. Product
Source, the passed1c3 local checks, packageba086 and installed application proof
remain unchanged. Fresh pipeline regressions, the staged hook, both hosted
finalizers and independent DATA review are still required within one45-minute
window. R14 remains unaccepted; Main has not been promoted.

# R14 recovery log-format correction

Candidate7bec3565 passed the affected normal hook in56.991391s and independent
local reuse audit in4.415208s. Hosted49935053459 failed both finalizers at the
original runner-environment parser, before downloads or coverage aggregation.
Its failed whole attempt remains failed. The next bounded correction handles
the observed GitHub log/job-name formats with regression fixtures. Original13
producer passes, strict local coverage, package and application proof remain
retained. No acceptance or Main publication has occurred.

# R14 recovery tooling corrections

The first affected-only hook failed in workflow/helper regressions before any
CI dispatch. Its successful tests and original product evidence are preserved.
The correction batches the recovery-step condition, Main reuse summary formatting
and a regression fixture that incorrectly required Git history in staged exports.
The complete affected hook remains mandatory; product Rust/coverage, package and
application checks are still authenticated from1c3 rather than rerun.

# R14 artifact recovery; product checks retained

Candidate1c3a5564df3aa042ec684b8326e0446e12a13d03 passed the normal hook and
strict coverage in1175.436951s, independent local DATA in52.081846s, and the
installed application course in264.740060s. Independent application DATAe6059460
confirms41finite examples, wire acquisition and real browser play/pause/reset/
shutdown. Packageba086 was authenticated and reused; it was not rebuilt or
relabelled as a new package. The persistent demo remains running.

Hosted49924361186/1 passed all13producer jobs. Both finalizers failed while
transferring the3.543GB renderer shard0 under a five-minute step cap; coverage
aggregation did not execute. The full run remains failed and R14 unaccepted.
No success collector or official audit ran on that failure. The earlier
provisioning issue is fixed. Original failures and all evidence are preserved.

The bounded correction adds an explicit authenticated recovery dispatch to the
maintained workflow. It requires the exact prior run/attempt, all13successful
producer jobs and their original artifacts, original trusted index outputs, and
full Git blob/mode equivalence outside the reviewed verification-only correction.
It runs only the two finalizers and preserves original Source/run identities in
producer provenance. New verifier/helper/workflow regressions run freshly through
the normal staged hook; Rust tests, package and application proofs are reused.
Native shard downloads receive ten minutes within the unchanged44-minute shared
workflow deadline and120-second reserve. A new affected verification attempt has
its own reported total below45minutes; it never extends or repairs an old clock.

Acceptance still requires actual finalizer success, strict aggregated coverage,
independent local and official DATA, accepted-Main coverage, and exact normal Main
publication. No R15 or release tag is selected. This batch is not yet verified.

## Previous checkpoint preserved

# R14 integrated Main candidate; fresh qualification pending

Exact review 9451ea5e passed its affected local hook in 30.7385s and local reuse
DATA in 3.0252s, retaining original 07108c product/package/application identities.
Hosted 49905859193/1 passed all 13 verification steps, including ordinary 606
tests in 139.692s, but qualification failed during evidence transfer. Companion
shard0 uploaded 3,506,438,144 bytes before its 120-second timeout; its artifact
was not finalized. The core aggregate also timed out downloading its shard batch
at 120 seconds. All 15 jobs are terminal: 12 succeeded and three failed, including
the dependent renderer aggregate. The failed whole window closed after
2019.2157s (33m39s); no success collector, official audit or Main promotion ran.

The integrated candidate is `gz-sim-r14-main-integration-20261216`, based on
Main `66a10041ebf14f5e50e3e3bbe6435ea80f6f14f1`. It combines the reviewed R14
readiness/provisioning work with the actual three-commit, 47-file Main delta,
preserving its product/Cargo/physics changes. All six coverage uploads and both
shard-batch downloads now have a native five-minute cap. Each immediately requires a real inherited deadline with more
than 420 seconds remaining. Upload admission runs under the same diagnostic
`always()` policy, and its success is mandatory for upload; failure cannot be
bypassed by `always()`. Compression level1, full RAW, all retained paths, exact
artifact names and placement guards remain unchanged. No deadline is renewed.
The normal staged hook freshly exercises the existing workflow regression file;
its finite Source-reuse allowlist explicitly includes that ninth changed path.

The combined product has not been qualified. Main changed Cargo and physics
inputs, so fresh integrated normal/strict coverage, package, installed application/
browser/shutdown, hosted CI and independent local/official DATA are required.
Original 07108c product proofs remain historical; they do not qualify this
combination. Unchanged R14-only checks may be reused only where existing gates
authenticate their exact input closure. No new feature or gate exception is
selected. No new checks have run; all failures and frozen evidence remain
preserved. R14 is unaccepted. Fuel and the persistent demo remain protected.

## Previous checkpoint preserved

# R14 final provisioning correction and retained-check reuse

The owner requested on 2026-12-16: fix the CI provisioning timeout and finish
R14, reusing checks that already passed. The candidate is
`gz-sim-r14-apt-bounded-downloads-20261216`, directly based on
`07108c056accfde9ec581961d2e60be1153a24b2`. R14 remains unaccepted.

At that baseline the complete local hook and strict coverage passed in 982.256s,
independent local DATA passed in 47.828s, package preparation passed in 318.133s,
and the installed application/browser/shutdown course passed in 371.907s.
Independent package and application DATA are clear. Original evidence retains
its baseline Source identity. Hosted run 49886821184/1 failed during signed APT
index acquisition before tests started; its failed and cancelled jobs stay failed.

This batch restricts APT index downloads to Packages, disables translations,
bounds per-file network waits/retries inside the existing total deadline, and
retains partial failure diagnostics. It also adds an explicit authenticated
staged-hook reuse admission for this narrow provisioning-only delta. Product,
Rust, dependency, wire, runtime and coverage-contract inputs must remain exactly
the same. The normal hook executes fresh affected verification code and records
which original checks it reuses. Default verification still runs the full suite.

Independent Source review precedes one consolidated verification window below
45 minutes, including queueing and evidence retention. Fresh complete hosted CI
and independent official DATA remain required. No package/application replay is
needed for unchanged product inputs. Preserve all failures, frozen/pending trees,
Fuel and the persistent demo. No successor phase is selected until R14 closes.

## Previous checkpoint preserved

# Current R14 verification allowance: 45 minutes

On 2026-12-16 the owner allowed a complete test run to take 45 minutes, superseding
the earlier 30-minute requirement for future runs. One original 2699-second
end-to-end window covers setup, local/hosted work, audits, package/application
proof and cleanup. Existing local and hosted work budgets become 44 minutes,
leaving a final retention interval. Queue time is charged from run creation;
short operation/fault/cleanup watchdogs and resource floors remain unchanged.

The editable successor is `gz-sim-r14-budget45-20261216`. It retains the reviewed
four-shard/readiness batch from tree 36e10ff3; the previous candidate and all
failed evidence remain unchanged. Complete the small budget/documentation/test
Source review before the final consolidated cycle. No check is currently active
or retroactively passed. Storage still blocks release: the existing fresh-build
procedure requires 38 GiB free. The owner’s duration allowance does not waive it.

## Previous checkpoint preserved

# Current R14 work: deterministic readiness and four hosted shards

R14 remains unaccepted. Attempt30 at `36a60d2a` passed the complete local normal
and strict coverage in **777.843s (12m58s)**. Its original local audit failed
immediately on a controller MESSAGE parser incompatibility; the corrected,
independently reviewed reader passed in **47.854s**. Original failure evidence
is retained. Hosted run `49813633212` failed: headless1 saw no magnetometer
acquisition before the fixed cutoff, and core-renderer0 and companion0 exhausted
their budgets. All nine jobs are terminal. The failed whole cycle, including
evidence retention, took **1690.114048s (28m10s)**. No acceptance or Main push.

The current batch observes each real sensor publisher's subscriber registration
before advancing the unchanged 40ms acquisition course. Waiting is read-only,
bounded to five wall-clock seconds, and asserts unchanged simulation time, epoch,
pending steps, readings and queued packets. Per-sensor queries expose actual
registration state; they do not promise delivery or force sampling.

Hosted execution now uses four equal identity buckets per cohort, with auxiliary
work only on shard0. All four complete source/Cargo/context rosters must agree;
the final gate requires an exactly-once union and fresh RAW counters. Existing
long-first scheduling, compiler caches, safety checks and strict coverage remain.
There are twelve coverage producers, ordinary verification and two finalizers:
fifteen required jobs. Queueing, setup, compilation, execution, audits and cleanup
remain charged to the original deadline below30minutes. This is unverified work,
not a guaranteed successful duration.

The editable successor is `gz-sim-r14-readiness-parallelism-20261216`, based on
`36a60d2a`. Independent Source review precedes the consolidated final cycle.
Because the readiness query changes Server library source, the next package and
installed application proof must use freshly built current binaries; previous
package evidence cannot qualify that change. Additional storage is needed before
launch, with no eligible obsolete cache large enough to cover the current gap.
Fuel, the persistent demo, frozen/pending trees and evidence remain protected.

## Previous checkpoint preserved

# Current R14 work: balance the measured hosted execution tail

R14 remains unaccepted. Attempt29 at `5b6fdcd3` passed the complete local normal
and strict coverage in **758.819s (12m39s)**. The independent local audit was
CLEAR in **47.302s**. Hosted run `49804606322` failed: headless1 and companion1
exhausted their execution budget. Ordinary, headless0, both core-renderer
producers and companion0 passed. All nine jobs are terminal; the final aggregate
gates did not qualify the run. Including evidence retention, the whole failed
attempt took **1682.636242s (28m03s)**.

Build reuse worked: headless1 built in4.48s and companion1 in2m06s. Headless1
had one late receiver-margin case left; companion1 had a larger primary/CLI
backlog. The next bounded batch splits primary identities equally, leaves scene
ownership at25/75, and assigns four exact heavy CLI cases to shard0: foundations
fine-material, resettable-recording and receiver-margin cases, plus the terrain-walk
feedback comparison. The margin and feedback cases also start earlier through
the existing order hook. Commands, process isolation, workloads, fresh counters
and strict gates remain unchanged.

The measured core-renderer estimate is about4025.5s on shard0 including auxiliary
work, versus3524.0s on shard1. These sums of individual test wall times are neither
CPU measurements nor a whole-cycle timing guarantee. No tests have run for this
new batch. Complete independent Source review before one affected verification
cycle; reuse prior evidence only where the existing gates admit it.

The editable successor is `gz-sim-r14-hosted-tail-20261216`, based on `5b6fdcd3`.
Frozen attempt29 evidence, earlier failures, Fuel, the persistent demo, pending
trees and compiler artifacts remain preserved. Main remains `eb756a08`.

## Previous checkpoint preserved

# Current R14 work: finish demand timing and verification corrections

R14 remains unaccepted. Attempt28 at `a86c9da0` passed the full normal staged
hook, including strict coverage, in **18m34s**:4374 headless and3785 renderer
passes, plus590 Python checks. The independent local audit failed before RAW
comparison because its extracted verifier namespace omitted `threading`.
The same dependency is needed by the official reader; failed outputs are retained.

Hosted run `49796360515` ended cancelled. Ordinary and headless1 passed;
companion0 failed the altimeter acquisition-count assertion (3 observed versus5
assumed). Headless0 completed its upload before cancellation during cache save.
The other three renderer producers remained unfinished after about21–23minutes
of execution. Setup took about2–4minutes. All eight actual jobs are terminal.
The complete attempt, including setup, shutdown and evidence retention, took
**29m56s and FAILED**. This is not a passing end-to-end speed result.

Temporary peer matching does not prove activation of the real sensor publisher's
asynchronous demand flag. The correction records the first actual acquisition,
keeps the fixed40ms cutoff and all per-sample wire/cadence/sequence checks, and
uses that activation time in an independent loaded simulation for the unchanged
reset/noise comparison. M49 andM52 share the correction. No product behavior,
wire helper, timeout or quality gate is relaxed.

The existing CLI case-order hook now starts five measured expensive cases early,
including the late199.28s carry and145.25s payload cases. Original case identity,
shard ownership, parallelism limits and per-case execution remain unchanged.
Finish this bounded implementation, regression and documentation batch and
independent Source review before affected verification. Reuse only
evidence admitted by existing gates. The editable successor is
`gz-sim-r14-demand-timing-corrections-20261216`, based on `a86c9da0`.
Fuel, the persistent demo, frozen/pending trees, compiler artifacts and evidence
remain preserved. Main remains `eb756a08`.

## Previous checkpoint preserved

# Current R14 work: repair cache reuse and hosted workload balance

R14 remains unaccepted. Attempt27 at `acbf5334` completed locally in
**18m34s** and hosted in **26m57s**, with failures. Both headless shards and
renderer companion shard0 passed; ordinary verification had six fixture
failures, core renderer0 had an M52 magnetometer cutoff failure, and both
renderer shard1 jobs exhausted their execution budget. The final coverage jobs
refused their failed prerequisites. All nine hosted jobs are terminal.

The current batch corrects the three Python fixture files and observes every
M52 acquisition through its unchanged cutoff. Independent Source review is clear.
The local cache fix replaces random staged source paths and fresh timestamps with
an exact-index export at a stable path under the existing exclusive cache lock.
Only identical content and modes inherit timestamps; changed inputs still rebuild.
A real Cargo regression covers cold/warm builds, absolute schema watches, fresh
execution and counters, input changes, missing outputs and unsafe reuse refusal.
Implementation and regression Source are independently reviewed, not yet tested.

Actual local main builds took **4m28s headless** and **3m20s renderer**.
Hosted headless producers took **20m00s** and **23m10s**. Both timed-out renderer
shards had completed primary and scene execution; their CLI groups were incomplete
(26 and108 assigned units respectively). The current25/75 allocation overloads
shard1. CLI cases now split equally while primary/scene ownership remains unchanged.
The four core and two companion artifacts download in native parallel batches,
with exact membership checks before placement. No successful whole-cycle speedup
is claimed before the consolidated final cycle.

The editable successor is `gz-sim-r14-verification-fixture-corrections-20261216`,
based on `acbf5334`. Finish the complete implementation, regression and documentation
batch and independent review before running tests. The original sub-30-minute
cycle deadline includes setup, cleanup and evidence retention. Frozen failures,
Fuel, the live persistent demo, pending worktrees, compiler targets and original
evidence remain preserved. Main is unchanged at `eb756a08`.

## Previous checkpoint preserved

# Current R14 work: finish the verification failure corrections

R14 remains unaccepted. Attempt26 at `0f469583` stopped locally after
**124.60s**, before the staged hook or tests started. The reuse checker read a
historical qualification executable from its mutable compiler-cache path; a
later build had replaced it. The exact original executable remains preserved
in the archive. The correction authenticates that archived member without
restoring files or touching the compiler target.

Hosted run `49782798144` is terminal. Its ordinary job failed formatting before
unit tests; headless1 and companion1 failed concurrent progress serialization;
companion0 failed an exact altimeter cutoff. Headless0 passed. The two core
renderer jobs were cancelled for the original deadline. Including setup, the
attempt ended after **29m31s**, without acceptance.

The successor corrects formatting and publishes detached progress snapshots under
a short lock; commands remain parallel. The altimeter regression now validates
every actual acquisition through the unchanged40ms cutoff, including exact
payload, epoch, sequence, cadence, noise and sample-count assertions. It no longer
bursts past unobserved prefix packets. No timeout or quality gate is relaxed.

The editable successor is `gz-sim-r14-final-verification-corrections-20261216`,
based on `0f469583`. Finish implementation, regression Source, documentation and
independent review, then run one affected final verification cycle. No successor tests have run. Each cycle retains its original
sub-30-minute deadline; failed attempts remain failed, with setup included.

Measured attempt26 producer times were **19m57s headless0** and
**19m43s renderer0**, including executable packing; their uploads added77s
and110s. Renderer1 remained incomplete after22m09s. Packing alone is not
separately timed. The next cycle avoids repeating the consumed4m27s setup/cleanup
while retaining the same end-to-end deadline. Successful whole-cycle throughput
is still unproven.

Two separately reviewed obsolete Docker cache scopes removed64 records.
The first31-record cleanup failed its final space floor; the33-record supplement
passed, leaving **22.93GiB** free. Both scopes are consumed. Fuel, all images and
containers, the live demo, pending worktrees, compiler targets and original
verification evidence remain protected. Main remains `eb756a08`.

## Previous checkpoint preserved

# Current R14 work: correct the measured verification failures

R14 remains unaccepted. Attempt25 at `97ce797e` uses shared build caches and
two standard-runner shards per coverage cohort. Headless shard1 completed its
verification in **10m44s** (**12m44s** including setup). This partial result is
not a successful end-to-end run. Hosted verification ended failed after **27m27s**;
headless0 and companion0 exhausted their execution budgets.

The completed failures identify these corrections in this batch:

- Pair the native continuous-counter fixture with the same LLVM relocation flag
  used in production. Ordinary verification found two errors in581 tests.
- Read workspace-only Cargo metadata for executable policy checks. Full offline
  metadata requested an unrelated Android dependency after Linux tests finished.
  Exact workspace identities and every actual executable's safety policy remain
  checked; no dependency download or network fallback is needed.
- Require immediate joined client ownership, then observe zero named kernel
  tasks within the thread-exhaustion probe's original deadline. The client joins
  its threads; the previous instantaneous `/proc` assertion failed once.

The main headless build took **0.54s**, confirming cache reuse. Renderer builds
took **2m42s** and **3m57s**. The remaining bottleneck is execution on the shard
that also owns pressure and other qualification workloads. Deterministic routing
now gives that shard one of four identity buckets and the other shard the
remaining three. Every execution still occurs exactly once. This changes the
current headless allocation from401 to196 units and renderer from381 to176;
it is not a measured end-to-end speedup yet.

The local controller stopped after **20m28s** on its disk-growth guard. A second
**5.16GB** executable archive contributed to exceeding the12GiB allocation.
The correction authenticates the existing archive in place and avoids duplicate
staged evidence bodies on the same filesystem. Fresh storage admission and
independent Source review remain required before the next cycle. No protected archive, evidence or compiler target may be
removed. Current package/application DATA authenticates unchanged original
components; it does not pass the failed normal or hosted checks.

The editable successor is `gz-sim-r14-workspace-metadata-20261216`, based on
`97ce797e`. Implementation and regression corrections have independent Source
review. Finish the whole documentation/failure batch before one affected final
cycle. Keep the original sub-30-minute deadline, fresh execution and strict
coverage. Main remains `eb756a08`; Fuel and the persistent demo are unchanged.

## Previous checkpoint preserved

# Current R14 work: distribute hosted coverage across standard runners

R14 remains unaccepted. Hosted attempt24 at `ae9a6c24` ran from
2026-12-16T09:02:16Z to09:29:51Z (**27m35s**) and failed. All three Rust
coverage producers exhausted their work budgets. Builds took **5m45s headless,
7m48s core renderer and10m16s companion**. Completed diagnostic transcripts
contain no failed Rust test result. Long physics cases occupied the four runner
slots: one exact case took232.06s/290.64s on the renderer hosts, while coarse
multi-case harnesses were still running at the deadline. Preparation/listing timestamps are consistent with queueing behind long work;
individual admission wait times were not recorded. The larger executable caches
were saved; their next-run effect has not been measured.

Ordinary verification ran573 Python tests in70.345s and found three errors from
one new cache test placed in the wrong class. The unchanged test now belongs to
the class that provides its fixture helper. Local verification stopped before
tests after125.100s: its retained-image reader expected PNG, but the six pinned
screenshots contain JPEG data despite their `.png` names. The corrected reader
validates the actual JPEG image and dimensions. Original files and failures are
preserved; neither correction is a successful qualification result.

The current implementation extends the existing CI producer/aggregation path to
two standard-runner shards per coverage cohort. Every execution unit must belong
to exactly one shard. The final aggregate must authenticate the full union,
matching compiler objects and fresh RAW data before applying the unchanged
workspace, per-crate and changed-line coverage gates. The companion cohort
remains independently produced and checked. The original deadline includes queue
and setup time, object transfer, aggregation, cleanup and evidence retention;
incomplete or late results fail. No speedup is claimed before measurement.

Finish the whole implementation, meaningful regressions, documentation and
independent Source review before the next consolidated cycle. The successor is
editable; no new verification or cleanup has started. Main remains `eb756a08`.
Preserve Fuel, the persistent demo, pending/frozen trees and existing evidence.

## Previous checkpoint preserved

# Current R14 work: share case capacity and retain useful executables

R14 is not accepted. Exact `3482b961` passed the normal staged hook in
**19m56.742s**: headless 4,374 tests, renderer 3,785 and Python 569, with strict
coverage. Package preparation took **268.641s** in parallel and independent
package DATA passed. Clean installation and application qualification returned
zero in **333.191s**, including the installed RGBD/XYZRGB wire test in **3.59s**,
41 finite examples and actual browser Resume, Pause, Reset and owned shutdown.
The independent application review record missed the common deadline; it is not
recorded as an accepted DATA closeout. The persistent owner demo was untouched.

Hosted run [49750112684](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/49750112684)
failed in **27m27s**. All three coverage roles exhausted their work budgets;
ordinary passed. Completed diagnostic archives show no failed libtest result.
Full builds took **5m56s headless, 7m15s core renderer and 10m47s companion**.
Headless reused 584 libraries and 311 executables but rebuilt 83 executables;
each renderer reused 710 libraries and 270 executables but rebuilt 137. Those
are measured component results, not a successful full-cycle speedup.

The independent local evidence reader also failed twice: stale commit-message
assertions, then a missing `tomllib` binding in its extracted validator namespace.
Both failures and original readers remain retained. Separately named corrections
have Source review; no local DATA pass or official hosted audit is claimed.
The original attempt23 deadline is closed and is not renewed.

The bounded correction in `gz-sim-r14-shared-case-budget-20261216`, over exact
`3482b961`, makes the three already isolated CLI example families share the
existing four-process admission budget directly on hosts with at most four CPUs.
Each actual libtest case keeps its own subprocess, exact arguments, original
working directory and environment, and fresh RAW counters. Other original modules
retain their process boundaries. Larger-host execution is unchanged. This removes
the two serial parent queues without increasing the shared concurrency ceiling.

Build-cache admission retains up to 6 GiB of headless executables and 8 GiB of
renderer executables; ordinary remains capped at 256 MiB. The current graph and
priority filters, upstream cache actions, keys, resource guards, save deadline and
fresh execution requirements remain. No compiler product or evidence is deleted.
The current saved caches total 5,391,636,545 compressed bytes. The larger saves'
compressed size, quota fit and runtime benefit remain unmeasured until the final
cycle; no paid capacity or manual cache eviction is selected.

Finish the implementation, regression code, documentation and independent Source
review before one affected verification cycle. Batch real failures before reruns;
reuse unchanged component evidence only when the existing gates authenticate its
complete input closure. Main remains `eb756a08`; preserve Fuel, pending/frozen
trees, compiler products, archives, receipts and the live demo.

## Previous checkpoint preserved

# Current R14 work: share scene integration-test compiler units

R14 remains unaccepted. Exact `4d357b34` passed its full local normal in
**21m18.828s**: headless 4,374 tests, renderer 3,785 and Python 565. Its independent
local DATA audit and all four package components passed. The original attempt21
browser proof failed at its finite deadline before any browser interaction;
that failure remains preserved.

Affected attempt22 reused only those authenticated, unchanged local/package
results and ran a fresh app and hosted workflow under a new common deadline.
The app passed in **235.158s**, including the installed wire test in **3.57s**,
41 finite examples, Resume/Pause/Reset acknowledgements and owned launcher exit0.
Its browser proves world controls and shutdown; RGBD/XYZRGB publication is proved
by the wire test. The first reuse admission refused the original audit report's
mode0664 before creating a container; the corrected attempt used a byte-exact0600
copy and retained the refusal. Hosted run
[49742041161](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/49742041161)
finished failed at **2026-12-16T07:42:23Z**: all three coverage jobs exhausted
their budgets. Core-renderer also exposed an IMU no-acquisition retirement fixture
with a 16-iteration poll; the correction uses its original five-second deadline,
including listener setup, with unchanged acquisition/hold oracles. Full hosted
builds improved to **8m27s headless, 9m08s core-renderer and 10m01s companion**;
this cache improvement is insufficient for acceptance. No unchanged retry is selected.

The bounded correction in `gz-sim-r14-shared-test-suites-20261216`, over `4d357b34`,
consolidates scene integration targets into eight suite binaries while retaining
standalone targets and every original module body. The executor must still run
each original module in a fresh subprocess with the same cases, numeric oracles,
coverage and deadline guards. This targets redundant compiler/linker work, without
claiming a measured speedup before final verification.

Compiler-storage identity projects only the scene manifest's integration-target
layout onto its authenticated pre-suite baseline. All remaining manifest semantics
must exactly match that baseline; dependency, feature, package, build, library,
example and profile changes still select a different namespace. Cargo receives the
full current manifest and fingerprints the actual suite units. Full Source,
metadata and evidence authentication also retain the current manifest bytes.
No compiler fingerprints, product timestamps or cached test results are rewritten.
Complete implementation, regression Source, documentation and independent review
before one consolidated required cycle. No checks have run on this correction.
Main remains `eb756a08`; Fuel, the persistent demo, compiler products, original
failures and pending/frozen worktrees remain preserved.

## Previous checkpoint preserved

# Current R14 work: reclaim compiler capacity after pressure tests

R14 remains unaccepted. Exact candidate `12da2b4f` passed the complete local
staged hook in **21m21.500s**; its controller and parallel package chain finished
in **21m24.333s**. Headless passed 4,374 tests, renderer 3,785 and Python 561;
strict coverage, pressure courses and auxiliary wire checks passed. Package
DATA review also passed. These component results remain valid recorded outcomes.

Hosted run [49727642897](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/49727642897)
finished failed in **27m34s**. Ordinary checks passed, but all three coverage
jobs exhausted their budgets. The completed renderer diagnostics identify a
regression: Cargo retained a two-worker limit after pressure tests finished.
Full builds took 14m15s and 14m20s, with 534 executable rebuilds and only 45 fresh
executables. All four hosted renderer pressure courses passed, but too little
time remained for the primary and CLI test targets. No Rust assertion failure
appeared in these two complete ZIPs; the headless ZIP is incomplete.

The bounded correction in `gz-sim-r14-adaptive-compiler-allocation-20261216`, over
`12da2b4f`, returns each pressure worker's CPU slot to Cargo after its process is
reaped. Use Cargo's existing jobserver protocol on four-CPU hosts; preserve the
larger-host path, exact test rosters, compiler safety settings and resource guards.
The same executable-cache budget and priorities now select outputs from the
current completed Cargo graph before older variants. In the measured cache,
unreferenced variants consumed 46% of the budget; filtering them would retain
100 more current executables. This changes archive admission only and deletes
no compiler products. Its restore benefit begins after a corrected cache save;
the first verification cycle must include its actual cache state and timing.
Complete implementation, regression code, documentation and independent Source
review before affected verification. No tests have run on this correction.

Two final-proof failures also remain: the independent local auditor reached its
16 GiB read allocation during its final custody check, after all four RAW
comparisons passed; and the finite browser showed an event-queue closure before
control/shutdown proof completed. Original failures, outputs and the stopped
qualification container remain preserved. The audit correction must authenticate
existing results without replaying passed workloads. No successful whole-cycle
throughput is claimed. Main remains `eb756a08`; Fuel, the persistent demo,
compiler caches, evidence and pending/frozen worktrees remain protected.

## Previous checkpoint preserved

# Current R14 work: cache invalidation and deterministic test fixtures

R14 remains unaccepted. Exact candidate `b08de465` completed its local normal
with failure in **21m50s**, without a budget or resource-guard fault. Hosted run
[49714470576](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/49714470576)
finished failed in **27m24s**: all three coverage jobs exhausted their work
budgets. All eighteen failed or incomplete attempts remain failed. Main remains
`eb756a08`; no exception from an earlier phase applies here.

The complete failure batch contains three test issues: a stale coverage callback
mock, non-atomic destructor-marker publication, and an IMU fixture that fenced
an auxiliary listener without fencing the server's actual demand state. Their
isolated corrections retain mandatory runtime calls, process/reaping oracles,
the existing five-second demand deadline and full acquisition/lifecycle checks.

Hosted compiler caches restored 4,519 authenticated unchanged file timestamps,
but coverage builds still took 11m56s headless, 9m36s Core renderer and 13m34s
companion renderer. The companion rebuilt 578 executables while reusing 706
non-executable artifacts. The correction fills unused executable-cache capacity after priority binaries
and authenticates unchanged canonical schema directories before normalizing
their timestamps. Existing cache records can use this narrow directory path;
additional executable reuse requires a new cache save. The precise contribution
of directory invalidation and successful whole-cycle timing remain unmeasured.

Work continues only in `gz-sim-r14-callback-correction-20261216`, over `b08de465`.
Complete implementation, meaningful regression code and independent Source
review before one consolidated final cycle. Reuse compiler products, execute
fresh checks and retain strict coverage, exact hosted CI, audits and installed
application proof under the original common deadline. No successful throughput
or acceptance is claimed. Fuel, the persistent demo, frozen trees and original
evidence remain protected; no unchanged retry or paid capacity is selected.

## Earlier checkpoint

# Current R14 work: parallel verification scheduling

R14 remains unaccepted. The latest exact candidate, `f6108bad`, failed its
local verification budget after 25m33s. Hosted run `49708310208` finished failed
in 27m12s: ordinary checks passed and all three coverage jobs exhausted their
budgets. These are failures, not successful sub-30-minute qualifications.
All seventeen failed or incomplete attempts remain preserved; Main is unchanged
at `eb756a08`. No finite application or success reader ran for this attempt.

Completed local diagnostics found no Rust assertion failure; 555 Python tests
passed in 104.379s. Builds took 5m07s headless and 5m21s renderer. The half-ms
pressure matrices took about ten minutes each. Early invalid-input admission
reduced the renderer fold negative case from 96.28s to 0.05s. The first hosted
cache restore had no new timestamp context, so warm reuse remains unmeasured.

The isolated correction removes the renderer's unnecessary wait for auxiliary
headless qualification and extends the existing prepared-test executor to run
independent primary roots in parallel, longest first, within the shared process
budget. Every test root, Cargo runtime context, numerical course, strict coverage
gate and fresh RAW requirement remains. Finish this implementation, regression
code and independent review before the next consolidated affected verification.
Do not extend the failed deadline or modify its frozen Source and evidence.

## Previous checkpoint preserved

# R14 handoff: installed RGBD and colored point clouds

The latest completed qualification, attempt 15, failed. Local normal returned
and reaped 1 in 1,351.641588 seconds (22m32s). Its 545 Python tests passed in
152.346 seconds and the Rust profiles completed, but Root stopped the finite
application during the Python wire-client qualification's listener guard. The
owner's listeners stayed unchanged. Future application start/stop must be
scheduled outside that guard; no listener check is relaxed.

Hosted run 49691264996/1 at unqualified `f806ef2949e8ffa3a5f3bcca9d0ca885d44e815d`
finished failed at 2026-12-16T01:43:55Z. Ordinary passed; all three coverage jobs
exhausted their shared budget despite restored build caches. Primary preparation
took 16m29s headless, 11m41s Core renderer and 10m45s companion renderer. One
companion camera fixture failed because `/bin/cat` receives the parent's PID as
a filename and may exit before capture is pumped. Completed channels found no
other failed test rows; incomplete profiles remain failed.

The current bounded correction replaces actual no-Ready acquisition fixtures
with a holding peer and rejects known output-directory collisions before costly
cloth and fold simulations. One cloth output-error test alone took 475.63 seconds;
the analogous fold case has four collisions. Physical courses, numeric oracles,
final atomic publication checks and strict coverage remain required. The complete
Source, regression and documentation batch is independently reviewed before one
consolidated verification cycle. No successful throughput result is inferred.

Attempt 15's package build completed in 365.337457 seconds. Its installed wire
case, all 41 examples, actual browser Resume/Pause/Reset and owned shutdown passed
as components; the finite caller returned/reaped zero in 302.915509 seconds.
These do not qualify a changed Source or the failed whole window. No success
collectors ran on a failed qualification. All fifteen original attempts remain
preserved, and R14 remains unaccepted.

The next nine independently reviewed obsolete private Docker build-cache records
were removed in 2.546686 seconds. Actual free SSD increased from 68,854,992,896 to
92,681,453,568 bytes. Fuel, images, containers, the persistent demo, pending trees,
compiler targets and evidence remained unchanged. A later launch still requires
fresh resource admission; cleanup receipts and consumed IDs are retained.

## Previous checkpoint preserved

Attempt 14 is fully failed and retired. Local Root returned 1 in
1,327.2306357 seconds (22m07s), without faults; its normal controller returned
and reaped 1 in 1,324.0787264 seconds. The 545 Python tests took 157.595 seconds
and found the same eight role/event failures from one stale path expectation.
One headless wire test also timed out waiting for its first 1 ms Clock after
revision 0; no Clock was observed. The retained stage has 4,320 members and
21 missing items. No success readers ran; whole-profile strict results remain
unknown. Hosted run 49684860651/1 finished failed at 2026-12-16T01:02:52Z:
ordinary found the same fixture class in 58.802 seconds, all three coverage jobs
exhausted their 1,740-second shared budget, and aggregation failed. Completed
companion evidence also found one worker-fixture failure (33 other cases passed):
a queued BrokenPipe diagnostic was returned where the test expected immediate
Closed after shutdown. Captured headless and Core-renderer channels contained no
failed test rows; this does not qualify their incomplete whole profiles. Hosted
primary builds took 21m09s headless and 17m48s companion renderer.

The next isolated Source batch fixes that expected member with `os.path.relpath`
and adds the optional Clock route to the existing same-sender temporary-publisher
matching guard. The original five-second deadline, first-1-ms oracle and canonical
Clock validation remain unchanged; no product behavior or test workload changes.
Source review proves the missing readiness guard, while the original timeout's
cause remains unknown. The third fixture correction
allows at most one specific queued Shutdown BrokenPipe before requiring immediate
Closed, and adds actual PIDfd reap and diagnostic-join assertions. The existing
invalid-MAX, ZERO timeout, five-second later reap and closed-input checks remain
unchanged. This follows the Source contract for retained diagnostics; the exact
worker scheduling interleaving remains unknown. All three corrections are
independently Source-reviewed and unreleased; they do not upgrade any failed result.

The package, pressure and finite application components described below remain
completed components, not phase acceptance. Cache uploads now retain 733,112,981
headless bytes and 860,852,692 renderer bytes: approximately 1.594 GB together,
compared with the previous 11.296 GB. This measures a footprint improvement,
not a passing whole-window speedup. Reviewed cleanup of 13 obsolete private
Deb/APT/config build-cache records returned zero in 5.232263619 seconds,
restoring free SSD space from 69,871,525,888 to 88,626,442,240 bytes. Images,
containers, Fuel, the demo, pending trees and evidence remained protected. The
80 GiB initial floor was restored at that observation; a new launch still requires
fresh admission. All fourteen failed or incomplete attempts remain preserved.
R14 is unaccepted. Finish the whole Source batch and independent review before
one affected final verification cycle.

## Earlier checkpoint within attempt 14

Attempt 14 is active on reviewed tree
`cb706755628170557b713643ee02537d483ef903`, draft
`ae08f60f5ad2aee2b0593025e267457f347da9ca`, started at
2026-12-16T00:35:35.858693Z. Its original deadline is 01:05:34.792440Z.
Local normal qualification is still pending. Hosted run 49684860651/1 has an
ordinary-job failure: 545 Python tests took 58.802 seconds and reported eight
role/event subcase failures from one stale absolute-path assertion. The helper
correctly writes workspace-relative archive members. The next isolated Source
correction changes only that expected self-member to `os.path.relpath`; it is
independently reviewed but unreleased. Remaining coverage jobs and the complete
attempt outcome are unknown. Root will batch any other actual failures before
rerunning affected checks.

The fresh package's build, assembly, extraction and relocation components all
returned zero. Build time was 354.5995 seconds: cache copy 46.9548, control 128.766,
helpers 140.982, simulator 19.018 and worker 16.348 seconds. The installed manifest
contains 1,673 files. Fresh Source closure accounts for 4,526 files and
180,450,137 bytes; native harness builds finished in 5m55s headless and 6m12s
renderer. All four pressure cases passed: headless 632.79/283.44 seconds and
renderer 632.67/289.34 seconds. These component results do not establish a normal
or strict-coverage pass. A later launch still requires fresh 80 GiB initial SSD
admission; approximately 70 GB is currently free, below that floor. A further
cleanup plan is Source-only; no deletion or new launch is implied.

The finite application caller returned and reaped zero in 417.4831967 seconds
without faults and with its final guards passing. The installed wire case passed
in 5.53 seconds and all 41 retained examples completed. Browser tab 33 displayed
the world and acknowledged Resume (epoch 0, 1,000,000 ns, unpaused), Pause (epoch 0,
68,464,000,000 ns, paused), and Reset (epoch 1, 0 ns, paused). The owned launcher
exited zero. The stopped qualification container reported exit 137 for its idle sleep PID 1;
this is separate from the successful application exit.
The first stop guard incorrectly expected a writable control mount and refused
before writing; the corrected read-only identity guard then stopped the container.
The refusal remains a refused method, not qualification. The temporary tab closed
and the owner's persistent demo remained running.

R14 remains unaccepted. No whole-window speedup or passing final qualification
is claimed, and all thirteen previous failed or incomplete attempts remain
preserved. The frozen active tree is unchanged.

## Earlier checkpoint: attempt 13

The thirteenth attempt is failed at unqualified commit
`89bf7d6858a702d38bfd543faee1ee7c9829643d`. Its local controller stopped before
starting the Git hook or normal tests: preservation of the 1,145 referenced
executables exceeded the archive's 8 GiB reservation. The incomplete archive and
original executables remain preserved. Package build, assembly, extraction and
relocation completed; the application did not run in this attempt.

Hosted run 49678335507/1 finished failed at 2026-12-16T00:22:15Z. Ordinary passed;
all three coverage jobs exhausted the shared deadline and aggregation failed.
Successful cache uploads still held 6,778,800,395 renderer bytes and
4,517,801,909 headless bytes. The later inventory retained only headless.
Source review found why the exclusion fix missed: the pinned cache action emits
workspace-relative archive members, while the helper emitted absolute exclusions.
The corrected regression models the action's relative manifest, including paths
outside the workspace. Physical file custody remains checked with absolute paths.
No physical compiler products or evidence are deleted by cache-save filtering.

The next bounded correction binds exclusions to the trusted workspace. The local
preservation procedure reserves up to 33 GiB for at most 32 GiB of executable
inputs and requires 80 GiB free SSD space initially, within the same overall
29 minute 59 second deadline. Reviewed cleanup of five obsolete Docker build-cache
leaves recovered 27,601,960,960 bytes without changing Fuel, images, containers,
pending trees, evidence or the persistent demo. All thirteen failed/incomplete
attempts remain failed. R14 is unaccepted; throughput is unproven. Finish the
whole correction and independent review before the affected final checks.

## Earlier checkpoint

The twelfth cycle is FAILED at exact311a5071527496b583fa1cc2c08b8a4f6415edd0.
Hosted49664849050/1 was fully terminal23:04:19Z: ordinary passed; three coverage
jobs exhausted their budgets and aggregation failed. All three compiler-only
saves completed in45–82s, but later cache inventory retained only two renderer
archives of6,778,841,535 and6,778,879,333 bytes; the saved headless cache was absent.
A new sibling branch cannot restore those caches. Local Root returned1 after
953.740s after actualSIGTERM, senderUNKNOWN and no resource faults. Its normal
result is missing/UNKNOWN; partial stage has3,302members/520missing. Successful
normal readers and local/official DATA were not run. Historical pressure cases
passed287.04/288.49s; bothhalf-ms cases were interrupted. Builds6m28/6m46.

The installed package and application component passed separately: all five
release ELFs, assembly/extraction/relocation,41examples, installed wire5.49s,
browserworld/Resume/Pause/Reset acknowledgements and ownedlauncher/container
shutdown. Finitecaller returned0/reaped in370.293s without faults. ExactPNG and
completed build provenance remain in the main-integration candidate. The owner
demo remains running; temporarytab32 closed. These facts do not accept R14.

Current correction bounds compiler-only cache footprint, preserves libraries,
metadata/proc macros/build scripts/dependency sources, and omits final executable
ELFs from future archives without deleting local products. The companion reuses
the existing Core-renderer fallback instead of saving another duplicate archive.
A standard authenticated workflow_dispatch trigger on the existing review branch
runs all five fresh gates with a new API-created workflow deadline; it does not
renew a failed run or reuse status/evidence. Source, regression code and whole
independent review precede one consolidated cycle. Mandatory hooks, strict
coverage, actual package/application proof and all guards remain required.
The runtime Rust/Zenoh/schema/RGBD scope is unchanged. No new version is selected.

The candidate is based on unqualified311a5071, which already includes current
Main eb756a08e759ea049397f28b0507f05151903734. Previous candidates, all twelve
failed/incomplete windows, Fuel and all original evidence remain preserved.
A prepared continuation never forked: group-writable generated procedure code
was correctly refused, then permissions corrected; no new test job started.
Its reviewed native-session launcher and bounded executable-preservation steps
will be rebound to this complete correction. Their effectiveness remains unproven.

## Previous checkpoints

The eleventh consolidated window failed. At reviewed tree62366a0de69d4d2b1664a2651c144c789e282df4
and draftac7e8caf30d1a7a602c8a939294d67cb52689eed, the normal hook returned and
reaped1 in1,399.207 seconds (23m19s), without guard faults. Its539 Python tests
finished in115.177 seconds with exactly two fixture errors: the new miniature
retention contract lacked profile fields, and a positive staged fixture lacked
both required Cargo metadata files. The hosted ordinary job found the same two
errors in83.112 seconds. No additional failing assertion was found in retained
normal evidence. The separately reviewed next patch completes those fixtures;
production admission and every negative control remain unchanged.

Both local native profiles completed reports and metadata. Builds took7m45s
and9m55s, versus13m29s/17m25s in the preceding CGU256 attempt. Pressure cases passed:
headless630.24/254.77 seconds, renderer577.85/271.54 seconds. These component gains
do not establish a successful whole cycle. The staged packet remains
checks_failed/partial, with4,334 members and two missing downstream ordinary
components (Rapier-runtime evidence and Python-wire result). LLVM warnings for
4,781 and6,182 mismatched functions remain unresolved and unwaived. No success
summary or independent local/official DATA ran.

Exact hosted CI49653127249 was fully terminal FAILED at22:03:58Z. Ordinary failed
on the two fixtures; all three coverage producers exhausted their shared budgets,
and aggregation failed. Original job logs and failed artifacts remain diagnostic
evidence. Successful collection and Main publication were not performed.

The installed package, finite Ubuntu controls and installed wire test completed.
The actual browser rendered the red-cube world and displayed explicit Resume,
Pause and Reset acknowledgements; Reset reached epoch1, zero clock and pausedtrue.
Screenshots are retained. Initial visible-page creation timed out, then the same
loaded tab was bound and lower screenshot capture succeeded; no cause is inferred.
The owned launcher printed its exit0 marker. Both outer execution sessions ended
143 with empty signal traces, and the finite caller did not retain its final
result; cause remains UNKNOWN. Whole application qualification is therefore
INCOMPLETE. A separately reviewed exact-CID retirement completed0 within the
original deadline, preserving the owner demo. Temporary tab31 closed.

The next candidate completes the two incomplete test fixtures and corrects
compiler-only CI cache saves. Save-only filtering excludes other incompatible
namespace directories from the archive while retaining them on disk. Existing
v1 restore/save paths remain compatible; compression uses zstd level1. The
selected namespace is bound to the completed guardian; foreign options, unsafe
paths and unknown entries are refused. Runtime tests, coverage evidence and
acceptance results are never reused from compiler caches. Performance remains
unproven until the complete cycle finishes.
The seven-package mixed optimization policy, scheduler fix, safety checks,
workloads, numerical oracles, strict coverage and all cleanup reserves stay.
The diagnostic tracer is no longer selected for the next Root release; maintained
Root/caller procedures run directly, with all resource/PID/deadline guards intact.
The old interrupted traces remain preserved; this is not a proved signal fix.
Root alone watches the original invocation and active locator.

The candidate is based on unqualifiedac7e8caf30d1a7a602c8a939294d67cb52689eed.
The held two-fixture correction has independent Source clearance. No checks ran
during correction; final Source/procedure readback and fresh capacity/API
admission precede one consolidated affected rerun. Separately reviewed cleanup
50ce5bdf removed exactly18 obsolete private immutable BuildKit records in8.010s.
Available space increased29,871,587,328 to82,060,431,360 bytes (76.4GiB). All78
Fuel ancestry records, images and containers were excluded and preserved. Fuel, demo, pending/frozen trees, ELF/RAW/archive evidence
and every failed attempt remain protected. R14 is unaccepted; Mainc999f332.

Current integration: Main advanced to `eb756a08e759ea049397f28b0507f05151903734`
with the qualified humanoid return-impact change. A conflict-free unqualified
merge parent `6fb2456d12833405a99d1db0255c77032b030d00` includes both exact Main and the
prior R14 draft. The reviewed cache/fixture correction is adopted unchanged.
Integration Source review is clear; final verification remains pending. This record
does not upgrade the eleven prior failed attempts.

## Earlier qualification checkpoints

The tenth consolidated attempt failed at reviewed tree
2c5343f796c6af4145b143a6804de877af0ecca3, draft90d2d3f8920a872f87df6c9e1360deee451e98c2.
The normal hook returned and reaped exit1 in1,531.224 seconds (25m31s), with no
guard faults. Its actual failure was budget exhaustion and profile cancellation;
no non-budget failed-test marker was found in the retained logs. All535 Python
tests passed in99.500 seconds. Headless compilation took13m29s, renderer17m25s.
Headless pressure passed587.36/218.69 seconds; renderer historical passed269.82
seconds, while renderer half-ms remained incomplete. The staged packet is
checks_failed/partial, with4,334 retained members and267 missing artifacts.
The8,061 function-mismatch warning remains unresolved and unwaived.

Exact hosted CI49640092093 was fully terminal FAILED by20:58:08Z: ordinary passed,
all three coverage producers failed with budget exhaustion, and aggregation failed.
No normal success summary, local/official DATA or hosted success collector ran.
GitHub REST returned quota403 with a reset23 seconds beyond the original shared
deadline. Access returned only after that window, for diagnostic failed-log reads;
this does not renew qualification or make the attempt successful.

Package components passed. Clean Ubuntu41 controls, the finite R14 control and
installed RGBD/XYZRGB lifecycle test passed; the latter took5.62 seconds. The
finite caller returned and reaped0 in330.302 seconds, with no guard faults, an
actual launcher exit0 and the owned qualification container stopped. Browser proof
remains INCOMPLETE: webgl2/Waiting was observed, but screenshot and state/log calls
timed out. No visible world or control proof was captured. Temporary tab30 closed;
the persistent owner demo remains running by actual readback.

The next bounded correction retires the unsuccessful CGU256 policy. It prepares
default test optimization1, explicit CGU16 and optimization2 overrides for seven
named numerical packages using maintained Cargo configuration. All assertion and
overflow checks, numerical/reset/contact oracles, workloads, rosters and strict
coverage gates remain. CLI controller/capture and other packages remain atopt1;
there is no claim that pressure runtime is unchanged. Actual package/profile
admission and a real mixed-package Cargo regression must bind the policy.
Performance, including the cold rebuild, remains UNPROVEN until final measurement.

A separate scheduler correction isolates a successful command's shorter deadline
from unrelated sibling jobs while retaining the common deadline, admission cap,
cancellation and each command's cleanup guard. This API defect was identified by
Source review; the observed25m31 cutoff alone does not prove it fired. That cutoff
matches the29-minute verifier cap minus120-second supervision and90-second staged
retention reserves. Those reserves remain required.

The candidate is based on unqualified90d2d3f8920a872f87df6c9e1360deee451e98c2.
Implementation, meaningful regressions, documentation and independent Source
review precede the next single verification cycle. No checks ran during this
correction. The tenth window ended with23,747,559,424 bytes free. A further independently
reviewed native cleanup of20 obsolete private immutable BuildKit records completed
in7.750 seconds, restoring76,596,797,440 bytes (71.34GiB). Its scope was eight old
package-install layers, eight repository-configuration layers and four cached
Debian-package COPY layers. All selected records are gone; Fuel's78 protected
records, images, all containers and the running demo are unchanged. Host archives,
RAW, referenced ELFs and pending/frozen trees were not removed. Fresh64GiB/API
admission remains required before launch.
Fuel, pending/frozen trees, the live demo, original logs/RAW and referenced ELFs
remain protected. R14 is unaccepted; Main remainsc999f332.

## Earlier qualification checkpoints

The ninth consolidated window failed. The normal hook returned and reaped exit 1
in 1,471.025 seconds (24m31s), with no guard faults. Its only native failure was
the motor/reset fixture's one-shot WebSocket upgrade: HandshakeIncomplete at
local_robot_operator.rs:208; that harness had 23 passes and one failure in 3.60
seconds. All 535 Python tests passed in 104.084 seconds. All four pressure cases
passed: headless 575.35/251.88 seconds and renderer 558.74/270.46 seconds. Local
headless compilation took 10m13s and renderer 11m39s. The Root signal trace ended
with exit 1 and observed no SIGTERM; the eighth window's signal cause remains
UNKNOWN. Original failures and diagnostics are preserved.

Hosted CI49629000628 was fully terminal by 20:04:03Z: ordinary succeeded, all three
coverage producers exhausted their shared budget, and aggregation failed. The
retained hosted coverage logs had no completed test-build footer before the
22m25s work cutoff; compilation was the blocking component. No success collector,
independent local/official DATA or Main promotion occurred. Passing local pressure
components do not qualify the failed hosted run or prove whole-run throughput.

Package components returned 0. The first finite application caller failed in
46.019 seconds because the diagnostic umask 077 denied control-file traversal.
The independently reviewed correction restored the normal umask 022 under the
same original deadline: its wrapper returned and reaped 0 in 528.614 seconds,
with no guard faults or SIGTERM, a launcher exit-0 marker and the owned container
stopped. Browser proof remains INCOMPLETE: Waiting, screenshot/focus timeouts and
canvas-only accessibility observations supplied no visible world/control proof.
Wrapper success does not complete that browser gate, and no waiver applies.

The next bounded batch combines the reviewed test-only peer-readiness correction
with explicit test codegen-units 256 and restored diagnostic permissions. Scene
observations reuse the maintained bounded read-only status connector; regression
Source forces closed upgrades before status and the original single step, with
all motor/reset/numeric/wire assertions retained. Codegen partitioning targets the
observed compile bottleneck while retaining opt2, debug assertions, overflow
checks, all workloads and strict gates. Compile and runtime effects are UNPROVEN;
the changed profile contract selects a cold namespace inside the same deadline.
The candidate is based on unqualified a2068197a9a05b73965afc29f8f7d0880d448e7c;
whole Source review and new verification remain required. No checks ran during
this correction batch.

The retained storage checkpoint after the corrected caller was 74,639,597,568
bytes, above the 64 GiB initial floor; fresh admission remains required. The
completed native cleanup checkpoint was 85,083,987,968 bytes. Preserve current
end-to-end products, old7f products, the third release-cache origin, original
archives/logs/RAW, Fuel, the persistent demo and pending/frozen trees.

## Earlier qualification checkpoints

The eighth consolidated window failed. Exact hosted CI49616855449 was fully
terminal by 19:04:37Z, about 28m39s after the window started. The ordinary
Python batch ran 535 tests in 70.961 seconds
and failed exactly three profile-rejection subcases because earlier intentional
failures left aggregate outputs behind. All three coverage producers exhausted
the shared 1,740-second budget; their compiler-only caches were saved. Root
returned 1 after 1,450.346 seconds, interrupted by signal 15 with no guard faults.
No final normal result exists, so the actual normal outcome remains UNKNOWN.

Cold test-profile compilation took 11m18s for headless and 14m45s for renderer.
The fresh package build took 288.363 seconds (4m48s), and installed wire checks
passed in 5.67 seconds. Package components returned 0. The clean wrapper was
interrupted by signal 15
after 391.401 seconds with no guard faults. The browser rendered the world and
acknowledged Play, Pause and Reset, but shutdown remains UNVERIFIED: no launcher
exit-0 marker exists, and the stopped qualification container exited 137. Source
cross-kill analysis has not established the signal sender or cause. These partial
observations are not application acceptance; original failures and warnings stay
preserved. No local or official DATA or Main promotion occurred.

Observed opt2 headless pressure components took 581.37 seconds (half-ms) and
219.00 seconds (historical), compared with retained opt1 times of 960.75 and
434.18 seconds. Renderer historical time was 267.05 seconds versus 457.23 seconds;
its half-ms result is UNKNOWN. These lower component times do not establish a
successful whole verification run or isolate optimization as their sole cause.

The reviewed fixture-only correction restores original producer input, confirms
that no completed aggregate index exists, and retires only its temporary coverage
and ordinary output directories between intentional refusals. Original ci-inputs
and all production freshness guards remain intact. The candidate is based on
unqualified 2c963cbd77b6b540b66ee99bde57e90474699c26. Its checks and acceptance
remain pending; no tests or lint ran during correction.

The storage blocker is resolved. Reviewed native BuildKit cleanup completed with
exit 0 in 8.653 seconds; all 29 selected obsolete private immutable cache records
are gone (four earlier leaf seeds plus 25 remaining records). Free space is now
85,083,987,968 bytes (79.24 GiB), above the required 64 GiB initial floor. Earlier
zero-byte parent removal, four-leaf removal and failed metadata-continuation
records remain preserved. Fuel and ancestor metadata, images, containers and the
owner's running demo are unchanged; no ELF, archive, RAW, Source or pending tree
was deleted. This resolves capacity and establishes no passing verification.
A finite signal trace is prepared to investigate the unknown SIGTERM within the
original deadline, with all existing cancellation and resource guards retained.

## Earlier qualification checkpoints

The seventh consolidated window remains failed and unaccepted despite its first
successful full normal hook: exit0 in1,444.387seconds (24m04s). Package components
also returned0. The affected clean application correction returned/reaped0 in
332.875seconds; installed RGBD/XYZRGB acquisition/pause/reset/worker retirement
passed in3.65seconds, and the rendered viewer produced explicit server Play,
Pause and Reset acknowledgments before owned launcher shutdown returned0.

Exact hosted CI49603814848 failed all three coverage producers at their shared
budget; all jobs were terminal by18:01:21Z. Local DATA did not execute: its late
launch was refused before child dispatch by the original deadline guard. No
hosted success collector or official DATA ran, and Main remainsc999f332. The
normal and application components do not complete the phase or transfer proof
to changed Source. Original failures, the first clean SIGTERM with unknown cause,
queue-overflow observations and unknown/unwaived coverage warnings stay preserved.

The independently reviewed next candidate selects instrumented test optimization
level2 with debug assertions and overflow checks explicitly enabled. Its strict
profile contract, evidence admission and auditor bindings agree; every workload,
numeric oracle, roster and coverage threshold remains required. Effectiveness
is UNPROVEN. The changed hashed contract deliberately selects a cold compiler
namespace; rebuild time and additional disk use remain inside the same deadline
and resource guards. No warming or retry is hidden outside reported durations.
This candidate is based on unqualified369ba8502219fc21422a6034b8d1a8e63777af1d;
new normal/hosted/audit gates remain pending. No checks ran during correction.

## Earlier qualification checkpoints

The sixth consolidated attempt failed before hosted companion tests: exact
CI49599207841 companion152737516256 exceeded its4minute dependency setup cap
while fetching28.2MB through the Azure Ubuntu mirror at about50KB/s. Root retired
the irrecoverably failed window; all hosted jobs were terminal by17:22:42Z.
The local Root batch returned1 after732.428seconds (12m12s), interrupted by
owned SIGTERM, with no final normal result. All original partial/failed evidence
remains preserved; there is no normal, hosted or phase acceptance.

The reviewed correction copies only the native signed Ubuntu source to a private
owned file, changes its exact known main/security mirror URI fields to official
HTTPS endpoints, and preserves suites, components, Signed-By, package upgrades
and authentication. Unknown URI fields fail closed; unrelated image repositories
stay excluded. Four-minute setup and shared29minute deadlines are unchanged.
This candidate is based on unqualified39b25cb776cb3efa0c85d6f177810d03b428f8c4;
new complete-tree verification is pending. No checks ran during this correction.

The sixth package build/assembly/extraction/manifest components returned0. Clean
installed wire acquisition/pause/reset/worker retirement passed in5.79seconds.
The clean wrapper returned/reaped0 in342.500seconds without guard faults, but
browser/application/control/shutdown proof is INCOMPLETE, NOT PASSED: no rendered
world or controls were observed before browser timeouts. Wrapper0 and the owned
launcher exit0 marker do not establish browser success. R14 remains unaccepted
and unpublished on Main; the persistent owner demo is unchanged.

Owner-authorized obsolete compiler cleanup completed with exit0:329 rebuildable
files,6,449,446,912allocated bytes reclaimed in4.687seconds. The fresh free-space
checkpoint is70,554,062,848bytes; original evidence and retained work remain.

## Earlier qualification checkpoints

The fifth consolidated attempt failed and is not accepted. Its normal hook
returned/reaped with exit1 after1,434.263seconds (23m54s). The native-free RGB
harness actually passed all28 cases in26.79seconds; its closed qualifier roster
expected25 and omitted three tests compiled from the included isolation helper.
Both local strict coverage summaries exceeded95% line/region thresholds, but the
enclosing operation timed out. Exact hosted CI49591322567 also failed: all three
coverage jobs failed and every job was terminal by17:04:53Z. All original failed
and partial results and unknown/unwaived coverage warnings remain preserved.

The independently reviewed correction retains all25 prior RGB names and requires
the three included helper cases too. Its Source census now follows that exact
included file, with omission/failure/skip/replacement refusal controls. No Rust,
workload, parser tolerance, command, deadline or gate changes are included.
This candidate is based on unqualified9405c1d85391a04103e088944b58a59dc3dff385;
new complete-tree verification remains pending. No checks ran during correction.

The fifth attempt's corrected package build/assembly/extraction/manifest components
passed in413.932seconds; the original wrong-Root adapter failure remains failed.
Clean Ubuntu installed wire and real browser/control/shutdown components passed,
with its wrapper returned/reaped0 in211.372seconds and no guard faults. These
components do not qualify the failed normal or hosted run. R14 remains unaccepted
and unpublished on Main; fresh normal/hosted/audit gates remain required.

## Earlier qualification checkpoints

The fourth attempt is failed/cancelled, not accepted. Two hosted renderer jobs
stopped before testing because downloading/unpacking a6,045,532,817byte compiler
cache exceeded the2minute restore step. Root cancelled the irrecoverably failed
attempt to avoid redundant long tests; all actual outcomes/partial evidence remain
retained. CI49587429269 fully retired16:28:02Z (586.645s afterstart); the local
Root batch retired659.361s afterstart. Normal completion was interrupted and its
wrapper produced no final normal result; no normal pass or success audit exists.

The independently reviewed correction changes the four restore caps to5minutes
inside the unchanged29minute shared hosted deadline. Existing remaining-budget
checks, work cutoffs, keys, ABI boundaries, fresh tests/RAW, strict coverage and
2minute optional save cap remain unchanged. No checks were run during correction.
The new candidate is based on unqualified2cf8ddf1c2991e33ee0f0cec0c5b3f15fcad10ee,
which includes the reviewed APT/cache corrections and all R14 product Source.
Full normal/hosted/audit/package/application gates remain pending on this tree.

## Earlier qualification checkpoints

The third consolidated attempt remains failed: normal hook1,408.773seconds
(23m29s), exact hosted CI49578008765 failed27m56s. Both local coverage profiles
completed above95% line/region thresholds; the533-case Python batch failed only
the new APT simulation fixture (134.030s locally,46.909s hosted). The corrected
fixture uses native apt-cache policy to observe candidate selection without a
package archive. No failing result is relabeled passing.

The source-bound installed package passed assembly, safe extraction and inventory
verification. Genuine clean Ubuntu checks passed41finite examples, the R14 finite
scene, and actual RGBD/XYZRGB acquisition/pause/reset/worker retirement in5.64s.
The real viewer rendered the world and acknowledged Play, Pause and Reset tozero;
owned launcher shutdown returned0. Clean wrapper369.598s, returned/reaped, no guard
faults. Initial browser snapshot/screenshot timeouts and queue-full warning remain
recorded alongside the later successful controls; no warning waiver is invented.

Hosted coverage exhausted cold-build budgets. Headless and core-renderer compiler
products were saved; companion cache saving itself exceeded its1minute limit.
The bounded cache-throughput correction has passed independent source review. All actual
checks and fresh RAW remain required. Superseded compiler-only cleanup reclaimed
another5,900,275,712bytes in11.723s; current cache, test/program executables, Source,
Fuel, live demo, pending worktrees and verification evidence are preserved.

The isolated correction candidate is based on the unqualified third draft
b8f2e74603b01c0f8039f067ca91a30646f9e73f, itself over2d208c6/Mainc999.
Its new complete-tree normal/hosted/audit/package/application gates are pending.
R14 is not accepted or published on Main.

## Earlier qualification checkpoints

The owner authorized obsolete build-artifact cleanup on2026-12-15. Root removed
4,551 unused dependency archives/compiler metadata files from an older cache lane,
freeing6,951,899,136bytes in8.904seconds. Free space rose to65.41GiB, above the
retained64GiB admission floor. Test executables, coverage data, reports, logs,
Fuel, the live demo, current R14 cache and pending worktrees were preserved.
The capacity blocker is resolved; final corrected verification is pending.

R14 remains unaccepted after two failed consolidated attempts. The corrected
normal hook returned/reaped with exit1 after1,331.39seconds (22m11s); exact hosted
CI49567552527 ended failed after28m02s. Ordinary CI passed, two coverage producers
exhausted their budgets, and the companion failed before tests because an unrelated
Microsoft APT repository returned403. Both timed-out producers saved compiler
products under the unchanged cache-admission guard; failed evidence stays failed.

The final source correction batch defers camera capture when an accepted remote
reset requires IO preparation, adds phase-specific external-test diagnostics, fixes
a group-writable cache-admission test fixture while retaining its refusal control,
and selects the runner's existing signed Ubuntu sources for dependency setup.
The original failed sources, targets, archives and evidence are preserved.
No passing corrected verification, package/browser proof or Main promotion exists.

Measured bottlenecks in the second local attempt: pressure cases900.93/887.74seconds
(15m01s/14m48s) and415.09/437.07seconds (6m55s/7m17s), running in parallel;
instrumented builds5m28s/6m08s;530 Python tests132.454seconds with four fixture-mode
failures. Release compilation including a35.10second cache copy took279.59seconds
(4m40s), versus873.45seconds (14m33s) cold. Provisional package assembly took47.21seconds;
canonical producer umask022 assembly took35.38seconds after safe extraction exposed
the original notice-mode mismatch. These component results are not acceptance.

Another full local run currently lacks the required64GiB free-space admission
floor; about59GiB is free. Additional storage or an isolated runner is requested.
No preserved data is deleted, capacity purchased, guard weakened or demo restarted.

## Earlier R14 checkpoints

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

# R13 handoff: observed fixture failures; isolated Source corrections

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

# R12 handoff — cloud backpressure policy; combined Main Source review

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

# R11 handoff — boundary regression Source complete; verification pending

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

Current successor: `/home/nkoenig/work/gazebo/rust/gz-sim-r11-boundary-regressions-20261213`.
All three failed roots and their normal, parent and partial stage records remain
frozen; exact identities are in the R11 contract checkpoint.

## Historical source checkpoint before R11 selection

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
