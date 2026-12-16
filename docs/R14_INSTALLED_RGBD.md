<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R14: installed synchronized RGBD and colored point clouds

The owner authorized implementation through completion on 2026-12-15. This is
one bounded increment toward the existing 2.0 robot-application milestone, with
at most five working days including independent review and required verification.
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

Runtime implementation is complete. Thirteen consolidated attempts remain
failed or incomplete. The latest local attempt failed during executable
preservation before its normal tests; the package components completed, while
the application did not run. Hosted ordinary passed, but all three coverage jobs
exhausted the shared deadline. R14 is unaccepted.

The current correction fixes workspace-relative cache exclusions: the pinned
cache action's manifest used relative names, so earlier absolute exclusions did
not remove executable members from uploads. Its regression must model the actual
relative manifest, including outside-workspace paths. Physical ownership and
identity checks remain absolute. The separately reviewed local archive allocation
is 33 GiB for at most 32 GiB of inputs, with 80 GiB initial SSD space. No old
executables, failed archives, evidence, Fuel or live-demo state are removed.
Whole-window throughput remains UNPROVEN until the complete corrected cycle
finishes. Main basis is `eb756a08e759ea049397f28b0507f05151903734`; this correction
is based on unqualified `89bf7d6858a702d38bfd543faee1ee7c9829643d`. See
DELIVERY_PLAN.md for actual results and preserved failures.

## Basis and explicit activation

R13 is shipped on Main `c999f33216051101fd2351418010115cecae60ad` under its
explicit owner exception. Its incomplete hosted/official gates remain waived and
unverified for R13 only; original failures remain failures. The separately
Source-reviewed verification snapshot
`2d208c6c67946064a73ec968d1bf5fa37038eea6` is an unverified ancestor contained
in this R14 candidate, not its immediate parent. The current isolated fixture correction is based
on unqualified `ae08f60f5ad2aee2b0593025e267457f347da9ca`. R14 includes the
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
The owner’s2026-12-16 allowance of45minutes supersedes the earlier30-minute
limit. One end-to-end deadline below45minutes includes setup, builds, tests, queues,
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

R14 remains unaccepted. The latest completed cycle, attempt30, passed its local
normal hook in12m58s and corrected independent local audit in48s. Hosted CI
failed one sensor-readiness assertion and two renderer execution budgets; the
whole failed cycle closed in28m10s. Earlier failures remain preserved. The next
batch uses actual publisher readiness and four hosted shards per cohort. Its
complete verification is unrun and awaits storage admission. No successful
complete45-minute verification or R14 acceptance is claimed.
