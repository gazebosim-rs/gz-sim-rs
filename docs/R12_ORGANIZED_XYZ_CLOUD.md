<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R12: one organized 64 by 64 XYZ depth cloud

Images now take any supported size; see
[image sizes](CAMERA_CALIBRATION.md#image-sizes). This page records the original
64×64 work.

Root adopted the original independently Source-cleared contract at SHA
`8a8e65b0625fe9def8a88e18f30847ff59627c6040a9cfda036933d638d22a88`
over accepted R11 Main `1ddf459e10453b081086a8c6e3225aa4fae8641b`.
The original contract/provenance and three failed normal courses remain retained.
Root has now adopted the bounded cloud-only Block publication-policy revision
specified below; the normative policy is intentionally revised, not byte-identical
to the original adoption. Geometry, schema, cut, demand and lifecycle scope remain.
R12 depends on R11/R7, with at most five working days including mandatory gates.

Current integrated candidate:
`/home/nkoenig/work/gazebo/rust/gz-sim-r12-cloud-backpressure-main-20261214`,
on Main `55a092b71a3018dfd1d2feb5492259a8c8e743a6` (parent accepted R11 `1ddf459e`).
All 42 incoming physics/example/docs paths are preserved and do not overlap the
19 R12 paths. Implementation/regression Source is complete; whole independent
review and one consolidated normal/strict, exact CI and local/official DATA cycle
are pending. Source has 26 declarations (old 22 plus four config controls), not
26 executed passes. No future tree, normal result, commit or acceptance is claimed.

The first failed root remains frozen at tree
`265faed8d8541dc6ecfb519d5ee43986ec78a8e6`; its normal `46d947b6` and parent
`2c52e09e` retain the original compilation failure. The second failed root
`/home/nkoenig/work/gazebo/rust/gz-sim-r12-runtime-visibility-20261214`
is frozen at tree `cdea807fab5049678aa43d7292b493cafacbcd27`, packet
`cdea807fab5049678aa43d7292b493cafacbcd27-x6m869d_`. Its normal
`2d8d4975f2dcbddfae5c6b12ca177630856594a79c2187c4ca856096c3cb4b86`
(4,254 bytes) returned Git 1/faults[] in 70.33646299596876 seconds. Parent
`52ed9130148630a506be84d0aca1d975cf009dee7617879c926010b1fff5e08a`
(4,439 bytes) records controller 1 returned/reaped, exact error
`RuntimeError('controller returned nonzero')`, null signal and no faults/markers.
Supervisor OS exit remains unknown. Those two original failed records remain
unchanged. The third failed root
`/home/nkoenig/work/gazebo/rust/gz-sim-r12-cloud-admission-20261214`
is frozen at tree `2fe5e6771029d7dc0381a5f77f73eb3b592e644c`, packet
`2fe5e6771029d7dc0381a5f77f73eb3b592e644c-907vae7h` (checks_failed/partial,
73 missing artifacts). Normal
`9399c852e7b6ce3dc19a023eb729ae373eed4b5502fbe5e359ebe4e5f33ce61a`
(4,254 bytes) returned Git 1/faults[] in 8449.341986111831 seconds. Parent
`b2508566aeb518c77440bd81eda118ec55b0d8cf4311cb03302c3e1d748bbf56`
(4,403 bytes) records controller 1 returned/reaped, exact error
`RuntimeError('controller returned nonzero')`, no faults/markers, null signal and
unknown supervisor OS exit (8449.455811678898 seconds). Headless 4,330/0/44/689
and renderer 3,669/1/135/672 are component observations, not a passing normal;
renderer strict coverage was not reached. The 4,941-function warning and LLVM
error counts 114 headless/166 renderer retain unknown causes and remain unwaived.
No success reader follows these failed courses. The exact disposable failed
binary and worker are gone. No rebuilt binary was substituted into or used to
reconstruct the original failed run; the separate new diagnostic is identified
below.

The retained diagnostic `f7e1d4cf` (19,059 bytes) completed its build with 0 and
shared case with 101 in 341.4577512210235 seconds, errors[]/faults[]. Its stderr
`b13ad715` (1,630 bytes) identifies missing cloud stamp 30 ms/sequence 1 after the
20 ms/sequence 0 all-point checks passed. This is a separate diagnostic, not a
reconstruction or replay of the vanished original binary; the exact original
phase and transport cause remain unknown. The earlier build setup `9748c717`
(14,281 bytes) failed with build 101 before any shared-case execution. The
separate admission refusal returned 1 before output/build/test dispatch and has
no invented result file. Retained listener closures `b3a423b1`/`5078ccaa` preserve
the 14 baseline listeners across diagnostic/setup failure; provider preparation
errors remain historical conversation records rather than runtime evidence.
Neither the adopted Block policy nor a future pass establishes the original
transport cause or supplies a missing receipt. No additional diagnostic replay
is selected; perform the reviewed combined required cycle.

## Supported boundary and explicit interface

Add one programmatic opt-in cloud to the existing synchronized RGBD camera owner.
It uses the same loaded co-located RGB/depth pair, immutable scene/camera cut,
worker, schedule, acquisition slot, completed render and depth attachment. Derive
XYZ on the CPU from that validated depth reply. Keep worker protocol version 9,
worker/GPU production code and existing request/reply/dual-map ownership unchanged.
Cloud-only demand still uses that one existing paired capture and validates both
planes; it does not introduce a second render or a depth-only fallback.

Add an exported `XyzCloudOptions { topic: String, max_message_bytes: NonZeroUsize }`.
The topic is an explicit already normalized, slash-prefixed native topic. Resolve
it once with `ServerOptions::topic_key`, using the existing partition, namespace
and one remap. Refuse invalid names/keys and wildcard expressions; do not silently
sanitize a caller's cloud topic. The independent budget limits the encoded
protobuf payload, excluding Zenoh framing/attachment, just as image budgets do.
Do not add fields to existing `CameraServerOptions` or change its callers.

Add these `CameraServer` constructors, with R11's six existing arguments followed
by `cloud_options: &XyzCloudOptions`, returning `Result<Self, CameraServerError>`:

* `new_synchronized_rgbd_pair_with_xyz_cloud`
* `new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session`

Reuse `capture_synchronized_rgbd` and `pump_synchronized_rgbd`. Add advisory
`synchronized_xyz_cloud_demand(&self) -> Result<Option<bool>, CameraServerError>`:
`None` for modes without the opt-in or without a prepared live cloud runtime after
removal; otherwise the current cloud publisher match. Preserve existing shutdown,
unprepared and invalid-binding errors before querying. It must not reconstruct
settings or prepare, sample, pump, start or retire a worker. Add successful
`Progress::XyzCloudPublished` and `Progress::RgbdImagesAndXyzCloudPublished`;
images-only success retains `RgbdImagesPublished`. These report local put success,
never atomic delivery or guaranteed receipt.

Cloud settings remain caller-owned for reset preparation. Add
`prepare_io_with_xyz_cloud(&mut self, camera_options: &CameraServerOptions,
cloud_options: &XyzCloudOptions) -> Result<(), CameraServerError>` and
`tick_with_xyz_cloud` with those arguments returning `Result<UpdateInfo,
CameraServerError>`. They require the cloud mode before effects. Legacy
`prepare_io`/`tick` refuse cloud mode before world IO or a step, rather than
silently rebuilding it without the cloud. Other unsupported scalar/pair mutators
retain their synchronized-mode refusals. The original R11 methods and constructors
retain their current behavior outside the new opt-in.

At an unchanged prepared epoch, cloud preparation cannot hot-swap the live topic
or budget: a mismatch refuses before stepping. A reset may re-admit the caller's
borrowed settings, while requiring the original RGB/depth sensor IDs and all R11
binding rules. Keep only fixed mode/ID intent after the camera runtime disappears;
retain no cloud topic allocation, session, endpoint, writer scope, worker or pending
points for an absent family. Runtime-owned cloud settings disappear with it; absent
families have no live settings to compare or reconfigure until reset preparation.

## Admission, publication and resource ownership

Retain every R11 restriction: exactly two correctly typed loaded cameras, 64 by
64 each, common parent/local pose, coincident loaded pose, equal selected K and
effective P within/across sensors, zero skew and projection offsets, equal clip,
visibility mask, update rate and nonempty common loaded frame. Binding validation
and fault/closed-session checks precede pause, demand, sampling and publication.
Do not repair metadata, add resolutions/cameras or broaden Scene admission.

At construction, preflight the complete five-key camera family (two images, two
infos, one cloud), canonical discovery/type tokens and all maximum encoded
envelopes before initial world/camera IO. During reset preparation, prevalidate
caller cloud topic/budget where possible, then preserve the existing Server's
committed reset/error behavior: retire the old camera family and validate restored
bindings, all five keys and envelopes before NEW camera declarations or a following
tick/publication. A failure can leave reset committed and the family absent or
unprepared; it never rolls back reset, repeats a step or publishes a stale cohort.
Refuse aliases after remapping, including a cloud key equal to
either image/info key. Reuse the bounded camera-owner reservation mechanism;
there remain two camera owners and at most five camera-family publication keys,
not a third fabricated camera or a new global transport registry. Existing
independent Server admission remains unchanged; this scope does not promise
global uniqueness against unrelated external publishers.

Use the actual frame string, maximum protobuf seconds/nanoseconds and maximum
sequence for size preflight. The cloud's data alone is 49,152 bytes; validate the
complete encoded message, not that payload constant. A 32,768-byte test budget is
insufficient. Bounded new wire fixtures may explicitly select 65,536 bytes; do not
increase the existing default or weaken any message/output/resource guard.

The separate-session constructor owns that one camera session; the shared-session
constructor borrows the world's peer lifetime. Declaration/preparation errors
unwind all newly held keys/tokens/publishers. Removal, invalid binding and shutdown
retire the pending cohort and worker before dropping its endpoints. A shared-world
sentinel must survive camera cleanup. No new task, callback, queue, system, worker
or allocation is installed when this opt-in is absent.

## Cloud publication policy and bounded client admission

Only the explicit XYZ cloud publisher uses standard upstream Zenoh
`CongestionControl::Block`. All four image/info endpoints and every legacy/default
R11 endpoint keep `CongestionControl::Drop`; no production QoS change extends
outside the opt-in cloud publisher. Use unmodified upstream Zenoh, with no new
transport, acknowledgement, retry, queue or scheduler framework.

For the dedicated cloud camera peer, inspect
`transport/link/tx/queue/congestion_control/block/wait_before_close` on a clone of
the caller's camera config. Accept the pinned upstream default 5,000,000
microseconds or exact 100,000 microseconds. Normalize the default to 100,000 on
that clone (the exact selected value is already equivalent). An unset config
uses that upstream default. The normalizer retains a defensive null-readback
branch; explicit JSON null is rejected by upstream typed Config, and no successful
null-constructed Config or runtime reachability is claimed. Reject
all other values, including negative, zero and custom waits, before initial
world/camera IO and before each prepare can commit reset. Leave the caller's
config and every other field unchanged. Shared-session cloud mode ignores the
unused camera config and uses the existing WorldIo session's 100,000-microsecond
value; it does not reopen or reconfigure that shared session. Legacy camera mode
keeps its original config admission. Runtime removal retains no cloud config heap.

This 100 ms is the upstream block QUEUE wait before transport handling, not an
end-to-end `put` deadline, acknowledgement or delivery guarantee. In shared mode,
a congested shared link can close asynchronously and affect other endpoints;
existing fault/closed-session guards still apply. A local put may return success
without a receiver callback, and an absent receipt does not establish a specific
transport cause or guarantee an immediate error. Preserve Drop's queue wait,
TCP lease, fragmentation/batch/queue capacities and existing finite test/operation
bounds. All selected packets still validate before the first put, and separate
image/cloud puts remain non-atomic with no automatic retry or retraction.

## Axes, depth and canonical payload

Publish generated canonical `gz.msgs.PointCloudPacked`, without changing the 216
schema snapshot, maintained generation or schema-only Messages repository. This
is an explicitly supported XYZ-only wire subset; it is not an upstream RGB-packed
byte-parity or ROS interoperability claim.

Use the SAME Gazebo sensor-local frame as the loaded camera pose: **+X forward,
+Y left, +Z up**. The loaded frame string is unchanged and is not an automatic
ROS optical-frame transform. For row `r`, column `c`, pixel centers and positive
axial depth `d` in metres, calculate in f64 then narrow each finite coordinate once:

```
X = d
Y = -(c + 0.5 - cx) * d / fx
Z = -(r + 0.5 - cy) * d / fy
```

CameraInfo K/P still express optical projection coordinates: the corresponding
right/down/forward point is `(-Y, -Z, X)`. Do not reinterpret axial depth as
Euclidean ray length or publish world-space coordinates under the sensor frame.
Use the common admitted calibration from this cohort's immutable binding/cut,
never a newer live camera pose or readback-completion timestamp.

The organized message is exactly:

| Property | Value |
| --- | --- |
| `width`, `height` | 64, 64 |
| ordered fields | `x`, `y`, `z` |
| field offsets | 0, 4, 8 |
| each datatype/count | canonical `FLOAT32 = 6`, count 1 |
| `is_bigendian` | false |
| `point_step`, `row_step` | 12, 768 |
| `data` | 49,152 bytes, upper-left row-major, x/y/z little-endian f32 |
| header | original acquisition stamp; existing `frame_id`, then common `seq` |

There is no padding, RGB, intensity, normal, new attachment convention or point
compaction. Preserve all 4,096 slots. Positive-infinity depth means no hit/far clip:
write **three positive-infinity words**, each `0x7f800000`, without multiplying an
infinite depth by a zero ray component. `is_dense` is true exactly when all points
are finite, false when any no-hit slot exists. This selected sentinel is explicit;
do not manufacture NaNs or substitute finite max-range points.

Refuse wrong depth byte count, NaN, negative infinity, zero/negative depth,
invalid intrinsics, and arithmetic or f32-narrowing overflow for FINITE hits.
Never relabel finite overflow as a no-hit point, clamp it or publish a partial
cloud. A pure bounded message builder may reuse existing `IntrinsicValues` and
camera header/error conventions; it performs no IO, scheduling or rendering.

## Demand, cut eligibility and partial failures

Default R11 stays strict both-image demand. In cloud mode, a capture is eligible
when **both images OR the cloud** have matching demand. A lone image does not
become an independent output. Requested infos alone use the existing common
cadence without a worker or GPU; no eligible demand consumes no sample period.

Freeze the selected output set at admission: image pair iff BOTH images match,
cloud iff its publisher matches. Newly arriving demand cannot join this old cut.
While a cohort is pending, withdrawal of ANY demand selected for it cancels the
entire pending cohort and retires its worker, even if other demand remains. No
completed pixels may be reused for later demand. Between cohorts, the existing
worker may remain while the capture trigger is still true; with no capture
trigger it retires, including an info-only transition. Retirement precedes pause
and cadence. Rejoin waits for safe retirement and a fresh due advancing cut.

Preserve one slot/Busy behavior, existing nanosecond phase, paused/explicit-step
semantics and no catch-up backlog. Busy/retirement/no-demand precede consumption;
an admitted attempt spends its period even if it later fails. Info puts occur at
admission as in R11 and cannot be retracted by later capture failure.

Validate both received planes and construct/budget-check EVERY selected image
and cloud packet before the first image/cloud put. Advance the common sequence
once immediately before that publication phase. Put in RGB, depth, cloud order,
skipping the unselected family. Separate upstream Zenoh puts are NOT atomic:
if a later put reports failure it may expose an earlier selected packet. Return failure, spend
that sequence, retire as required, and never retry/retract or claim a complete
cohort. Image/cloud packets share sequence/stamp; CameraInfo keeps its existing
stamp-only header semantics. Reset rebuilds the original IDs with sequence zero;
removing/replacing/drifting one member never falls back to scalar capture.

## Meaningful regression and acceptance batch

Complete code, regression Source, docs and independent whole Source review before
one consolidated required normal/strict cycle. Then require exact hosted CI,
independent local/official DATA and compatible Main promotion/readbacks. Original
R11 acceptance and the R2–R9 browser exception grant no R12 pass or waiver.

* CPU message controls: every field/offset/enum/length/header byte convention,
  noncentral and unequal focal lengths, half-pixel signs, all-hit/all-no-hit/mixed
  density, exact INF bits, malformed/nonpositive/nonfinite input and finite-point
  overflow; full encoded-envelope budget refusal.
* Admission and lifecycle: five-key remap aliases, invalid topic/calibration/budget,
  declaration unwind and reservation limits, wrong mode, cloud-only/images-only/
  combined/lone-image/info-only/no-demand, late join and selected withdrawal,
  Busy/backpressure, failed/closed/stale worker, partial put, pause/step/reset,
  removal/replacement/drift and a surviving shared-session sentinel.
* Real software-Vulkan worker and unmodified upstream Zenoh: all 4,096 points
  against an INDEPENDENT authored ray/geometry oracle, including noncentral/asymmetric
  intrinsics, transformed camera/visuals, oblique geometry and no-hit background.
  Do not use received depth projected by the production helper as its own oracle.
  Check every XYZ component, sensor-frame/world transform correspondence, exact
  schema/discovery/attachments and acquisition stamp/sequence across selected
  outputs. Prove one capture/worker and no additional render, including cloud-only.
* Keep all R11, independent M71 pair, scalar 320 by 240, wire/physics/renderer and
  strict workspace/per-crate/changed-line coverage checks. No C++ client/probe,
  new dependency, framework, CLI, package, browser, stereo, colored or larger cloud.

## Implemented regression Source map — not executed

The actual Source contains 26 new `#[test]` declarations relative to accepted
R11 Main `1ddf459e10453b081086a8c6e3225aa4fae8641b`. This is a Source count,
not an executed test count or prediction of coverage closure. All old R11 test
files/fixtures and assertions remain unchanged. The original 22 R12 declarations
and semantic oracles remain; four bounded config-admission cases are added. The
shared real course also checks the selected single-pipeline multi-batch case.

| Source | Declarations and meaningful oracle |
| --- | --- |
| `crates/gz-camera-output/tests/private/xyz_cloud_messages.rs` | 7: independent all-4,096 oblique-plane/pixel-ray XYZ; exact schema/fields/LE layout/sensor axes/header; INF triplets/density; malformed length/nonfinite/nonpositive depth at multiple positions; invalid intrinsics even for no-hits; finite f64/f32 overflow refusal; maximum stamp/sequence and time overflow. |
| `crates/gz-camera-output/tests/private/synchronized_xyz_cloud.rs` | 8: fifth key/full maximum envelope before effects; two-owner/five-key reservation rollback and actual cloud Block/four endpoint Drop declarations; lone-image/info-only/no-demand; cloud-only frozen output set/late joins; withdrawal before pause/info; complete selected-packet pre-put validation with unselected budget independence; later put failure/sequence spent/no retry; readonly binding/closed-peer and legacy no-cloud behavior. Controlled packet completion is not GPU proof. |
| `crates/gz-camera-output/tests/private/synchronized_xyz_application.rs` | 9: actual occupied-port topic/budget/remap-alias preflight; cloud/legacy mode and live settings pre-step refusals; absent-family fixed intent and committed reset envelope failure followed by original-ID reconstruction; single-hop key and actual separate/shared peer lifetime with surviving sentinel; readonly binding/closed-peer refusal without preparation or retirement; clone-only selected block-wait normalization; invalid waits before initial IO; each prepare refuses before reset and valid retry restores IDs; shared unused-config bypass and unchanged legacy admission. |
| `crates/gz-render-worker/tests/synchronized_xyz_cloud.rs` | 2 real-worker/upstream-wire courses: `organized_xyz_cloud_uses_one_real_cut_with_late_demand_and_reset` and `organized_xyz_cloud_shares_peer_and_releases_removed_family`. |

Both real courses use `fixtures/synchronized-xyz-cut.sdf` and the actual worker.
They compare all 4,096 XYZ points with independently authored oblique-box geometry
and transformed camera/world coordinates at the retained 1e-4 metre tolerance,
not depth passed through the production cloud helper. Source asserts exact
canonical schema, INF, header and same-cut RGB/depth/XYZ; cloud-only admission
and late image demand; combined and images-only output; no-GPU Info; one
snapshot/capture per cohort; actual combined encoded RGB/depth/cloud bytes exceed
one retained 65,535-byte batch with upstream unicast QoS disabled (one pipeline)
and existing data queue capacity 2, without increasing capacities; same-worker reuse then selected-demand withdrawal
and retirement; pause/reset sequence zero; family removal and a shared-session
sentinel. Actual peer/node/provenance and original 5/20-second pre/post deadline
vetoes are explicit. These are required runtime oracles, not newly observed
successes; protocol v9 and worker/GPU production remain unchanged.

## Primary Source basis

The retained schema is pinned by `gz-sim-proto/schema-source.json` and its manifest
to upstream Messages `89c0c3d1474f545cb889335daf930bfdab6ab852`.
`schemas/gz/msgs/pointcloud_packed.proto` defines `FLOAT32=6`, field layout,
organization, density and header semantics. Current `gz-renderer/src/depth.rs`
defines axial metres, upper-left pixel centers and positive-infinity background;
`gz-render-frame/src/camera.rs` defines the Gazebo camera basis. R11's
`gz-render-worker/tests/synchronized_rgbd.rs` supplies independent authored slab
geometry, and `gz-camera-output/src/camera_messages.rs` supplies canonical headers.

Historical pinned sensor/rendering sources were read only to adjudicate conventions:
gz-sensors `8ddf4c17` copies XYZ without a frame transform and propagates clipped
depth infinity to all three coordinates; gz-rendering `fb8e38ce` converts its depth
shader points to forward/left/up. No fresh C++ execution, owned C++ source,
native-client requirement or native-byte-parity claim is introduced.
