<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R13: organized 64 by 64 XYZ plus RGB cloud

Images now take any supported size; see
[image sizes](CAMERA_CALIBRATION.md#image-sizes). This page records the original
64×64 work.

Status: Root adopted the independently reviewed exact contract
`670a48db47c8bc47d69736a63eb0109843adcb8ab01de21eebf868255553fead`
(15,236 bytes), retained in `contract-source/adopted-contract.md`, and released
implementation and meaningful regression Source. The completed batch now has
21 new declarations (6 CPU, 7 owner, 6 application, 2 real-worker), not executed
passes. Whole independent code/documentation Source review and findings closure
precede the consolidated required qualification cycle.
The first normal's compile failure remains frozen; the second was retired
interrupted after three observed renderer-primary fixture failures. Its actual
Git exit is unknown and its evidence is partial, not a complete case inventory.
Both test-only corrections are independently Source CLEAR. Post-retirement
closure is observed clear under retained limits; final Source/tree-pin review
and fresh launch admission precede the next full required cycle.
No successor qualification is known. Dependencies remain accepted R11/R12;
the five-working-day bound and adopted normative body remain unchanged.

R12 is accepted on Main `114d4e1603e7dfe4d49600be4089c5f43246ee36`, tree
`91c6d9598d693b5ebe99a05b60f25c693fdf837f`, parent
`55a092b71a3018dfd1d2feb5492259a8c8e743a6`, at
`2026-12-14T17:18:04.292967Z`. Its maintained acceptance record
`596be8415dfe2dbc48d73aaff24ed1321ecce1bf6d567811dff67f875599714a`
(32,007 bytes) is independently reviewed and Root-adopted. Actual normal/strict,
exact hosted CI49288025424, independent local/official DATA and nonforced Main
promotion with exact Git/API readbacks passed. All three failed normals, failed
setup/diagnostic and admission history remain failed; warnings5582/7337 retain
unknown causes/identities and are unwaived. No new2.0 release, package/browser
claim or inherited browser exception is made. This R12 acceptance does not
qualify R13.

Current held candidate:
`/home/nkoenig/work/gazebo/rust/gz-sim-r13-regression-fixtures-20261214`,
based on accepted Main `114d4e1603e7dfe4d49600be4089c5f43246ee36`.
The original root `gz-sim-r13-organized-xyzrgb-cloud-20261214` remains frozen at
`c9bfdb18f9cc38438f75e68d75ab1f9b846311b4`. Normal
`08a8632ecf2544d45a94f8e4c4e859241dff5bce53c95b2044fcc3f8f2aaef71`
(4,252 bytes) returned Git1/faults[] in79.04002267308533 seconds. Parent
`3cbfb32ab05a0c4d748dbef111f0e4eb2f3e1ca513a62dd5d74a905d5f3cadda`
(4,503 bytes) records controller1 returned/reaped, exact error
`RuntimeError('controller returned nonzero')`, faults[]/null signal/no markers;
supervisor OS exit remains unknown. Its E0282/E0283 compile failure and explicit zero-remainder assertion correction
remain retained, with no product change. The subsequent normal at
`gz-sim-r13-cloud-stride-types-20261214` was retired INTERRUPTED after three
known renderer-primary fixture failures. Actual normal
`ff4dd390a7d3f94d476c90dcde7757686b4799b8faf508bb280f0b5034633776`
(4,266 bytes) records passed=false, actual Git exit UNKNOWN (field absent),
`CommandInterrupted('profile command interrupted by signal 15')`, faults[] and
6881.419608314056 seconds. Parent
`e21c74fc0c3ee161d005728aac618a43bbd0c08d004bf38ae6c43c2335524cad`
(4,474 bytes) records controller1/reaped, invocation_returned=false, the same
exact CommandInterrupted error, signal15/faults[]/no markers and unknown
supervisor OS exit (6896.497886672849 seconds).

Root's independently reviewed one-shot exact-supervisor pidfd SIGTERM retirement
result `03b551ee375e591549033ef10b89bc5b0e3f794b7c5f6008ec701a4026e46bd8`
(17,141 bytes) records retired=true, errors[], 11 owned_before entries and no
observed owned survivors in60.03836788400076 seconds. Tool0 is NOT a normal pass
or universal fresh-admission claim. Existing export/RAW/targets remain in place,
interrupted/possibly partial: no completed stage, full RAW set, whole-case inventory
or full profile counts; no success summary/audit/collector follows this course.
The three known cases were the public mode fixture and both real-worker courses.
The app fixture explicitly unpauses before valid ticks and expects
Some(NoDemand) after repeated capture without consuming a period, repeating a
step or starting a worker; all before-effect negative checks remain. That
fixture-only correction is independently Source CLEAR, not a production change.

Both new real cases failed their initial20ms/seq0 point1891: expected background,
actual blue. Independent source-only projection of the old blue box puts
row29/column35 only0.00029914349 pixels from its silhouette; the slab near-miss
gap is0.0002174 metres. Exact runtime cause is UNPROVEN; no rendering/projection
production defect or diagnostic replay is claimed. The new authored two-box
geometry has analytical minimum inside/outside margins of0.35335/0.35381 pixels
for the red box and0.28074/0.28651 for blue at4m/6m. An independent convex-hull
fixture guard enforces>0.25 pixel on BOTH sides over all4,096 centers and disjoint
silhouettes. Existing slab/XYZ/color/INF/header/stride/lifecycle checks and1e-4
bounds remain strict for EVERY pixel, with additional exact analytical silhouette
populations81/80 at4m and36/30 at6m. No boundary pixels are skipped, tolerances
raised or expected values derived from received payloads.

Both test-only code corrections are independently Source CLEAR. Root's post-
retirement same-UID census observed no ordinary-target or exact old private-
qualification-prefix users, races or heavy jobs, with both Cargo locks released.
The four nondumpable identity limits, other-UID/universal-absence uncertainty
remain; all 11TCP+3TCP6 baseline address/UID/inode rows were preserved. The
retained artifact inventory leaves interrupted originals in place and is not
a full RAW or DATA pass. This candidate remains held for final Source/tree-pin
review and fresh launch process/listener/lock/resource admission. The next normal must still complete
ALL required gates; no evidence is upgraded from the interrupted predecessor.
All21 declarations/26originalR12 controls and the adopted normative body/test
map remain; no new tree/result/commit/check/pass/acceptance is supplied.

## Retained basis and bounded change

`docs/NEXT_MAJOR_RELEASE.md` retains synchronized RGBD/calibration/point clouds.
Earlier M6/M69/M71 exclusions were phase boundaries, not cancellation of that
retained work. R11 accepted one co-located calibrated RGB+depth capture; R12 added
one organized XYZ-only output. R13 adds ONE explicit alternative XYZ+RGB cloud
format using those same accepted planes/cut. Preserve all existing RGBD and
XYZ-only public APIs, option struct literals/defaults, message bytes, controls
and admission behavior. No simultaneous XYZ-only and XYZ+RGB cloud in one family.

Keep exactly64×64, the admitted original two cameras, one worker, one schedule,
one immutable scene/camera acquisition, one completed render and paired readback.
Protocol v9, worker/GPU production and dependencies remain unchanged. No extra
render, RGB readback, camera, independent color acquisition, transport framework,
ROS2/PCL/native-byte compatibility, color conversion, alpha field, larger cloud,
CLI/distribution/browser/package or physics/Scene expansion is selected.

## Explicit public interface and immutable format

Add a NEW exported `XyzRgbCloudOptions { topic: String,
max_message_bytes: NonZeroUsize }`. Do not add fields to `XyzCloudOptions` or
`CameraServerOptions`, change old literals or reinterpret the existing XYZ mode.
Add these named constructors, with the existing R11 six arguments followed by
`cloud_options: &XyzRgbCloudOptions`, returning `Result<Self, CameraServerError>`:

* `new_synchronized_rgbd_pair_with_xyz_rgb_cloud`
* `new_synchronized_rgbd_pair_with_xyz_rgb_cloud_and_server_session`

Add borrowed `prepare_io_with_xyz_rgb_cloud(&mut self,
camera_options: &CameraServerOptions, cloud_options: &XyzRgbCloudOptions)` returning
`Result<(), CameraServerError>` and `tick_with_xyz_rgb_cloud` with those arguments
returning `Result<UpdateInfo, CameraServerError>`. Reuse
`capture_synchronized_rgbd`/`pump_synchronized_rgbd` and common lifecycle methods.
Advisory `synchronized_xyz_rgb_cloud_demand(&self)` returns
`Result<Option<bool>, CameraServerError>`: None outside this format or with no
prepared live cloud runtime after removal, otherwise actual cloud publisher
matching. Retain the existing shutdown/unprepared/invalid-binding/closed-peer
refusals without preparing, pumping, retiring or otherwise mutating the family.

Every mode-specific mutation refuses the wrong format BEFORE world IO, tick,
step, reset or endpoint work. Existing legacy and XYZ-only prepare/tick must not
silently rebuild an XYZ+RGB owner, and the new methods must not change an old
mode. Immutable prepared binding includes CLOUD FORMAT as well as original IDs,
key and budget. Same-key/same-budget wrong-format preparation is refused before
effects. A fixed format/ID discriminator may survive family removal, but no
cloud settings allocation, session, worker, endpoint or pending points may do so.
A committed reset restores the original camera IDs and selected format; it may
readmit new borrowed key/budget under the same existing reset/error semantics.

Add `Progress::XyzRgbCloudPublished` and
`Progress::RgbdImagesAndXyzRgbCloudPublished` for local completion of the selected
XYZ+RGB publications. Existing XYZ-only/RGBD variants retain their meanings.
These are local put outcomes, never acknowledgements, guaranteed receipt or
atomic multi-topic delivery.

## Canonical six-field byte layout

Use generated canonical `gz.msgs.PointCloudPacked` from the unchanged216-schema
snapshot. Its `Field.DataType` defines `UINT8=1` and `FLOAT32=6`. The schema stores
arbitrary byte offsets/strides and does not require native alignment or prescribe
an RGB packing convention. Root selects this explicit schema-valid profile:

| Property | R13 value |
| --- | --- |
| width, height |64,64|
| ordered fields |x,y,z,r,g,b|
| offsets |0,4,8,12,13,14|
| x/y/z datatype, count |FLOAT32=6,1 each|
| r/g/b datatype, count |UINT8=1,1 each|
| is_bigendian |false|
| point_step |15 bytes|
| row_step |960 bytes|
| data |61,440 bytes; row-major, no padding|
| header |same acquisition stamp, loaded frame_id and common seq as selected RGB/depth|

At point index i, use base `i*15`; copy XYZ as three little-endian f32 words and
then the actual captured R,G,B octets. Never cast an unaligned point slice to a
native float/struct. Point1 begins at byte15, the next row at960; first/second,
row-boundary and final records must all be independently checked. There is no
packed rgb uint32/float, BGR swap, alpha byte, padding or inferred ROS/PCL layout.
This is not parity with historical native XYZ+packed-color layouts.

Require complete RGBA8 and metric-depth planes of EXACTLY16,384 bytes each,
even for cloud-only demand. Select RGB from the same reply's RGBA offsets0/1/2;
ignore alpha explicitly and perform no gamma/color-space conversion or fabricated
color. This uses existing captured bytes rather than a new color interpretation.
Use the same pixel index, immutable calibration and acquisition cut for geometry
and RGB; never live/re-completed pixels or a newer simulation timestamp.

Every finite XYZ coordinate must be BIT-IDENTICAL to the existing R12 f64-to-f32
calculation: Gazebo sensor-local +X forward,+Y left,+Z up, with axial depth d,
`[d,-(c+.5-cx)*d/fx,-(r+.5-cy)*d/fy]`. Preserve exact invalid input and overflow
refusals, not a rounded/new projection path. Positive-infinity depth retains the
R12 exact +INF triplet and nondense flag, PLUS the actual captured RGB bytes for
that pixel. Do not fabricate black/no-hit color, drop slots or multiply infinity
by zero. `is_dense` reflects finite XYZ only; RGB/alpha do not alter geometry
validity. Preserve all4,096 slots. NaN/-INF/nonpositive/malformed depth or invalid
intrinsics/finite arithmetic/narrowing overflow rejects the whole packet.

## Initial admission, borrowed reset and publication policy

Preserve all R11/R12 camera binding restrictions: two correctly typed co-located
64×64 cameras, same parent/local/loaded pose, selected K==effective P within and
across the pair, zero skew/offset, equal clip/mask/rate and common nonempty frame.
Validate owner/binding/fault/session identity before pause, demand or acquisition.
One cloud format still means five family keys/tokens: two images, two infos and
one cloud. Apply the existing topic validation, exactly one remap, alias refusal,
two-owner reservation/unwind and canonical metadata; add no global registry.

61,440 is raw data, NOT the full encoded envelope. Preflight all six fields,
maximum seconds/nanoseconds/sequence, full loaded frame and densitytrue's encoded
boolean as well as dimensions/strides/data. `is_dense=true` adds the existing
canonical two-byte field versus omitted false; all-no-hit sizing is insufficient.
Require exact-limit success and limit-minus-one refusal. A65,536-byte bounded
fixture may fit, but never raise a default/global cap or bypass a longer header.
Validate both planes and BUILD/BUDGET EVERY selected RGB/depth/cloud packet
BEFORE the first image/cloud put, even when only the cloud will be published.
An unselected family's publication budget must not create a new gate.

Initial constructor preflight precedes initial world/camera IO. Each prepare
checks mode, format and dedicated client config before reset can commit, as in
accepted R12. Preserve the Server's committed reset/error behavior without
rollback: restore world/IDs, retire old family, validate all restored bindings,
five keys and complete envelopes before NEW camera IO or a following tick. A
post-commit failure can leave the family absent/unprepared; a corrected borrowed
retry must rebuild without a repeated physics step. Same-key/budget format
substitution is not an allowed reset-free hot swap.

Only the opt-in cloud publisher uses standard upstream Zenoh Block. Images/Info
and old default RGBD keep Drop. Preserve accepted R12 dedicated peer config:
clone the caller config, accept upstream5,000,000 or exact100,000 microseconds
for `transport/link/tx/queue/congestion_control/block/wait_before_close`, normalize
the default to100,000 on that clone, reject all other constructed values before
initial IO/reset. Defensive null-readback handling is not a successful explicit
null Config: upstream typed configuration refuses that input. Shared mode ignores
unused camera config and uses existing WorldIo100,000us without reconfiguring or
closing the borrowed peer. Drop wait, TCP lease, batch65535/dataqueue2 capacities,
fragmentation and test/operation bounds stay unchanged.

100ms is a QUEUE wait, not an end-to-end put deadline, delivery acknowledgement,
guaranteed local error or proof of the original R12 transport cause/cure. A
congested shared link may close asynchronously and affect other endpoints. All
selected packets share stamp/frame/sequence, but separate puts remain non-atomic.
Keep RGB,depth,cloud order, skipping unselected families. Advance common sequence
once before publication; a reported later-put failure may expose earlier packets,
spends that sequence, retires as required and does not retry or retract them.

## Demand, cancellation and lifetime

Keep accepted R12 capture trigger: BOTH image demands OR this format's cloud
demand. A lone image is not independent demand; requested Info alone uses common
cadence with no worker/GPU. Freeze output selection AND cloud format at admission.
A late image/cloud subscriber cannot join/reuse an older cohort. Withdrawal of
ANY selected demand invalidates the entire pending pair and retires its worker,
even if another demand remains. No half-plane/old-color reuse is permitted.
Between acquisitions retain worker reuse only while a capture trigger remains;
retirement precedes pause/cadence and Info must not bypass pending retirement.

Preserve the existing nanosecond schedule, explicit paused-step eligibility,
one slot/Busy, no backlog and single-consumption attempt semantics. Busy,
retirement and no eligible demand precede period consumption; an admitted Info
or capture attempt consumes its period even if it later fails. No need to consume
IPC IDs for Info-only. Reset rebuilds original IDs/format with sequence0; removal,
replacement, binding drift, terminal fault, shutdown or stale generation refuses
or retires the entire family without scalar/XYZ-only fallback. Absent-family
advisory methods do not reconstruct settings. Shared-world endpoints and the
persistent manual demo remain outside owned camera cleanup.

## Required regression batch and gates

Retain every accepted R12 declaration (26:7CPU/8owner/9app/2real) and old R11/M71/
scalar controls and fixtures. New declarations/counts are not selected by this
contract and must be derived from completed Source, not guessed as executed passes.
Add meaningful independent controls for:

* CPU/schema: all4,096 XYZ words exactly match R12, with an independently authored
  geometric oracle; nonuniform R/G/B and adversarial alpha, including real no-hit
  color; six enum/field/count/order/offset values, byte15 second point, both sides
  of row960 boundaries and final record; exact61440/LE/header/density semantics.
* Refusals: short/long RGB/depth planes and malformed depth at early/middle/last
  slots, invalid calibration/overflow with no half-put; maximum encoded envelope
  including densitytrue, exact-limit/max-minus-one; old XYZ12-byte output unchanged.
* Public/owner lifecycle: five-key aliases/unwind, wrong mode and same-key/budget
  wrong-format before effects, original IDs/format across committed reset and
  corrected readmission, no retained settings heap after removal, dedicated
  config clone/refusal and shared unused-config/peer lifetime, readonly faults.
* Real software-Vulkan/upstream-wire course: independently authored changing
  colored oblique geometry and transformed camera; every point and RGB octet
  comes from ONE frozen acquisition, not received depth fed back to production.
  Check canonical metadata/provenance, all six wire fields, headers, no-hit color,
  cloud-only/combined/images-only/Info-no-GPU, late join, selected withdrawal,
  Busy/cancel/stale completion, pause/reset0, removal and shared sentinel.
  Prove one snapshot/capture and no extra render/readback. Retain original5/20/180s
  bounds and single-pipeline upstream multi-batch receipt case without increasing
  capacities; aggregate bytes are not a deterministic drop/cure explanation.

Complete one bounded implementation, regression and documentation batch and
whole independent Source review BEFORE the consolidated required normal cycle.
Use existing headless/renderer profiles, actual software-Vulkan worker/wire
courses, strict workspace/per-crate/changed coverage, exact hosted CI, independent
local/official DATA and compatible Main promotion/readbacks. Do not weaken any
threshold, exclusion, custody/resource/fault guard or deadline. No focused checks
per edit or inherited R11/R12 acceptance. Root alone releases operations.

## Primary Source references

The216-schema snapshot is pinned to Messages
`89c0c3d1474f545cb889335daf930bfdab6ab852` in
`crates/gz-sim-proto/schema-source.json`. Its
`schemas/gz/msgs/pointcloud_packed.proto` SHA
`21360fcd43d239b607a446291e1f63a89f85974f428a4507274da206ef7524cb`
defines byte fields, datatype values and arbitrary strides, not one packed-RGB
convention. `gz-camera-output/src/xyz_cloud_messages.rs` is accepted R12's exact
XYZ calculation; `camera_messages.rs` confirms accepted RGBA offsets0/1/2 and
alpha omission. Accepted `synchronized.rs` and `application/synchronized_rgbd.rs`
supply shared cohort, mode/config/reset/owner boundaries. Retained R11/R12 real
worker fixtures are independent geometry/cut/lifecycle references. Historical
native RGB-packed layouts differ; no owned C++ source or fresh C++ execution,
ROS/PCL interoperability or schema-generation change is introduced.

## Current implementation Source map — no execution evidence

Implementation and meaningful regression Source are complete. The actual new
`#[test]` census is **21 = 6 CPU + 7 owner + 6 application + 2 real-worker**.
Retain all 26 accepted R12 controls and older R11/M71/scalar tests, fixtures,
assertions and numerical/deadline oracles. These Source counts are not passing
executions or predicted coverage. Whole independent code/documentation review
and batched findings closure remain required before Root's one consolidated
normal/strict, exact hosted and local/official DATA cycle. The first course
failed compilation; the second was retired interrupted after known fixture failures, and
this held correction candidate has no new check/runtime/qualification outcome.

| Source | Declarations and meaningful control |
| --- | --- |
| `crates/gz-camera-output/tests/private/xyz_rgb_cloud_messages.rs` | 6: all4,096 exact R12 XYZ words plus independent oblique geometry/color; literal six fields and unaligned offsets/stride; no-hit actual RGB and ignored adversarial alpha; complete plane lengths and invalid depth positions; calibration/finite overflow; maximum stamp/sequence and dense envelope. |
| `crates/gz-camera-output/tests/private/synchronized_xyz_rgb_cloud.rs` | 7: complete maximum six-field envelope and fifth key before IO; distinct format/reservation/transport; frozen cloud-only color then combined/images-only sequences; both planes and selected budgets before any put; selected-demand withdrawal before pause/Info; readonly reset/closed-peer and retirement; failed later cloud put spends sequence, Info does not need IPC IDs. Controlled completions are not GPU proof. |
| `crates/gz-camera-output/tests/private/synchronized_xyz_rgb_application.rs` | 6: public wrong-mode and identical-key/budget format refusal before effects; maximum envelope/aliases before IO; absent-family committed-reset failure and corrected original-ID/format rebuild; readonly live-format mismatch then reset selection restoration; dedicated config before IO/reset and shared unused config; readonly closed-peer/pending-reset/binding advisory refusals. |
| `crates/gz-render-worker/tests/synchronized_xyz_rgb_cloud.rs` | 2 actual public application/upstream software-Vulkan wire courses: `organized_xyz_rgb_cloud_uses_one_real_color_and_geometry_cut` (dedicated) and `organized_xyz_rgb_cloud_shares_peer_and_releases_removed_family` (shared). |

The corrected `fixtures/synchronized-xyz-rgb-cut.sdf` authors TWO oblique colored boxes
and a world-transformed camera. An independent nearest slab-ray oracle checks
all4,096 geometry records at1e-4 metre and exact saturated red/blue material or
captured clear background. After the20ms acquisition freezes, the world advances
to30ms with moved green/yellow boxes; a deterministic Busy refusal occurs before
the first snapshot pump, then the old20ms and fresh30ms geometry/color cuts are
checked independently. Source-only silhouette design/guards add quarter-pixel clearance
on both sides at4m/6m without relaxing any actual-pixel oracle. Wire checks also join every actual Image RGB triple and
accepted R12 XYZ bit operation order to the same cloud record. Byte-addressed
point15/end-row945/next-row960/final61425, canonical fields/metadata/headers, INF
and no-hit actual RGB are explicit.

Both courses retain one snapshot/capture per cohort, no repeated physics,
NoDemand/Info-only/lone-image no-GPU, cloud-only/late images, combined/images-only,
cadence, completed-pair demand withdrawal/no half publication/actual owned-worker
retirement, pause/reset sequence0/original IDs, family removal/advisory absence
and a surviving shared-world sentinel. Original5/20/180-second bounds and
post-deadline vetoes stay; upstream QoS-off/batch65535/dataqueue2 are unchanged,
and actual combined encoded receipts exceed one batch. No local put, received
cohort or future pass proves the original R12 transport cause or creates a
remote acknowledgement/guaranteed-delivery claim. The exact Source declaration
names/cards are retained in `regression-fixture-documentation-source/regression-census.json`.
