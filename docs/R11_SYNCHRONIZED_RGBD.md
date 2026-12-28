<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R11: synchronized co-located 64 by 64 RGBD

Images now take any supported size; see
[image sizes](CAMERA_CALIBRATION.md#image-sizes). This page records the original
64×64 work.

Root selected this bounded contract on 2026-12-13 over accepted Main
`c5ad39b34bf2dc64acf945a114071724c361f53f`. Dependencies are accepted R7 camera
capabilities and accepted R10/current Main integration. Budget: at most five
working days including independent review and mandatory qualification. Root
adopted this independently Source-cleared contract and released implementation.
Current integration base is Main
`4f9ecae4bb6eb5f1cf939ffaacb75055cb251eea`, whose 37 disjoint soft-touchdown
paths remain unchanged. R10 acceptance and R11's original selection remain at
`c5ad39b34bf2dc64acf945a114071724c361f53f`; no proof transfers to the combined
candidate. Current successor:
`/home/nkoenig/work/gazebo/rust/gz-sim-r11-boundary-regressions-20261213`.
Camera and worker semantic-boundary regression Source is complete and
independently Source CLEAR. The current batch has 36 declarations: the original
32 plus three camera and one worker boundary controls. All existing assertions,
the four admission negative cases, downstream actual GPU oracles, R11 production
and strict thresholds remain. Final documentation review precedes Root's one
consolidated required cycle. No new boundary control has executed; no successor
tree, results or commit are known.

The third failed root
`/home/nkoenig/work/gazebo/rust/gz-sim-r11-calibration-oracle-20261213`
remains frozen at tree `3c31286f5e27bbb443632b95ae37dede96ca13c4`.
Normal `4d6e3c81e1857a32ecf377c2b2585e4356c0847ad9c8343b48227265f1e00de0`
(4,258 bytes, 9,627.196539 seconds) returned Git 1 with no faults. Parent
`68ef7e7c5ac68d7c20f8e87424a06a2b98863f784aeea5f180cec02ce222e804`
(4,423 bytes) records controller 1 returned/reaped, null signal and only its
nonzero-controller error. Supervisor OS exit remains unknown; both PIDs are absent.
The packet is
`artifacts/staged/3c31286f5e27bbb443632b95ae37dede96ca13c4-dw9k6l8u`;
stage `0b3f1517dbc92e1553afba2f8714b03e40a30fb31ef481e85bdb91a5a23bad8d`
(592,210 bytes) is `checks_failed`/partial with five missing artifacts. Root joined
all twelve runtime channels with no failed case rows. Both pressure profiles
recorded two passes (804.73 and 809.35 seconds). The 32 controls, corrected
admission oracle and real GPU/wire proofs passed only as components.

Four strict coverage gates failed: workspace changed lines 1,126/1,196;
camera-output regions 3,559/3,769; camera-output changed lines 781/839; worker
changed lines 72/76. Every gate still requires greater than 95 percent. Warnings
about 3,747 headless and 7,267 renderer functions with mismatched data remain
unexplained, unmapped and unwaived. They do not excuse mapped misses, and no claim
is made that every cold coordinate is naturally reachable. No success summary,
audit, hosted collector or acceptance followed from this failed course.

The second failed root
`/home/nkoenig/work/gazebo/rust/gz-sim-r11-shared-test-helper-20261213`
remains frozen at tree `227b8699f950f2f8ae7a2df8864c08717f6f238b`.
Its normal `b40f16dd81c28d0a2a444bfa450187cfbe7e0b89658ea652e9394c3ca087e278`
(4,257 bytes, 8,452.136998 seconds) returned 1; parent
`ea84d8e9f3c8b0fbb774f6d15c0d4c0452098ee687fdb6c01e39e3d956592a23`
(4,422 bytes) records controller 1, returned/reaped, signal null and no faults;
its only error is the nonzero controller. Supervisor OS exit remains unknown.
The original packet is
`artifacts/staged/227b8699f950f2f8ae7a2df8864c08717f6f238b-vmqz16zb`;
its stage `32e27c968219e4f5e2cfc7f6b99613ed49470cd9bdaa2bfd8bca7c2daf14a291`
(528,317 bytes) is `checks_failed`/partial with 73 missing artifacts. Root joined
all 12 terminal runtime channels; the calibration admission oracle is the only
available test failure. Headless pressure recorded two passes in 821.15 seconds
and the R9 record is component CLEAR; these do not qualify the full normal.
Renderer coverage/pressure were not reached. A warning about 4,848 functions with
mismatched data remains unexplained, unmapped and unwaived. No success readers
or acceptance follow from that failed run.

The first failed root
`/home/nkoenig/work/gazebo/rust/gz-sim-r11-synchronized-rgbd-20261213`
remains frozen at staged tree `6cce07b046cc403629f581d2e52ae6101804b6cd`.
Its normal `dbd57a7bb94fa32b608ff6a1e81a552e998d1a6daee1858491385a3b096390fe`
(4,258 bytes, 72.472428 seconds) returned 1; parent
`c85e8139fce1f8a5a23504bc4fa28889a9823ced4d39d2ad8a2a231504490ef5`
(4,411 bytes) records controller 1, returned/reaped, with no signal or guard fault.
The original partial stage at
`artifacts/staged/6cce07b046cc403629f581d2e52ae6101804b6cd-xa0ckxg6/stage-result.json`
is `eb863174cb039267a77894007e1a5d703fdb9d6b1838a2831d509008d994cc8c`
(547 bytes), `checks_failed` with partial evidence. No success reader or audit was
run on that failure. That failed attempt supplies no qualification.

## Admission and explicit APIs

Add programmatic-only `CameraServer::new_synchronized_rgbd_pair` and
`CameraServer::new_synchronized_rgbd_pair_with_server_session`. Admit exactly one
loaded RGB camera and one loaded metric-depth camera, both 64 by 64, on the same
parent link with identical immutable bound local poses. Validate both IDs,
parents, kinds and complete pair membership before declarations or worker setup;
revalidate that binding before pause/demand gates, acquisition and publication.
Reject duplicate,
zero, foreign, missing, replaced or drifting identities without repairing them.

Both sensors must have the same admitted update rate, visibility mask, near/far
clip and selected calibration. Within each sensor, selected K and effective P
intrinsics must be equal; they must also match across the pair. Require zero
selected-K and effective-P skew and zero M76 projection offsets. Reject these
unsupported cases, never normalize them. Both resolved loaded frame IDs must be
nonempty and identical. Author the same `<frame_id>rgbd_optical</frame_id>` on
both sensors; retain legacy fallback/admission outside R11. This gives both
planes one coincident optical coordinate frame and truthful canonical K/P.
Validate all four distinct remapped image/info topic keys and existing message
budgets before IO. No additional sensor count, format, shape or Scene admission
is implied by a successful metadata load.

Both constructors retain the existing mixed-pair parameter list and return
`Result<Self, CameraServerError>`: `simulation: Simulation`, `world: &str`,
`options: ServerOptions`, `server_zenoh: zenoh::Config`,
`command_budget: NonZeroUsize`, and `camera_options: &CameraServerOptions`.
The selected shared-cohort methods are:

```rust
capture_synchronized_rgbd(&mut self) -> Result<CameraFrameProgress, CameraServerError>
pump_synchronized_rgbd(&mut self) -> Result<Option<Progress>, CameraServerError>
synchronized_rgbd_demand(&self) -> Result<Option<[(bool, bool); 2]>, CameraServerError>
synchronized_rgbd_worker_diagnostics(&self) -> Option<(Option<u32>, gz_render_client::ClientLifetime)>
```

Reuse `CameraFrameProgress { pumped: Option<Progress>, requested: Option<Progress> }`.
Demand is RGB then depth, each `(image, info)`. Read-only demand and diagnostics
return `None` for other modes and do not start, pump or retire a worker. Add
`Progress::RgbdImagesPublished` for both validated planes' local publication
success; it is not atomic network delivery. Capture and pump require synchronized
mode and reject other modes before effects. They operate outside critical
stepping, never repeat a committed tick and return one cohort result. In the new
mode, legacy scalar/per-owner `capture_all`, capture/pump and step mutators refuse
before tick or IO; they do not return independent pair rows. Common `tick`,
`prepare_io`, shutdown and `into_*` lifecycle boundaries remain. Existing scalar
and M71 calls retain their original behavior outside this new mode.

## One render, two planes

One cohort owns one schedule, one acquisition stamp, one bounded sequence shared
by the RGB and depth images, one worker/client and one capture slot. Freeze one
immutable scene/camera cut with both sensor bindings. A common stamp or two
independent M71 worker requests is insufficient. The worker copies RGB color
and stored single-sample metric-depth attachments from the SAME completed GPU
render into one owned paired readback operation. No independent next-update RGB
screenshot or separately rendered depth capture may masquerade as that cohort.

Private worker protocol version 9 adds explicit paired request/reply mode and
correlates both planes with the same request/cut identity and acquisition stamp.
Use an explicit capture mode rather than interpreting a scalar depth boolean as
a pair. Preserve the 128 KiB request and 2 MiB reply bounds, one-slot backpressure,
readback/cancel ownership and all scalar frame/dimension validation. A mismatched
worker version fails the handshake; no silent fallback. Paired mode admits only
64 by 64 planes. RGB and depth buffers each retain their existing exact byte
counts and finite/positive-or-positive-infinity depth rules. NaN, nonpositive or
partial depth words, wrong kind/size/identity/stamp, duplicate planes and stale
replies must fail before any paired image publication.

Validate BOTH planes and both encoded publication limits before the first image
put. Report failure of a later transport put as partial/failing cohort submission;
never retry it or claim atomic delivery. Never
intentionally publish a lone completed plane while waiting for, or after refusing,
its peer. Keep `gz.msgs.Image` RGB_INT8 and R_FLOAT32 and the existing CameraInfo,
attachments, discovery/type, byte layout and header/calibration conventions. Both
images share the acquisition stamp and bounded sequence; CameraInfo keeps its
existing canonical metadata/header fields. Separate upstream Zenoh puts are not
atomic multi-topic delivery: transport failure may expose a partial observation,
which must not be relabeled as a complete pair or retried into an invented frame.

## Demand, cadence and lifetime

Capture requires BOTH image demands. With fewer than two image demands and ANY
requested Info, publish only the requested CameraInfo on the common cadence,
with no worker/GPU capture. If a worker or pending pair already exists, whole-pair
invalidation and retirement guards take precedence until safe; the Info side path
cannot bypass retirement or invalid binding. A lone image demand without Info is
no eligible cohort demand: no GPU and no sampling-period consumption. No demand
starts no worker. Losing either image demand invalidates and retires a pending
pair; its completed pixels cannot be reused when demand returns. Both image
demands next permit capture on an eligible advancing cut, never an asymmetric
capture. Preserve M71's independent demand, schedules, workers and retirement
outside this mode.

Retain `SensorSchedule` / `request_due` cadence: nanosecond sampling phase, one
attempt per eligible committed advancing timestamp and no catch-up backlog.
Ordinary paused updates are ineligible; explicit steps while configured paused
remain eligible through their advancing committed UpdateInfo. Busy, retirement
and no eligible cohort demand precede period consumption. An admitted Info or
pair attempt consumes its period even if it later fails; do not retry the same
timestamp or duplicate Info after partial failure. Validate immutable binding
before these gates. These are the existing clock semantics, not a new schedule.

Keep the cohort slot Busy until both maps and any cancellation/drain retire.
Physics continues independently; Busy is never permission to repeat a tick.
Error, reset, removal of either sensor/parent, immutable-binding drift and shutdown
invalidate the whole pair and prevent old-generation publication. Loaded reset
restores original IDs, explicit synchronized intent and common sequence zero;
one-member removal has no scalar fallback and must release the cohort's worker/resources. Shared-session retirement
must not close the world's session or unrelated endpoints. Retain owned worker
reaping/join/lifetime evidence and fault/watchdog semantics; do not invent an
internally bounded GPU shutdown or universal process-absence guarantee.

## Required meaningful regression Source

All old tests and their original numerical/deadline/resource assertions remain.
Add bounded controls before running one consolidated verification batch:

| Boundary | Required independent oracle |
| --- | --- |
| Admission | Reject wrong count/kinds/IDs/parent/local pose/rate/clip/mask; unequal K/P, nonzero skew/offset, empty/different loaded frames, larger pairs and topic aliases before IO. Preserve legacy scalar 320 by 240 and M71 independent-pair positives/refusals. |
| Protocol/client | Worst-case v9 size, mode/version/kind/size/correlation/stamp/plane corruption, duplicate/partial/stale replies; both valid planes required, one slot through dual-map completion/cancel, then a second valid capture. |
| Actual GPU cut | One actual owned software Vulkan worker captures moving colored planes once. Compare all 4,096 metric-depth pixels with independently authored plane/ray geometry at the same cut using existing 1e-4 metre reference tolerance; RGB foreground/background/calibration/projected edge checks must agree with that depth cut. Mutate the scene after admission to demonstrate immutable-cut output, rather than only equal metadata stamps. |
| Scheduling/wire | Actual upstream subscribers receive canonical RGB/depth/Info/type/discovery, identical image stamps/common sequence and truthful K/P/frame. Verify common due cadence, paused silence, info-only no-worker, asymmetric image-demand no capture, strict both-demand acquisition and loss-before-commit invalidation; no atomic network-delivery claim. |
| Lifecycle/fault | Busy while physics advances, errors/cancellation and demand loss between readbacks, reset with completed/in-flight planes, removal of either sensor, last-cohort release, shared-session survival, finite worker exit/stall/corrupt-plane controls and successful fresh-generation reacquisition. |

Use maintained Rust/native worker and canonical wire helpers, not synthetic
success packets or a new capture/transport/test framework. Internal fault seams
may reject invalid replies; they do not replace actual worker/GPU positives.
Preserve existing primitive silhouette, clip, projection, depth +INF and numeric
oracles. Name and map actual test declarations only when their Source is written;
this table is required test intent, not a count or passing result.

## Implemented 36-declaration Source map — new boundaries unverified

The complete current Source has 36 added test declarations relative to the
original accepted c5ad39b3 base, independently counted in the actual files:
3 protocol, 2 map-state, 2 native GPU, 3 worker, 6 client, 13 camera-owner,
5 camera-application and 2 real-worker/wire courses. The prior 32 controls were
observed passing in the third normal, whose strict coverage failed; those are
component results only. Three new camera and one new worker declarations plus
stronger existing assertions are independently Source CLEAR and unexecuted.
They do not predict closure of any cold coordinate or transfer qualification
to the new Main integration. The complete current Source is mapped as follows:

| Source | New declarations and meaningful controls |
| --- | --- |
| `crates/gz-render-protocol/tests/private/protocol.rs` | 3: v9 complete bounded pair, metadata/domain refusals, partial/corrupt/duplicate-field reply rejection. |
| `crates/gz-renderer/src/rgbd.rs` | 2: either map completion order, first-result retention, error/poison/cancel holding the cohort through the second callback. These controlled callback states are not GPU proof. |
| `crates/gz-renderer/tests/private/gpu.rs` | 2: effect-free admission, actual background dual-copy/cancellation and shared legacy slot; native texture format/extent/sample/usage refusal. |
| `crates/gz-render-worker/tests/private/worker.rs` | 3: complete typed request conversion and one capture slot through pending, cancellation, replacement, error and paired completion; received cancellation/replacement suppresses an already-buffered old pair, preserves foreign-cancel/Busy/kind guards and admits exact fresh ID/epoch/planes. This internal lifecycle oracle is not GPU proof. |
| `crates/gz-render-client/tests/private/client.rs` | 6: distinct-mode admission, v8 refusal, two valid paired captures, scalar substitution/identity/stamp refusal, corrupt-plane rejection and cancelled/stale reply control. Authored peer planes are correlation fixtures, not renderer proof. |
| `crates/gz-camera-output/tests/private/synchronized.rs` | 13: retained pair/calibration/identity/key/budget/writer/cadence/Busy/payload/stamp/reset/demand/Info-only/terminal-worker controls; literal SDF curved geometry, owned IDs, origin and calibration at one committed cut; actual wrong-kind/system-fault/closed-peer admission and writer rollback. Existing cases add malformed RGB/no-half-put, readonly binding refusal without cancellation and blocked-retirement/no-Info assertions. CPU extraction and private byte-publication seams are not GPU proof. |
| `crates/gz-camera-output/tests/private/synchronized_application.rs` | 5: retained before-IO/mode/member-removal/reset/ancestor/session controls; a real Finalize material fault rejects a committed cut without publication/replay, then a later due cut exercises actual missing-worker errors through both public capture and pump with terminal-client retirement and no consumed-cut retry. Existing cases add shutdown, absent-pair and pending-reset observations. |
| `crates/gz-render-worker/tests/synchronized_rgbd.rs` | 2 actual-worker/canonical-wire course declarations: `real_synchronized_rgbd_preserves_one_cut_calibration_demand_and_reset` and `real_synchronized_rgbd_shares_world_session_without_retiring_its_other_endpoints`. |

The four new declarations are
`cancelled_or_replaced_cohort_suppresses_a_completed_pair_then_accepts_a_fresh_capture`,
`synchronized_curved_scene_preserves_authored_geometry_origin_and_calibrated_cut`,
`synchronized_wrong_identity_system_fault_and_closed_peer_refuse_cohort_admission`
and `synchronized_public_failure_paths_preserve_the_cut_and_retire_terminal_clients`.
Their bounds use the maintained helpers; no fake successful frame, fabricated
native return or weakened deadline/threshold substitutes for a real boundary.

Both actual-worker course variants require four actual MP discovery receipts,
canonical type/provenance/calibration, no GPU for Info/asymmetric demand, a frozen
20 ms cut while the scene changes at 30 ms, and all 4,096 independently authored
depth/RGB pixel checks with the retained 1e-4 metre depth tolerance. They retain
Busy without repeated physics, cancellation of a completed 40 ms pair without a
lone publication, actual worker retirement, fresh 50 ms common sequence 2,
pause/reset sequence zero and exact worker/lifetime shutdown observations. The
shared-session variant also retains an actual publisher-matching and single-put
sentinel receipt for the world's unrelated endpoint. These are required oracles
in regression Source. Their third-normal component passes do not qualify the
new combined candidate or replace its required coverage and exact-source gates.

## Applicable gates and exclusions

Keep the maintained default/headless profile free of GPU-renderer dependencies;
its existing CPU render-client/protocol/scene dependencies remain.
The existing renderer profile must exercise `gz-renderer/gpu`,
`gz-sim-cli/rgb-camera` and its maintained feature union with real matching
`gz-render-worker` output and worker RAW custody. Both strict normal profiles,
actual-parent changed-line and workspace/per-crate line/region >95% gates,
required hooks, exact hosted CI, independent local/official DATA and compatible
nonforced Main publication precede acceptance. Hosted renderer uses its selected
Mesa llvmpipe CPU adapter: real software Vulkan evidence, not physical-GPU or
universal-hardware qualification. Keep existing command/channel deadlines and
resource/fault/cleanup guards; no missing GPU profile or skipped application
control counts as success. Do not run checks until the complete implementation,
regression/docs batch and whole independent Source review are clear.

No new CLI flag, installed launcher, package/distribution/viewer/browser scope,
320 by 240 pair, arbitrary resolution, point clouds, stereo, ROS 2, dependency,
physics feature, transport facade or solver is selected. Existing M71 independent
pairs and 320 by 240 scalar semantics remain unchanged. No throughput/universal
memory-fit claim. The R2–R9 browser exception does not waive any R11 obligation.
Preserve all accepted history, failed originals, Fuel, targets, frozen/pending
trees and the persistent manual demo; no stop/restart or expiry is authorized.
