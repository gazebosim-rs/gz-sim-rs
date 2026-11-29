<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M117: explicit single triggered-depth capture

M117 adds one explicitly selected 64x64 triggered depth camera to the existing
camera application. Budget: at most five working days including review and all
mandatory gates. The owner requested the next phase on 2026-11-24. Source work
can overlap the current SSD hold; that does not release verification or imply
qualification or acceptance.

The isolated candidate starts at M116 commit `1a3706d1` with the exact reviewed
Ruby-free tooling foundation tree `68852ae9`. M116 passed its full normal, and
the Ruby-free C++ reference passed its build/probe. Neither result qualifies
M117. Keep both older candidates and all failure evidence frozen. The combined
completed tooling/M117 source may share one final mandatory verification cycle;
retain every required independent local, hosted and official audit.

## Dependency refresh before qualification

After the owner resumed on 2026-11-29, disk capacity was available, but host
security updates invalidated the recorded native-reference tool and library
identities. The isolated successor updates the binutils pin and fixed signed
snapshot as described in [the native-reference guide](ZENOH_NATIVE_REFERENCE.md).
Keep the original M117 tree `91fe1e01` and M118 source tree unchanged. Build and
probe a fresh Ruby-free C++ reference, then qualify this complete M117 successor
once. Reconcile the M118 feature delta against the actually qualified successor;
no old native or product results transfer. All original runtime behavior, test
bodies, thresholds and qualification gates remain required.

## First qualification failure and correction

The complete normal on source `0a8f76b1` actually exited 1 after 4,476.733 seconds.
The new CLI test `selected_depth_runtime_keeps_pure_kind_and_worker_preflight`
failed in both profiles: its bare camera-binding fixture had no Sensors system,
so camera preparation correctly returned no output owner and Runtime selected
the headless path. The test therefore never exercised its promised pre-IO refusal.
Keep the original failure, source, transcripts and packet unchanged.

The isolated correction adds the same local Sensors declaration already used by
the retained RGB preflight test. It verifies exactly one configured world and the
actual loaded kind/trigger flag before calling Runtime. All four table entries,
relative worker path, exact typed/string errors and subprocess success guards
remain. Production fallback behavior, the shared fixture and old tests are not
changed. Finish the available finding batch and independent review before one
formatter and full normal retry; no failed-run coverage or acceptance is inferred.
The eight native inputs are unchanged, so reuse the separately qualified fresh
reference only under the maintained validation contract.

## Selected behavior

Add `supports_triggered_depth_camera_sensor`,
`triggered_depth_camera_calibrations`, `extract_triggered_depth_camera`,
`CameraServer::new_triggered_depth_with_server_session`,
`validate_triggered_depth_camera_endpoints` and the matching external Server
constructor. Add default-off `--camera-triggered-depth`, requiring the existing
worker/server selection and conflicting with RGB-trigger, mixed and RGB-family
modes. Keep all existing public signatures and the RGB/legacy admission domains.
Private explicit kind selectors may share validation and execution kernels;
never widen a helper named triggered RGB to admit depth.

Admit exactly one live or loaded-original depth CameraSensor with triggered
metadata in the current calibrated 64x64 domain. This does not change the
existing authored pixel-format constraint, calibration, visibility, clipping,
geometry or projection rules. Loading metadata starts no subscription, worker
or publisher. Legacy APIs still refuse triggered depth. No live or loaded-original camera role means no
trigger owner, reservation, callback, worker or additional Session.

Use the existing image/CameraInfo naming sequence and the already-normalized
image topic for the default `/trigger` sibling. Explicit trigger topics retain
the existing single remap/qualification path. All three keys must be distinct
and disjoint from every live and loaded-original reservation before IO. Removal
retains the original role and keys for reset; a replacement cannot take them.

Reuse the exact M116 Boolean attachment, payload bound (64 bytes intersected
with the configured global limit), one pending bit and generation ownership.
True, false and default Boolean events latch; malformed, wrong-type and oversized
samples cannot clear an existing event. Coalesce bursts. Busy, paused and locally
inactive owners retain one bit. Consume at most once at a committed advancing
active step, even without demand; no-demand and info-only paths need no worker.
Forced sampling preserves the periodic schedule phase. Never replay a consumed
attempt after failure. Reset, removal, drift, Session closure and terminal Drop
invalidate old callbacks and buffered outputs before key reuse. Worker-only
retirement remains reusable for a fresh event. Keep the shared Server Session.
This is the established bounded asynchronous policy, not native Manager timing
equivalence: native force and early latch consumption differ.

Use the existing calibrated-depth worker request and Image encoding unchanged:
R_FLOAT32, step 256, 16,384 little-endian bytes, positive axial metres and positive
infinity for background. Reject NaN/nonpositive depths through existing guards.
Image and CameraInfo retain matching acquisition stamps, frame and calibration;
the Image retains its increasing per-owner sequence. CameraInfo gains no sequence. Do not add point clouds or alter RGB publication.

## File leases and regression source

- Root: Scene `src/lib.rs` and `src/producer_guard.rs`, render-scene `src/lib.rs`,
  CLI `src/main.rs` and `src/live.rs`, their new phase-specific regression leaves,
  shared guides/catalog/roster and integration. Preserve old CLI struct literals
  and call signatures through narrow private wrappers where needed. Root also
  owns the exact old-test dispositions listed below.
- Camera owner: camera-output `src/lib.rs`, `src/scheduled.rs`,
  `src/application.rs`, and new `tests/triggered_depth.rs` plus
  `tests/private/m117_triggered_depth.rs`. Own kind selection, latch and lifetime
  integration together. Preserve the old triggered-RGB test bodies.
- Server/native owner: Server `src/lib.rs`, `src/triggered_camera.rs`, new
  `tests/private/m117_triggered_depth.rs`; worker
  `tests/m117_triggered_depth.rs`; append one depth-trigger mode to existing
  `tests/fixtures/camera_subscriber.cc`. Keep all old C++ modes and registration.
- Independent reviewer: inspect the complete batch and integration seams; send
  all findings before any formatter, test, lint, build or native execution.

WorldIo's three-key reservation is already generic; no change is leased there.
Any additional path requires a concrete batched finding before edits. There is
no renderer/protocol/schema/physics/native SDK/Fuel/demo implementation lease.

Regression source must cover selected-depth versus legacy/RGB refusals; exact
keys/remaps and absent-original reservation; one-bit false/default/burst and bad
wire admission; no-trigger/no-demand/info-only laziness; advancing/paused/busy/
inactive clocks and cadence preservation; reset, metadata/ancestry drift,
retirement/quiescence and fresh recovery. A real software-worker/native C++
observer must witness two pre-period depth Image/CameraInfo pairs, axial geometry
and infinity background, sequence/calibration/stamps, and an advancing quiet
window with neither new request nor buffered publication. Observe pending input
before advancing; native local send success alone is insufficient. Keep all old
bodies/assertions except the reviewed dispositions below. Strengthen the
existing default-feature-disabled auxiliary case to cover both trigger modes.

## Explicit retained-test dispositions

Admitting triggered-depth metadata changes exactly two old loader-refusal
premises. Keep the case IDs, exact depth inputs and every neighboring assertion:

- Scene `tests/m116_triggered_camera.rs`:
  `explicit_triggered_rgb_admission_preserves_legacy_and_shared_metadata_limits`
  now loads the same depth input, then proves legacy and RGB-only predicates
  still reject its actual metadata. M117 separately proves selected-depth support.
- CLI `tests/private/triggered_rgb_cli.rs`:
  `triggered_runtime_selection_preserves_legacy_preflight_and_refuses_periodic_or_depth`
  now proves the same input loads with the exact identity, then remains refused
  by legacy and explicit RGB execution. M117 separately proves depth selection.
- In that same CLI leaf, append an unconditional depth argument/run/error block
  after the original statements of
  `triggered_rgb_without_build_feature_refuses_before_loading_the_world`.
  Preserve the complete old statement prefix, ID and argv. The unchanged bounded
  no-default-features invocation must execute this one strengthened case once,
  checking both RGB and depth before any world/worker access. Count no new
  auxiliary ID. The existing nine-source hash closure binds the new bytes;
  prior one-scenario evidence cannot qualify this strengthened case.

These are metadata-admission and assertion-strengthening changes, not deleted
negative coverage. All other old test bodies, verifier/retention schemas,
strict artifact features and actual one-case execution requirements stay exact.

## Qualification and exclusions

Finish implementation, regression source, documentation and independent review;
batch findings, then one affected formatter and one consolidated mandatory full
normal. Keep both profiles, strict crate/workspace and changed-base coverage,
native fixtures, feature-disabled proof and exact hosted/official gates. Derive
new control counts and strict bases from the actual parent; do not forecast
passes. Existing 510 Python methods remain obligations until executed.

The fresh Ruby-free C++ SDK can be selected only if all eight bootstrap input
files remain byte-identical and the maintained reference validator accepts it.
Do not retarget the old M58 runtime receipt or rewrite an old SDK. Required
resource floors and the 33 GiB initial SSD reserve remain unchanged. The
outstanding space question releases no automatic retry or new eviction.

Exclude depth point clouds, multi-camera/mixed triggering, new image sizes,
noise/distortion/clip expansion, new workers/renderers/transports/schemas or
runtime frameworks, native renderer binary-equivalence claims, DART/MuJoCo,
Fuel, cleanup and live-demo actions. Accepted M1–M76/202 slices remain unchanged;
formal M77 browser and owner-confirmed shutdown evidence still gate acceptance.

## Pinned native source

Native `gz-sensors` commit `8ddf4c17be8a434c51b51d5be7c866fb69aaa54f`:
`src/DepthCameraSensor.cc`, SHA-256
`5d5f13d156e144e91484c119eca508d50569086f5314ff164503226d2b33726b`,
21,360 bytes: triggered fallback 288–296, info/no-depth-demand 540–565 and
R_FLOAT32 publication 583–609. `src/Sensor.cc`, SHA-256
`5fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2`,
20,042 bytes: forced/latch policy 490–552 and Boolean event 660 onward.
These are read-only source observations, not an installed sensor/render proof.

## Reviewed Source census

The complete implementation declares 25 new Rust cases: 11 headless and
19 renderer, with five shared, 12 public and 13 private. No new auxiliary ID is
added; the existing feature-disabled case now checks both RGB and depth. The
combined obligations are H469/R399 and 510 Python methods. These are Source
declarations and retained-control requirements, not executed passes.

Independent review closed the full code batch with two pre-execution findings:
historical JSON raw Unicode preservation and a box-only depth request oracle.
Correct them together, complete the roster/census peer review, then format once.
All runtime results remain unknown and final verification is still capacity held.

## Corrected-normal coverage finding and launch-control correction

The2d8a corrected normal genuinely failed after4490.565086395 seconds (outer/Git1).
Its originally failing preflight case passed in both profiles. Independent retained
analysis found no failed test IDs/compiler errors, all aggregate line/region
thresholds above95%, and only CLI changed-line shortfalls across all22 bases.
The immediate result is76/97; older groups are72/100,84/106,156/186 and157/187,
identical in both profiles. These are retained observations, not qualification.
Preserve the failed source, full transcripts and sealed2d8a-cojft4ro packet.

The complete available finding batch selects one additional private CLI control:
a real finite triggered-depth launch through crate::run with two1ms TPE steps,
actual terminal time/iteration/body identity oracles, and child-owned ephemeral
loopback/no-discovery configuration. An absolute nonexistent worker is valid with
no image interest or trigger; no worker should start. The production terminal
summary is plain text. Keep both old test bodies/prefix intact, all production
behavior/native inputs, strict bases/thresholds and existing auxiliary controls.
No assertion is removed to improve coverage. This exercises the28 new launch/
dispatch lines absent from the retained export; two older inline assert-macro
lines are retained. Real triggered depth images remain covered by existing cases.

Finish regression source, docs/roster and whole independent review before one
formatter and full mandatory retry. No test/lint/native replay has run in this
new isolated correction. No new acceptance, publication or pass is inherited.
