<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M119: explicit periodic depth-camera runtime rate control

The current integrated contract is [M118_M121_RATE_WAVE.md](M118_M121_RATE_WAVE.md).
It uses actual locally qualified04b as parent and combines the complete rate source
with the reviewed native dependency closure correction in one new candidate. All
actual per-phase observations and full normal/local/exact-hosted/official/formal
gates remain required. No earlier pass transfers; no operation is released here.

## Historical source-preparation basis and retained feature contract


Add programmatic runtime rate control for one existing periodic depth camera.
Budget: at most five working days including independent review and all mandatory
verification. This source preparation starts from reviewed M118 integration tree
`b88fcc0a` while M117's separate normal runs. The actual Git parent remains
normal-only M116 `1a3706d1`; neither source foundation is product-qualified.
Preserve the frozen M117/M118 candidates and running verification. Adopt the
actually qualified M118 successor and review resulting differences before any
M119 product check. Source copying transfers no qualification.

## Selected behavior

Add `ScheduledCameraOutput::depth_update_rate` and `set_depth_update_rate`, and
`CameraServer::depth_camera_update_rate` and `set_depth_camera_update_rate`.
These explicit opt-in APIs support exactly one periodic depth owner. Preserve
the existing RGB APIs' admission, error ordering and depth refusal. Do not broaden
an RGB-specific public method or alter any existing test body or assertion.

Reuse `CameraRateInfo`, `CameraRateError`, the owner-local authored/effective
rates, existing schedule and captured identity/ancestry. A concrete private
RGB/depth mode parameter may share the existing validation and setter kernel;
do not add a new scheduler, state owner or general selection framework.

Follow native direct `Sensor::SetUpdateRate`: negative requests become zero,
without an authored-rate ceiling; retain signed zero and NaN, continuous zero/NaN
and the one-tick positive-infinity period. Invalid finite periods fail atomically.
Initial effective values retain raw authored metadata; only setter requests clamp
negative values. The pinned native source was rechecked before implementation leases were released.

Getter and setter failures are pure. Preserve existing clock-first setter
validation, closed-server and original owner/key/session/epoch/ancestry checks.
Do not poll demand, declare IO, step physics, publish, spawn/restart/retire a worker
or reconstruct an invalid owner as a side effect. Absent, RGB, triggered, pair,
mixed and family modes have typed refusals. The error's display text must describe
the selected mode truthfully without changing its existing typed variants.

Successful changes preserve the pending finite deadline and phase, last attempt,
in-flight acquisition, image sequence, immutable SDF metadata, calibration and
worker/IO ownership. Finite-to-continuous is eligible on the next otherwise
eligible advancing step. Same-owner worker retirement keeps the override;
loaded/reset owner reconstruction restores the authored rate. Keep all existing
pause/inactive/no-demand/Busy and one-attempt-per-timestamp behavior.

## Pinned native contract

The common sensor implementation at gz-sensors commit
`8ddf4c17be8a434c51b51d5be7c866fb69aaa54f` retains raw authored rates at load
and clamps only negative direct setter requests. `src/Sensor.cc` is SHA-256
`5fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2`;
`src/DepthCameraSensor.cc`, SHA-256
`5d5f13d156e144e91484c119eca508d50569086f5314ff164503226d2b33726b`,
uses that common base. This is a source observation, not a new native runtime pass.

The production camera crate does not directly depend on sdformat. Keep Cargo
unchanged: the private mode helper may compare the existing inferred sensor type's
`as_str()` with the two fixed internal literals `camera` and `depth_camera`.
Do not expose a dynamic mode selector. The retained M6 depth fixture's finite
interior oracle is 4 m, with positive-infinity background; its 64x64 R_FLOAT32
payload has a 256-byte row step and 16,384 bytes. Use its actual calibration.

## Regression source and acceptance

Use independent timestamp oracles: a 100 Hz owner changed at 3 ms to 50 Hz keeps
the 10 ms deadline then yields 30/50 ms; 200 Hz is accepted and yields 10/15 ms.
Cover depth-specific API admission, clock/identity/epoch/pure failure repair,
nonfinite and invalid-period atomicity, in-flight state, retirement and reset.
Real software-worker controls must publish depth Image/CameraInfo at the changed
cadence, checking R_FLOAT32 encoding, actual finite/+infinity pixel values,
calibration, exact stamps and sequence. No fake pose, forged frame, new telemetry
or observer replay. Preserve all prior M118 RGB and mode-refusal controls.

Finish all implementation, meaningful regression source, documentation and whole
independent review; batch findings before one affected formatter and the final
consolidated verification cycle. Preserve the full normal hook, both profiles,
strict workspace/crate/changed-base coverage, independent local DATA, exact hosted
CI and original official audit. Required controls are Source declarations until
actually observed. No M119 check is released by this document.

## File ownership and boundaries

- Output owner: `scheduled.rs`, narrowly related `lib.rs` rate docs/error display,
  and a new private M119 scheduled-owner regression leaf and registration.
- Application owner: `application.rs`, a new public camera application test leaf
  and real depth-worker regression leaf. No shared Scene/schedule changes.
- Root: integration, this contract, current instructions and planning/catalog,
  test census and serial heavy verification releases.
- Independent reviewer: native contract, all code/test/doc batches and integration.

No rate service/CLI, RGB API widening, trigger/pair/mixed/family rates, new scene
loader, worker/renderer/protocol/schema/dependency/framework, Ruby, DART/MuJoCo,
Fuel, cleanup or live-demo action. Accepted 76 phases and 202 slices remain;
formal browser and owner-confirmed shutdown gates are separate requirements.

## Completed source batch

The output-owner and application lanes are complete and independently reviewed,
with no review findings. The ten new renderer-only test declarations are four
private scheduled-owner controls, four public application controls and two public
real depth-image controls. There are no new headless, Python or auxiliary IDs.
All 725 existing test files and the eight native inputs remain unchanged. The
complete source census and final formatting are recorded separately; no test
passes or qualification are inferred from this review. Before product checks,
adopt the genuinely qualified M118 predecessor and review resulting differences.
