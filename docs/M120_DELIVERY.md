<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M120: independent periodic RGB-pair runtime rate control

The current integrated contract is [M118_M121_RATE_WAVE.md](M118_M121_RATE_WAVE.md).
It uses actual locally qualified04b as parent and combines the complete rate source
with the reviewed native dependency closure correction in one new candidate. All
actual per-phase observations and full normal/local/exact-hosted/official/formal
gates remain required. No earlier pass transfers; no operation is released here.

## Historical source-preparation basis and retained feature contract


Budget: at most five working days including review and mandatory verification.
Prepare source over reviewed M119 tree `09317f773dfff3da43582972d54ad321b9fa9028`.
The actual Git parent is normal-only M116 `1a3706d1`; no copied source inherits
qualification. Preserve frozen M117/M118/M119 and all failed M117 evidence.
The hook that was running at selection has retired with a coverage failure.
Adopt the genuinely qualified M119 successor and review any differences before
M120 product checks. No check is released by this contract.

## Behavior and error ordering

Add only `CameraServer::pair_camera_update_rate(camera_id)` and
`set_pair_camera_update_rate(camera_id, hz)`, returning the existing CameraRateInfo.
Admit original periodic RGB-pair intent with two captured RGB kinds and no
trigger/family selection. Scalar RGB/depth methods retain their pair refusals.
Reuse each existing CameraPair.outputs slot's ScheduledCameraOutput, schedule,
authored/effective rate, captured binding, worker and shared Session. Add no new
output owner, selector framework, scheduler, transport, dependency or state.

Both methods first reject a closed server. The setter then validates the clock
before mode, original-ID membership, lifetime and requested-period validation.
No camera intent returns NoCamera; other modes return UnsupportedMode. An ID
outside immutable pair_ids returns a new typed CameraRateError::UnknownCamera(id).
An original target whose owner is removed, lost, reset or invalid returns
OwnerInvalid. Preserve current typed failures otherwise. Rate admission must be
pure, including pending preparation, epochs, session closure, identity, metadata,
original set/cardinality and captured ancestry. Validate the entire present pair,
not only the target; reject new/unowned or forged peers. Do not call mutating
current_pair, require_running, require_prepared, demand or capture helpers.

Preserve existing surviving-subset behavior: a genuinely despawned nontarget
original peer may be skipped without pruning it. A healthy surviving original
remains controllable before and after normal capture pruning. A removed target
fails. Original intent and live ownership are different sets.

Native direct Sensor::SetUpdateRate policy remains unchanged: negative requests
become zero without an authored ceiling; retain signed zero/NaN and continuous
zero/NaN, positive infinity's one-tick period and atomic invalid finite periods.
Initial authored metadata is raw. Changes preserve selected-slot pending deadline,
phase, last attempt, in-flight stamp, sequence, calibration, keys, IO and epoch;
all peer state and cadence stay unchanged. Keep pause/inactive/no-demand/Busy and
one-attempt-per-timestamp semantics. Worker retirement retains an override; loaded
reset reconstruction restores both authored rates.

## Regression and native source obligations

Use unchanged examples/m63_two_rgb_cameras.sdf, authored A=10 Hz and B=20 Hz.
Independent oracles after initial 1 ms and A change at 3 ms: 5 Hz yields A stamps
1/100/300/500 ms; 50 Hz yields 1/100/120/140/160/180/200 ms. B remains on its
50 ms cadence. A subsequent B=25 Hz change at 7 ms preserves B's pending 50 ms
deadline then 90/130/170 ms, without changing A. Cover mode/clock/ID/error ordering,
pure failure repair, nonfinite/invalid atomicity, no-demand admission, original
removal versus unknown ID, in-flight ownership, retirement and reset.

Two real software-worker controls must check distinguishable RGB views and their
full calibration, exact acquisition stamps and independent sequences: 64x64 RGB,
192-byte rows, 12288 bytes, retained M63 red/blue centers, green upper-left and
opposite-color lower-right oracles. Preserve every existing regression body.
No fake frame/pose, telemetry facade or old qualification replay.

Pinned gz-sensors source commit 8ddf4c17be8a434c51b51d5be7c866fb69aaa54f,
Sensor.cc SHA256 5fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2,
confirms raw load and negative-only direct setter clamp, without a ceiling.
This is a retained source observation, not a native runtime pass.

## Ownership and completion

Application lane owns application.rs, narrow lib.rs typed error/display, and new
private application controls/registration. Image lane owns new public application
and actual two-worker test leaves. Root owns this contract, integration, guides,
catalog and census. Independent reviewer checks the entire completed batch.
Finish implementation, regression source, docs and independent review; batch all
findings before one affected formatter and the consolidated mandatory hook,
strict coverage, local DATA, exact hosted CI and official audit. No per-edit tests.

Exclude pair depth/mixed/family/trigger rates, service/CLI expansion, worker or
Scene production edits, Cargo/schema/renderer/framework changes, Ruby, DART,
MuJoCo, Fuel, cleanup and live-demo actions. Accepted 76 phases/202 slices and
formal browser/owner-confirmed shutdown acceptance remain unchanged.

## Source declarations

The completed regression source declares 12 renderer-only controls: five private
application controls, five public application controls and two actual two-worker
RGB cases. No headless, Python or auxiliary IDs are added. These are declarations,
not observed passes. Whole independent review identified one pending-deadline oracle correction and
raw historical JSON preservation; both are corrected before formatting. The
remaining implementation, regression source and census are Source-clear. Qualified M119
adoption may add predecessor correction controls; reconcile that inherited roster
before checks. At selection M117's corrected hook was running; it subsequently
failed changed-line CLI coverage76/97 in both profiles. The full failure batch is
closed; no M120 qualification is inferred from any predecessor observation.

## Completed source batch

Whole independent review and both batched corrections are complete. One Rust
1.97.1 formatter ran on the five owned Rust files; independent equivalence review
confirmed only whitespace, comma and equivalent brace-wrapper changes. All728
existing test files, the existing scalar methods and native inputs are unchanged.
The12 new cases remain uncompiled/unobserved. No M120 product checks, commit or
publication ran; actual qualified M119 adoption and all mandatory gates remain.
