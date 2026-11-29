<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M118: periodic RGB camera runtime rate control

The current integrated contract is [M118_M121_RATE_WAVE.md](M118_M121_RATE_WAVE.md).
It uses actual locally qualified04b as parent and combines the complete rate source
with the reviewed native dependency closure correction in one new candidate. All
actual per-phase observations and full normal/local/exact-hosted/official/formal
gates remain required. No earlier pass transfers; no operation is released here.

## Historical source-preparation basis and retained feature contract


M118 adds programmatic rate control for one existing periodic 64x64 RGB camera.
Its budget is at most five working days, including review and mandatory checks.
The original reviewed and formatted source is frozen at tree `00d5a766`, with
M117 source foundation `91fe1e01` and normal-only M116 parent `1a3706d1`.
After the owner's 2026-11-29 resume, this new isolated source composition carries
that exact rate-control implementation onto the reviewed M117 host dependency
refresh, source tree `0a8f76b1`. The current Git parent remains `1a3706d1`.
The fresh Ruby-free native reference passed; the separate M117 mandatory cycle
is running. Neither source copying nor earlier results qualify M118.
Before verification, adopt the actually qualified M117 successor and independently
review any affected changes. Do not run a second qualification merely for this
intermediate source preparation.

## Behavior and boundaries

Add `CameraServer::camera_update_rate` and `set_camera_update_rate`, backed by
`ScheduledCameraOutput::update_rate` and `set_update_rate`. Return a
`CameraRateInfo` containing `authored_rate_hz` and `effective_rate_hz`.
The setter itself is the opt-in; existing constructors and defaults stay intact.
Keep the runtime override with the output owner, never in immutable SDF metadata.

Follow native `Sensor::SetUpdateRate`, not its separate capped `set_rate` service:
negative requests become zero; there is no authored-rate ceiling. Preserve
negative zero and NaN; NaN and zero mean continuous sampling. Positive infinity
uses the existing one-nanosecond minimum tick. Reject a finite unrepresentable
period before changing either rate or schedule. Initial effective rates retain
the raw authored value, as native loading does; a negative initial value is
continuous. Only calling the setter applies negative-to-zero normalization.

The getter is read-only. The setter validates the clock and live owner, clones
and validates the existing schedule, then commits the effective rate and schedule
together. It does not step, publish, query demand, declare IO or spawn/retire a
worker. Preserve the pending deadline and phase, last attempt, acquisition,
image sequence, identifiers, keys and Session. Finite-to-continuous changes must
be eligible at the next otherwise eligible advancing step even if an old finite
deadline is still in the future. Keep one attempt per timestamp and the existing
pause, inactive, no-demand, Busy and retirement rules.

Expose the existing guarded schedule rate-change primitive. Make `is_due`
recognize continuous sampling without changing any positive-period behavior.
This is the small shared dependency needed for the new camera API; retain old
IMU/lidar tests and the existing rate-change implementation.

Only one periodic RGB owner is admitted by these new APIs. Absent, triggered,
depth, pair, mixed and family owners have typed refusals. Invalid identities,
ancestry, metadata or epochs cannot mutate the override or revive retired IO.
The application preserves its closed-server refusal through a pure check; the
new APIs must not invoke older guards that retire IO on failure. Same-owner
worker retirement preserves the override; loaded/reset owner reconstruction
restores the authored rate. This is an owner-lifetime override, not an SDF edit.

## Ownership and regression source

- Root owns shared Scene schedule exposure/continuous-due correction, a new
  schedule regression leaf, integration, delivery guides and planning.
- Camera owner owns the rate DTO/error exports, scheduled-output fields and
  methods, and new scheduled-owner public/private regression leaves.
- Application owner owns the CameraServer wrappers/error conversion and new
  application/real-image regression source, using existing worker/transport.
- An independent reviewer reviews the complete source and all shared seams.
  Batch findings and corrections before formatting or running checks.

Measure independent timestamp oracles: for an initial 100 Hz owner, changing to
50 Hz at 3 ms preserves the 10 ms deadline, then yields 30/50 ms. A 200 Hz request
above that authored rate is accepted and yields 10/15 ms. Cover continuous and
nonfinite transitions, invalid-period atomicity, unchanged in-flight acquisition
and sequence, same-timestamp/no-demand/paused/inactive behavior, reset and all
owner/mode refusals. Include real software-worker Image/CameraInfo output at the
new cadence, with actual frame stamps and sequence, not only schedule fields.
Keep existing test bodies/assertions and mandatory native interoperability.

Complete implementation, meaningful regression source, documentation and
independent review before one affected formatter and one consolidated mandatory
verification cycle. Preserve the full staged hook, both profiles, strict coverage,
independent local DATA, exact hosted CI and original-artifact audit. No tests,
lint, build, native replay or publication are released by this source selection.
Fresh resource admission and all mandatory gates still apply.

No rate service, CLI command, trigger expansion, depth-rate API, dynamic sensor,
new renderer/worker/protocol/schema/framework, Ruby, DART/MuJoCo, Fuel, cleanup or
live-demo action is included. Accepted 76 phases/202 slices remain unchanged;
formal M77 browser and owner-confirmed shutdown gates still apply.

## Native source

Pinned `gz-sensors` commit `8ddf4c17be8a434c51b51d5be7c866fb69aaa54f`,
`src/Sensor.cc`, SHA-256
`5fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2`:
direct `SetUpdateRate` at 476–485 and cadence at 489 onward. The capped service
at 410–442 is a separate API. These are retained source observations; M118's
functional output and every qualification result remain unexecuted.

## Completed source review

Implementation and regression source are complete. The 14 new Rust declarations
are two headless and 14 renderer, with two shared, six public and eight private;
there is no new auxiliary case or Python method. They are not executed passes.
Independent source review cleared the shared schedule and output-owner lanes.
The application review found one stale type comment, corrected to distinguish
the absent remote rate service from the new direct API. Existing tests remain
unchanged. Final documentation/census review and the single formatter are complete;
independent formatting-only review preserved every assertion, literal and test ID.
M117 qualification and genuine predecessor adoption remain pending while its
separate cycle runs. M118 checks remain held.
