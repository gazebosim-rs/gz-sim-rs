<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M121: independent periodic depth-pair runtime rate control

The current integrated contract is [M118_M121_RATE_WAVE.md](M118_M121_RATE_WAVE.md).
It uses actual locally qualified04b as parent and combines the complete rate source
with the reviewed native dependency closure correction in one new candidate. All
actual per-phase observations and full normal/local/exact-hosted/official/formal
gates remain required. No earlier pass transfers; no operation is released here.

## Historical source-preparation basis and retained feature contract


Budget: at most five working days including review and mandatory verification.
Prepare source on reviewed M120 tree `ab09f5388ede80e48c2f0bc7d32660d55a30a5de`.
Actual Git parent remains normal-only M116 `1a3706d1`. Source copying transfers
no qualification. Preserve frozen M117–M120 and the running M117 normal93056.
Adopt the genuinely qualified M120 successor and independently reconcile all
resulting differences before M121 checks. No check is released by this contract.

## Selected behavior

Add only `CameraServer::depth_pair_camera_update_rate(camera_id)` and
`set_depth_pair_camera_update_rate(camera_id, hz)`, returning existing
CameraRateInfo/CameraServerError. Admit original periodic depth-pair intent,
including existing separate and shared-world-session constructors. Keep scalar
RGB/depth and RGB-pair methods, their mode refusals and every old test body intact.
Do not broaden an existing public RGB method or introduce another constructor.

Reuse current PairKind::Depth, captured [CameraKind::Depth;2], immutable pair_ids,
per-slot ScheduledCameraOutput, shared Session, bindings and rate/schedule kernel.
The existing pure pair validator may take a private fixed CameraKind parameter;
retained RGB callers remain hard-coded Rgb. Depth validates each present slot
with depth_update_rate, and mutates only the selected slot via its existing
set_depth_update_rate. No new state, owner, scheduler, dependency or framework.

Preserve closed server → setter clock → mode → original membership → lifetime →
period ordering. No camera intent returns NoCamera; ineligible modes return
UnsupportedMode. UnknownCamera(id) is only for IDs outside original pair_ids;
a removed, lost or invalid original target returns OwnerInvalid. Validate the
whole present pair, not just its target: pending IO preparation, epoch, session,
identity, metadata/index/cardinality, original set and captured ancestry. Reject
new/unowned/forged peers. Getter/setter failures are pure: no IO, demand query,
physics tick, publication, pruning, retirement, worker operation or reconstruction.
Do not call current_pair, require_running/prepared or capture/demand helpers.

Preserve healthy surviving originals before and after normal capture pruning.
A genuinely despawned nontarget may be skipped without removing its owner; the
removed target still fails. Keys, metadata, calibration, workers and peer cadence
remain unchanged by a successful selected-slot change. Preserve pending deadline,
phase, last attempt, in-flight acquisition stamp and sequence. Preserve pause,
inactive/no-demand/Busy and one-attempt-per-timestamp behavior. Same-owner worker
retirement retains overrides; loaded reset reconstruction restores authored rates.

Follow retained native Sensor::SetUpdateRate: negative setter requests become
zero without an authored ceiling; raw authored metadata remains unchanged. Keep
signed zero/NaN continuous, positive infinity's one-nanosecond period and atomic
invalid finite periods. Continuous NaN sampling does not erase a pending finite
deadline: retain M120's corrected NaN→infinity phase semantics.

## Regression source and independent oracles

Use unchanged examples/m69_two_depth_cameras.sdf: A=10Hz, B=20Hz. After initial
1ms acquisition, A changed at3ms to5Hz preserves100ms then300/500;50Hz preserves
100ms then120/140/160/180/200. B keeps50ms intervals. B changed at7ms to25Hz keeps
its50ms deadline then90/130/170, without changing A. Cover native nonfinite and
invalid atomicity, typed mode/clock/ID ordering, pure peer/ancestry repair,
no-demand admission, original removal versus unknown ID, surviving subsets,
in-flight ownership, retirement and loaded-reset reconstruction. Exercise both
existing separate and shared-session depth-pair construction. All old cases stay.

Two actual software-worker cases must check BOTH depth views, exact acquisition
stamps, independent sequences and complete Image/CameraInfo calibration. Retain
M69's independent three-box pixel-centre ray oracle for all4096 pixels at the
existing1e-4 tolerance: centers A1.8m/B2.8m, finite backdrop front5.9m covering ALL
pixels. Do not copy M6's +infinity-background assumption. Decode little-endian
f32 axial metres,64×64 R_FLOAT32/enum13,256-byte rows and16384 data bytes. Keep
raw authored R8G8B8 metadata; the depth kind selects depth output. Calibration
is fx=fy=32,cx=cy=32,zero skew/offsets,identity rectification,zero PlumbBob distortion.
No fake image/pose, new telemetry facade or old qualification replay.

Pinned Sensor.cc at gz-sensors8ddf4c17be8a434c51b51d5be7c866fb69aaa54f,
SHA2565fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2,
is the retained source basis for common setter semantics. No native replay needed
when all eight existing build inputs remain exact under maintained validation.

## Ownership and completion

Application lane owns application.rs, private validator/API docs, new private
M121 leaf and registration. Image lane owns new public application and actual
worker leaves. Root owns guides, current instructions/catalog, integration/census.
Independent reviewer examines the completed whole batch and native/fixture rules.
Finish implementation, regression source, docs and independent review; batch all
findings before one affected formatter and one consolidated mandatory cycle.
Preserve normal hooks, strict workspace/crate/changed-base coverage, local DATA,
exact hosted CI and official audit. Declarations are not observed passes.

Exclude RGB API widening, mixed/family/trigger rates, services/CLI, new Scene,
worker/renderer/protocol/schema/dependency/runtime/packaging framework, Ruby,
DART/MuJoCo, Fuel, cleanup and live-demo actions. Accepted76phases/202slices and
formal browser/owner-confirmed shutdown requirements remain unchanged.

## Completed implementation source; whole review pending

The two implementation lanes are complete. Twelve new renderer-only declarations
comprise five private application, five public application and two actual depth-
worker controls. Both existing constructors are covered. Existing test bodies,
native inputs and scalar/RGB-pair public method bodies remain unchanged. These
cases have not been compiled or observed. Whole review must close all findings
before one formatter; no M121 test/lint/build/native action has run.

## Completed source batch

Whole independent review and one Rust1.97.1 formatter are complete. Independent
equivalence review confirms whitespace and two optional commas only; application
code is unchanged by formatting. All731 existing test files and eight native
inputs remain exact. The12 new renderer-only cases remain uncompiled/unobserved.
No M121 product test, lint, build, commit or publication has run.

This original candidate retains its selection-time serial-adoption contract as
history. A separately reviewed D31 plan now selects one integrated M118–M121 rate
wave, with every control/gate retained and an actual fully qualified M117 parent.
That new candidate requires its own explicit contract and whole integration
review before checks; this source-completion record releases no execution.
