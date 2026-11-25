## Current M116 compiler and coverage correction

The third full normal failed after 4,497.041 seconds. Both primary test profiles
reported zero failed test rows, and the quiet Python aggregate passed 503 tests.
The package-only feature-disabled CLI check did not compile: its test listener
uses Zenoh's unstable `locators` API without declaring that test-only feature.
The isolated correction adds only that CLI development-dependency feature;
production dependencies, RGB selection and the lockfile remain unchanged.

The full run also failed Server changed-line coverage and camera-output region
coverage. Saved-report analysis includes every strict base: Server fails only
against its immediate parent; camera-output also misses changed-line coverage
against all 21 bases. Eleven meaningful private regression controls are written for
reachable endpoint, ancestry, manual-scene admission, reset and retirement paths.
Keep defensive branches, all thresholds, bases and existing assertions intact.
The Source roster retains all 31 prior Rust IDs and adds five headless-only Server
and six renderer-only camera cases: 42 unique IDs, 41 primary cases, seven shared,
and one genuine feature-disabled auxiliary. Required controls are 458 headless
and 380 renderer, with the unchanged 503 Python obligation. These are declarations,
not results for the new candidate. All code batches passed independent Source review;
the combined documentation, roster and physical census review is closing.

This successor is isolated over the genuine, fully Source-qualified M115 parent
`f71feacc`. All three failed M116 trees and original packets are retained. Finish
regression Source, documentation and independent review before one affected
formatter and one complete mandatory cycle with fresh resource admission. The
current correction has no check result or commit. Source qualification remains
separate from release acceptance; preserve Fuel and the no-expiry M77 demo.
Earlier checkpoints below are historical observations.

---

## Historical M116 first retry checkpoint

The first full hook stopped at Clippy after 32.559 seconds on a redundant
`&*saved.scoped_name` reference; tests and coverage were not reached. Its frozen
`c77ffa07` tree, partial packet and actual failure are retained. This isolated
successor removes only that redundant reference, preserving the exact comparison,
all 31 declarations and every gate. Complete independent review, then one
one-file formatter and one full mandatory retry; no retry result is claimed.
M115 has passed normal and independent local DATA; hosted run 45463564283 attempt 1
is in progress. M116 publication still requires parent official qualification
and its own full qualification. The earlier status observations below are historical.

---

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M116: opt-in triggered RGB capture

Selected budget: at most five working days including implementation, meaningful
regression Source, documentation, independent review and mandatory verification.
Implementation and the complete compiler/coverage correction Source are written;
independent review is closing. The composed candidate has 1,884 files, 31 changed
paths, nine new files, 20 Rust paths and 12 production Rust paths. This correction
changes only the CLI test dependency, three regression leaves and six guides/catalog
paths; all production Rust, old regression bodies, verifier and Cargo.lock retain
their exact frozen attempt-3 bytes. The genuine M115 parent remains unchanged.
All three failed cycles and original evidence are preserved. This candidate has
not run its formatter or checks; its final tree, commit and outcomes are unknown.
Acceptance is false.

## Dependency and staging

The genuine source parent is fully qualified M115 commit
`f71feacc73ddbd2bb8db9e4de5f373f7707056d2`, tree
`0679e9f8682454d7eac46ab321925325c07f768a`: its full normal, independent local
DATA, exact hosted run 45463564283 attempt 1 and independently audited originals
have passed. Its parent M114 `2419c923` is also fully Source qualified. Neither
is accepted or Main promoted, and no parent result qualifies M116.

Historical staging used isolated M114-based author worktrees with the then
unqualified M115 Source snapshot, supplying current lidar endpoint reservations.
Root subsequently bound the reviewed delta to the genuine M115 commit without
changing its Source or index. The current isolated fixture/check-completeness
candidate also has that true parent. Both earlier M116 failed trees remain
frozen; the new candidate inherits no result and must own a full normal, local
retained audit, exact hosted CI and original-artifact audit before qualification.
There is no standalone M114 verification or result transfer. Source work may
overlap independent evidence closeout under D31; Root still serializes heavy
operations and requires fresh resource admission. Formal browser/shutdown and
acceptance requirements remain.

## Closed feature and compatibility

One existing configured, world-local 64×64 RGB camera may opt into trigger-driven
acquisition. Reuse its calibrated projection, shapes, visibility selection,
Image/CameraInfo bytes, frame naming, upstream world Session and supervised
output worker. No new renderer, protocol, sensor schema, SDK, queue or executor.

Use an explicit new single-camera application constructor
`CameraServer::new_triggered_rgb_with_server_session`, with the same arguments as
`new_with_server_session`. Root exposes it through a default-false
`--camera-triggered-rgb` flag requiring the existing camera-worker option and
conflicting with mixed-pair/RGB-family selection. A camera-free/unconfigured world
keeps the existing absent-owner path: no trigger callback, token, reservation,
camera Session or worker. An admitted camera must be RGB and have SDF
`camera.triggered=true`; a periodic camera passed to this new mode is refused.
More than one live or loaded-original camera and triggered depth/pair/mixed/3–4
RGB family are refused before declaration. A removed original keeps its saved
identity and reset-key reservations; a replacement cannot silently take its role.
Existing constructors and nontriggered behavior retain their
current admission and errors. No automatic mode switch follows DOM mutation.

Preserve the current `CameraOutputConfig` fields and old call signatures. New crate-private
`CameraOutput::new_triggered_rgb` and `ScheduledCameraOutput::prepare_triggered_rgb`
paths take a separately prepared trigger key; they share the existing validation/request/pump kernels. Only the selected `CameraServer` constructor is a new public execution entry
point. Its read-only `camera_trigger_pending` observation can establish input
admission, but never capture or publication success. The legacy
paths do not acquire a callback or latch. Scene/snapshot admission uses explicit
`supports_triggered_rgb_camera_sensor`, `triggered_rgb_camera_calibrations` and
`extract_triggered_rgb_camera` paths, sharing unchanged calibration/geometry
logic. Existing `supports_camera_sensor`, `camera_calibrations` and
`extract_camera` retain their old trigger refusal.

The loader admits the selected RGB metadata through its existing producer guard;
this starts no renderer, callback or publisher. Execution remains exclusive to
the explicit new mode. The existing producer guard now admits precisely the selected triggered-RGB
metadata through the new helper. Legacy execution predicates and constructors
still refuse triggered input; only the explicit new mode executes it.
The retained `camera_metadata.rs` triggered-unsupported row therefore remains a
valid legacy-API negative, with its inputs, neighbors and assertions intact. Add
the **same input** as a positive through the selected RGB helper and as a
negative for selected triggered depth. Do not silently delete the old assertion.

## Naming, wire admission and reservations

Use `prepare_selected_camera`'s actual naming sequence. First normalize the
authored image topic, or its existing typed world/model/link/sensor `/image`
fallback, with `as_valid_topic`. Call this pre-remap value `image_native`.
For an empty SDF `trigger_topic`, compute
`as_valid_topic(image_native + "/trigger")`. This follows native CameraSensor's
use of its already-normalized Sensor topic; it is not M115's raw scan sibling
rule and must not be derived from the remapped/qualified image key.
The retained normalizer removes paired slashes rather than collapsing paths:
`image_native="/cam/"` produces fallback `/camtrigger`. Include this literal
control. An explicit nonempty trigger topic is passed unchanged to the normal
single-remap/qualification path, as native Subscribe does; do not silently
sanitize it as if it were the fallback. Invalid explicit topics are refused.

Apply `ServerOptions::topic_key` once to the selected trigger topic. An image
remap does not implicitly remap the trigger; a remap destination is neither
normalized nor remapped again. Preserve namespace/partition handling, concrete
non-wildcard keys and the existing 65,535-byte qualified-key bound. Never rewrite
the stored SDF metadata. Image and CameraInfo naming stay unchanged.

The trigger is a canonical `gz.msgs.Boolean` subscription, including its native
`MS` discovery role and exact type attachment. Accept every successfully decoded
Boolean, including `data=false`, an empty/default protobuf and bounded optional
header/unknown protobuf fields. This is an event, not a level or enable switch.
Check attachment and payload length before materializing bytes; payload length
must be at most `min(64, configured max_message_bytes)`. Malformed, wrong/missing
type and oversized samples do not latch, start a worker, change time, sequences
or an existing valid pending bit. Oversized data is never copied into an owned
queue. Keep only the one-bit result, not the message or header. No acknowledgement
service is introduced; a native publisher's local send success is not proof that
Rust accepted a trigger.

Pure whole-set preflight precedes opening world IO or declaring any of the three
camera endpoints. The image, info and trigger keys must be distinct and disjoint
from all current and loaded-original endpoint reservations, including removed or
pending-reset originals and the M115 lidar rate keys. Root adds a narrow read-only
Scene accessor `initial_camera_output_identities(&Simulation)`, returning an
iterator of `InitialCameraOutputIdentity` through `SceneResetError`: saved
ID/kind/scoped name, borrowed CameraSensor metadata and an owned typed default
image topic derived from the immutable saved parent chain. It must not consult a
repaired/live surrogate, mutate the blueprint or
expose `InitialScene` for modification. Missing initial state is distinguished
from a loaded scene with no camera, using the existing Scene error policy.

The new Server external-camera variant admits only that exact selected RGB ID
and complete validated metadata. It owns no camera worker or trigger callback.
Root's pure reservation checks must cover live and original keys even after
removal; the actual three-key writer reservation is atomic. Count writer capacity
by camera owners, not `held_key_count/2`, so a third key neither consumes a second
camera slot nor admits an extra owner. Preserve old two-key ownership semantics.

## Acquisition and lifetime policy

Use a callback and one pending bit inside the existing CameraOutput owner.
Callbacks perform only bounded type/decode/latch work on the existing upstream
Session. No physics access, rendering, sleeps, blocking sends or new scheduling
runtime belongs in the callback. Each constructor generation has independent
state tied to the exact bound sensor/ancestry, epoch, Session and reservation.

Any valid trigger sets the bit; a burst coalesces. Consume at most one bit on the
next **committed advancing** step at which the local owner is active, valid,
not retiring and has no acquisition in flight. Busy, paused, zero-dt and locally
inactive visits retain at most that one bit; repeated visits at the same
committed timestamp cannot start another capture. The existing local
`set_active(false)` administration gate remains authoritative. If it requires
worker retirement, that separate retirement clears pending trigger state.

At an otherwise eligible step, consume the bit even if there is no image/info
demand: return the existing no-demand outcome without a worker or output. With
info-only demand, retain existing info-only publication and no-worker behavior.
With image demand, perform the existing request/pump sequence; `FrameReady` is
not `ImagePublished`. The stamp is the actual acquisition step, and paired info
uses that same stamp. Pumping can finish an admitted frame while paused; it never
admits a new trigger capture. A consumed attempt is not replayed after an error.

Use the existing forced `SensorSchedule::take_sample(now, true)` semantics:
triggered attempts bypass the authored periodic deadline and do not advance its
phase. No-trigger visits acquire/publish nothing. Periodic owners remain exact.
This is a deliberately bounded asynchronous application policy, **not native
Manager timing equivalence**: native Sensor consumes its latch before rate,
active and virtual Update checks, and native force bypasses active. Our busy,
paused and local-inactive deferral preserves this application's safety contract.

Fault, owner/ancestry/DOM drift, Session closure, reset, removal, terminal owner
retirement and Drop disable the callback generation and clear pending/buffered work before it
could publish. Loaded reset reconstructs fresh authored trigger configuration;
time/epoch reset cannot replay an old trigger or frame. Retain the three-key
reservation until old callback captures are quiescent. Reuse the existing
active-generation/Arc-capture witness pattern (undeclaration alone is not
quiescence); a reservation held by the callback capture lifetime can enforce
this without a new waiting runtime. Worker-only retirement remains reusable: it clears pending and buffered work
without disabling the valid subscription; a subsequent fresh event may lazily
start a new worker. Repaired metadata never revives a terminally retired generation. Session/worker teardown remains outside the physics step, and this
owner must never close the shared Server Session.

## Exclusive Source leases and integration seams

Root assigns these file leases before implementation; no two authors edit the
same file. The new paths below contain reviewed regression Source, not claims of
executed passes.

* Scene/snapshot lane: `crates/gz-sim-scene/src/lib.rs` (narrow selected helper and
  exports), `crates/gz-sim-scene/src/initial.rs` (read-only original-camera DTO),
  `crates/gz-sim-scene/src/producer_guard.rs` (one selected-helper OR for
  metadata load admission, without renderer, callback or publisher activation),
  `crates/gz-render-scene/src/lib.rs` (explicit selected extraction/calibration),
  new `crates/gz-sim-scene/tests/m116_triggered_camera.rs` and
  `crates/gz-render-scene/tests/m116_triggered_camera.rs`. Existing metadata tests
  are reference-only unless Root separately leases a precise disposition.
* Camera-owner lane: `crates/gz-camera-output/src/lib.rs`, `src/scheduled.rs`,
  `src/application.rs`; new `crates/gz-camera-output/tests/triggered_rgb.rs` and
  `tests/private/m116_triggered_rgb.rs`, with attachment only in its leased files.
  Own all callback/reservation/request/reset changes together.
* Root integration: `crates/gz-sim-server/src/lib.rs`, `src/triggered_camera.rs`,
  `src/world_io.rs` and `tests/private/triggered_camera.rs` (pure all-family
  live/original checks, explicit external mode and once-held three-key
  reservations, including an absent original). The existing World IO owns only
  this name reservation; it declares no camera IO. CLI is a separate delegated
  lease: `crates/gz-sim-cli/src/live.rs`, `src/main.rs` and
  `tests/private/triggered_rgb_cli.rs`;
  `crates/gz-render-worker/tests/m116_triggered_rgb.rs` plus a single optional
  trigger mode in existing `tests/fixtures/camera_subscriber.cc`. Reuse the
  registered `camera` native client; keep every old C++ mode/body unchanged.
  Root owns canonical guides/catalog updates after actual Source census.

No worker/client/protocol production files, protobuf schemas, transport runtime,
SDK/provider manifests, physics, lidar implementation, Fuel or demo files are
leased. Any newly necessary path or incompatible API is a batched Source finding
before edits, not implicit scope expansion.

## Meaningful acceptance and final gates

Cover same-input selected/legacy/depth admission; exact fallback versus explicit
topic normalization, one-hop remaps and all live/original key collisions with
atomic repair; zero-camera allocation absence; true/false/default Boolean,
bounded header, malformed/wrong-type/oversize and burst coalescing; no-trigger
quiet windows; busy/paused/inactive pending behavior; no-demand and info-only
laziness; pre-deadline captures at independent simulation timestamps and unchanged
schedule phase; reset/removal/forged identity/ancestry/metadata/epoch/Session
retirement, held-callback key reuse and fresh-generation recovery.

At least one real software-rendered control must observe meaningful RGB pixels
and canonical Image/CameraInfo calibration, frame ID, sequence and identical
acquisition stamps for repeated early triggers, then prove no new admission or buffered publication in a
quiet advancing window by checking both requested and pumped outcomes. Native
callbacks establish the two observed image/info pairs; the producer-side quiet
closure supplies the negative-output witness before those callbacks retire. Drive every relevant owner through publication after
readiness. A bounded actual C++ Boolean publisher plus Image/CameraInfo observer
proves wire interoperability; explicit synchronization proves Rust acquisition,
not a local `SENT` line. Retain existing worker isolation, packet/output caps,
timeouts and owned kill/reap cleanup; do not widen them to mask a failure. Native
Sensor runtime/installed binary equivalence is not claimed.

Finish the complete Source/regressions/docs batch and independent review, batch
all findings, then one affected formatter and consolidated full final staged
hook. All earlier checks stay unchanged and the genuine feature-disabled proof is added. Preserve every retained test and strict greater-than-95% crate/workspace
line/region and changed-executable gate. Derive the exact strict base list from
the qualified M115 parent plus its genuine commit (future 21-base obligation,
never a guessed commit). Require both maintained profiles, Python/native/finite/
RGB obligations, independent local retained DATA with four once-LAST RAW
comparisons, exact review publication, hosted CI and original-artifact audit.
Resource admission uses fresh Root observations; no earlier budget or cleanup
scope is reused as a fit guarantee. No M116 case/pass totals are forecast.
Accepted 76 phases/202 slices and M77 formal browser/shutdown gates remain intact;
the persistent demo and Fuel are untouched.

## Retained Source attribution

Camera API inspection used the frozen M114/2419 source above. Native reference
repositories are workspace siblings; all hashes below identify retained source. Its Scene `lib.rs` rejects triggered metadata at line 249;
`initial.rs` stores immutable cameras but has no public camera-identity getter;
camera-output `scheduled.rs` has periodic gating at 140/161 and explicitly
excludes triggering. `application.rs` prepares normalized image names before
`topic_key`; render-scene validates the legacy Scene gate in calibration and
extraction. These are inspected Source seams, not executed M116 results.

Native `gz-sensors` commit
`8ddf4c17be8a434c51b51d5be7c866fb69aaa54f`:

* `gz-sensors/src/Sensor.cc`, SHA-256
  `5fb2ea0aaa27b960c463c82de3074ad0bb221341454fb999946eca9f5afff2a2`,
  20,042 bytes, mode 0664: Update 489–552; OnTrigger 660–663.
* `gz-sensors/src/CameraSensor.cc`, SHA-256
  `1cd5bb523fe1c2434501c70df262f5841d973b807a7ac44ca80f788da81ca50a`,
  26,590 bytes, mode 0664: triggered load/fallback 341–349.

Native Subscribe remaps once then qualifies, without fallback normalization:
`gz-transport/include/gz/transport/detail/Node.hh`,
commit `41913b9dfc3dbce33ac5464ddcb427cc82450f26`, SHA-256
`52bd1522d025338ed26ab26684f020f892c003facd7ef7960928115de8a37ab1`,
23,661 bytes, mode 0664, SubscribeImpl 141 onward. Existing Rust
`ServerOptions::topic_key` supplies the matching bounded single-remap contract.
Source attribution does not establish installed native binary equivalence.

## Reviewed regression Source

The composed Source keeps all 31 earlier Rust IDs and adds 11 private controls:
five headless-only Server cases and six renderer-only camera cases. There are
42 unique declarations: 41 primary cases (18 headless, 30 renderer, seven shared)
and one genuine feature-disabled auxiliary; 13 public and 29 private. Required
retained controls are H458/R380 with all 21 strict bases. The unchanged Python
obligation is 503 methods. These are declarations, not results for this candidate.

Server controls exercise explicit/default/invalid endpoint policy, a genuine
registered bare hierarchy, pending-removal refusal and repair, ancestry kind/name
and two-node-cycle faults, an original retaining its ID while losing CameraSensor,
and exact constructor refusal before IO. Camera controls exercise manual selected
admission and literal topics, loaded-role refusals and repair, real reset failures
and healthy twins, family identity after reset, absent/multiple selected preparation,
and actual Session closure with a pending latch and retained callback leases.
Defensive branches and concurrent race guards remain intact; no coverage pass is
forecast from Source inspection or saved-report arithmetic.

The feature-disabled case is excluded from both RGB-enabled primary profiles.
Its separate package-only no-default-features invocation uses the existing
ordinary target and bounded process helper, with no extra coverage profile or
RAW group. Cargo must identify the actual CLI test artifact with empty features;
the exact requested test must execute once and pass. The CLI's test-only Zenoh
dependency explicitly declares unstable, matching the existing Server test
listener dependency. Production dependencies, RGB selection and Cargo.lock are
unchanged. A pure validator checks raw output, exit, Cargo artifact, toolchain
and all nine Source hashes, including the changed CLI manifest.

The profile index names evidence.json, tests.stdout and tests.stderr; retention
and independent readers reject missing, changed or invalid proof. Source leases
cover scripts/verify.py, tests/test_profile_gate.py and
tests/test_selected_native_gate.py; their prior completeness controls remain
unchanged. Complete the remaining independent review and physical census before
one three-file formatter and one full mandatory normal cycle. No readiness,
partial test pass or parent qualification implies release acceptance.
