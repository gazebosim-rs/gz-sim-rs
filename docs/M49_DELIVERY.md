<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# M49: independent loaded altimeters

> **Historical delivery checkpoint:** The phase narrative below records its
> original Source and observations. Under expanded D34, its C++ source, peer/SDK
> provisioning and dedicated execution commands are retired historical context,
> not current instructions or newly passing checks. Keep captured data, hashes,
> values, assertions and recorded outcomes unchanged. Retained Rust/wire behavior
> and its required verification remain applicable under [the wire contract](WIRE_INTEROPERABILITY.md).


One bounded increment, at most five working days including independent review
and mandatory checks. Admit up to eight altimeters in an otherwise supported
loaded Rapier world. Each keeps its own initial reference, acquisition schedule,
noise stream, demand and canonical publication lifetime. Eight is this delivery's
explicit resource limit, not an upstream limit. No M49 execution or result is
claimed at selection. Complete contract review precedes implementation.

## Current M49 named-type fixture correction (2026-11-12)

The corrected fixture export and independent literal DATA both returned actual
Root zero. The exact named `NativeCase` alias replaces only the long `CASES`
type declaration; all five structs and the entire constant value body are
unchanged. All 441 inputs, 42 observed packets and 399 inputs without matching
packets remain bound to the same passed native DATA. No native capture, native
DATA audit, numerical assertion, packet byte, lint allowance or threshold changed.

The corrected fixture/provenance are integrated, with both old and new readers,
outputs and actual receipts retained. The first normal run remains failed at
Clippy; no M49 Rust test or coverage pass is claimed. Independent correction
review and the affected full normal retry remain required. Runtime consumers
and all formatted production Rust stay unchanged, so no formatter rerun is
selected. Earlier checkpoints below are historical records.

## Current M49 qualification failure and bounded correction (2026-11-12)

The first complete normal attempt stopped at Clippy after 182.222 seconds.
The generated reference fixture's five-part `CASES` tuple declaration triggered
`type_complexity`; product tests and coverage were not reached. Preserve failed
tree `b023aaa1`, its qualification ref, original method, logs, packet and actual
exit-one receipt. No native or literal DATA result is relabelled.

The available failure batch contains this one declaration issue. A reviewed
successor generator will give the same tuple a named `NativeCase` alias, and
the fixed-literal reader will admit exactly that declaration. All five record
structs, 441 inputs, 42 output values and canonical bytes remain unchanged.
This uses no lint allowance or threshold change. New export and literal DATA
outputs and actual exits are required before fixture replacement and one
affected full normal retry. No new native capture or native DATA audit is needed.

Earlier checkpoints below are retained historical records.

## Current original-system reference outcome (2026-11-12)

The corrected fresh capture returned actual Root zero in 24.204 seconds with
all 34 child stages successful. It recorded three modes, twelve configurations,
441 input rows and 42 received canonical packets, with 104 System calls attested
by the helper summary and pinned method. All 349 SDK identities and the two
separately pinned link providers stayed guarded. Independent retained native
DATA and fixed-literal DATA then passed with actual Root zero. The checked-in
fixture preserves all 441 inputs, 42 observed packets and 399 inputs without a
matching packet. The latter do not expose internal update, noise-draw or deadline
state. Scene numeric and Server exact-wire observed consumers are being completed
before one consolidated normal/strict coverage pass; no M49 Rust result is claimed.
See `planning/reference/m49-multiple-altimeters.json` for the pinned original
capture, generator, independent readers and actual Root receipts. Preserve
both earlier failed controllers and every original packet; none is relabelled
successful or merged into the fresh capture. The lifecycle correction retains
the removal marker through original System updates, then physically removes the
entity, with the unchanged five-second actual publisher-retirement assertion.

The earlier selection and failure checkpoints below are historical records.

## Preserved original reference failures

The first actual original-system capture controller failed after 17.648 seconds
at its strict mapped-provider inventory check. Helper compilation and the pair
child returned actual zero; eight/removal modes were not reached. This is not a
native or Rust qualification pass. Independent retained failure/map inspection
confirmed 339 unique mapped library paths and exactly two outside the existing
349-node SDK plus original plugin: libdw and libelf, both explicitly present in
the unchanged pinned linker recipe. No package update or wider cause is inferred.
Keep original method, source tree, packet, partial streams and failure receipt.
All 349 SDK guards remain; exact separately pinned link-provider inputs and one
reviewed correction batch precede any new Root release. No retry is automatic.

## Exact development basis and release boundary

The isolated checkout starts at clean local M48 commit
`a204d94bc377caa8fedb4d89a1114c3795de1b05`, tree
`02f99feefdebeee1900c0091befe6d32e5575636`, over M47 `f27a37fd`.
Its complete normal hook passed in 2084.470 seconds, followed by independent
retained local DATA: 1773 headless and 1057 renderer profile passes with overlap,
403 aggregate Python tests and 22 finite examples. All strict workspace,
per-crate and actual-parent coverage gates passed; changed Scene production
lines were 57/58 in each profile, not 100 percent. Four fresh raw comparisons
from 1809/390/36/33 inputs matched once. Native/literal DATA separately passed
44 configurations and 264 canonical packets. Preserve all three earlier actual
normal failures and their original trees, methods, logs and packets.

M1–M42 remain accepted at Main `73e03b9f`; M40 remains installed Latest.
M43–M48 are unaccepted. D31/D32 permits provisional local Source development;
actual accepted predecessor, exact hosted success, independent official DATA
and ordinary Main/readbacks still precede publication or acceptance. Changed
predecessor integration requires review and affected checks; no proof transfers
by label. No CI retry, snapshot probe/workaround, new eviction, SDK/backend build
or old accepted manual replay is released. The frozen M48 checkout stays exact.

## Closed behavior

Admit zero through eight sensors, each within the existing altimeter's direct-link
Rapier model, pose, metadata, schedule and Gaussian/quantized-noise domain. Keep
absent/single-sensor arithmetic, native offset-point velocity, initial world-Z
reference, canonical fields and old ideal/noise paths exact. No new sensor model,
geodesy, runtime setter, backend, transport, schema, dependency, package or viewer
feature is selected. The existing per-sensor loop and state remain the runtime
ownership boundary; there is no new registry or worker framework.

Require distinct effective endpoints after normalization, partitioning and
remapping. Shared altimeter topics are outside this increment. Validate the
entire candidate set's count, metadata, unique identity/name, entity ownership,
resolved endpoint uniqueness, cross-family occupied keys and prepared reset
bindings before any publisher lookup/reuse or declaration. Reject a ninth sensor,
aliases, duplicate identities, reserved-key collisions and all unsupported
per-sensor configurations atomically. Reset preparation must not insert and
declare one entry before validating later entries. Preserve existing weak-output,
bounded-queue, callback and session-failure rules.

Root adds one narrow read-only loader-blueprint identity query alongside the
existing metadata iterator. It exposes initial ID, kind, scoped name and borrowed
publication metadata, including removed original entities, without mutation or
IO. The additive query is `initial_altimeter_publications_with_identity(&Simulation)
-> Result<impl Iterator<Item = (u64, EntityKind, &str, &AltimeterPublication)>,
SceneResetError>`. Keep the old query/API available. This additive inspection seam is needed
for complete reset preflight; it is not a runtime configuration/control API.
The borrowed string is the original scoped entity name, not a newly synthesized
publication frame. Validate its correspondence as well as uniqueness.

Demand for one sensor must not advance another's deadline or consume its noise
draws. An individually disconnected sensor keeps Rust's existing sample-clearing
and no-deadline-advance policy. Healthy loaded reset restores all original IDs,
references, rates and seeded streams atomically. Terminal clock failure refuses
reset without mutation. Canonical removal of one loaded model retires only its
streams/leases; an unaffected owner continues. No sensor-bearing model cloning
or expansion of the editable-model API is admitted.

## Original-system boundary and new evidence

Pinned original Sim Altimeter stores a separate initial world-Z reference in
its entity-to-sensor map. Its connection wakeup is family-wide: if any connected
sensor needs an update, another individually disconnected due sensor may still
advance/draw when the system updates the map. Original removal also runs after
that early wakeup return. Preserve Rust's per-sensor policy without claiming
native equivalence for individual-disconnect or immediate/all-disconnected
removal timing. This distinction was found and resolved during contract review.

One fresh bounded original Altimeter System multiplicity campaign must observe
a primary pair and the eight-sensor boundary with separate initial references,
topics and rates, interleaved WorldPose/WorldLinearVelocity inputs, full canonical
headers/sequence/wire and real provider/process/transport completion. Cross-language
canonical comparisons cover all-connected intervals. Remove one entity while an
active connected peer continues; do not require native immediate removal with
all demand absent. Any captured individual-disconnect interval records the native
behavior as a disclosed divergence. This is system/component input evidence,
not a native Physics trajectory or native/Rust RNG-stream equality claim.

Reuse unchanged scalar, offset, zero-elapsed and noise evidence under the
existing identity checks. Do not replay their campaigns. No SDK or original
provider rebuild. Root independently reviews/releases one exact Source-bound
procedure and serially watches it; independent retained native/literal DATA
precedes observed fixtures. No placeholder or Rust-generated oracle.

## Controls and finite example

Convert the exact old second-altimeter refusal XML into a stronger real-motion
and healthy-reset positive, preserving neighboring refusals. Exercise two sensors
at different initial heights/offsets/rates and distinct topics, plus eight-sensor
admission and ninth-sensor atomic refusal. Test normalized/remapped aliases,
duplicate IDs/names, wrong kind/ownership, reserved keys, changed reset bindings
and late invalid entries before IO, including unchanged prior server state.

Use noiseless or explicitly deterministic-mean channels for geometry comparisons
at the actual acquisition pose/time. Check exact held samples and cadence.
Exercise stochastic channels separately using same-seed controls and actual
sample sequences, never equality to ideal pose. Real force/torque, independent
demand, disconnect/reconnect, pause/equal-time, healthy reset, one-owner removal,
last-owner retirement, terminal refusal and absent-family behavior are required.
The maintained C++ peer must receive actual canonical Altimeter packets with
per-topic time/frame/sequence and correct removal/reset ownership.

Add `examples/m49_multiple_altimeters.sdf`: one supported Rapier world with a
pair of explicitly named altimeters, distinct topics and rates. Preserve the
exact existing 22-example prefix and append one finite load/step command; that
command is not a canonical sensor or installation/browser proof. No preview
refresh is selected.

## Source leases and verification cadence

Light owns exactly:

- `crates/gz-sim-scene/src/altimeter.rs`
- `crates/gz-sim-scene/tests/private/altimeter.rs`
- `crates/gz-sim-scene/tests/multiple_altimeters.rs`
- `crates/gz-sim-scene/tests/private/multiple_altimeters_native.rs`

Messages owns exactly:

- `crates/gz-sim-server/src/altimeter.rs`
- `crates/gz-sim-server/tests/private/altimeter.rs`
- `crates/gz-sim-server/tests/multiple_altimeters.rs`
- `crates/gz-sim-server/tests/native_multiple_altimeters.cc`
- `crates/gz-sim-server/tests/native_multiple_altimeters_peer.cc`
- `crates/gz-sim-server/tests/private/multiple_altimeters_native.rs`

Root owns `crates/gz-sim-scene/src/initial.rs`, its existing private initial tests,
both Scene/Server `src/lib.rs` registration seams, `scripts/native-peer.py`,
`scripts/zenoh_peer.py`, `scripts/qualify-rapier-runtime.py`, `scripts/verify.py`,
`tests/test_rapier_runtime_coverage.py`, `tests/test_rapier_runtime_retention.py`,
`tests/test_selected_native_gate.py`, `tests/test_zenoh_peer.py`, the new example, AGENTS,
guides/planning/reference provenance and tracker. Root alone inserts independently
audited observed fixtures after actual native/literal DATA. SDF independently
reviews completed implementation, regression Source, guides and all procedures.
Authors edit isolated exact-parent lanes; Root integrates shared changes.

Finish the bounded implementation, meaningful regression Source, example and
guides; batch all independent review findings before a consolidated formatter
and one complete unchanged normal hook, strict workspace/per-crate/actual-parent
coverage and independent retained local DATA. Actual failures remain failed;
inspect all available failures and batch affected fixes before reruns. No
per-edit checks, weakened assertions/tolerances/gates or duplicate heavy jobs.
Local Source or test readiness does not establish publication or acceptance.

## Integrated observed controls (Source only)

The complete Source batch declares sixteen new Rust controls: six Scene public
controls, two initial-blueprint private controls and one observed numeric control;
four Server private controls, two public canonical controls and one captured-value
encoding control. The exact former second-altimeter refusal XML is strengthened
into a real-motion and healthy-reset positive; neighboring refusals stay present.
These are Source declarations, not measured test passes.

The numeric control is
`altimeter::multiple_altimeters_native_tests::actual_native_multiplicity_matches_all_42_scalar_readings_and_owner_references`;
it compares the unchanged scalar model against all 42 recorded readings at the
unchanged strict `<1e-9` bound using actual sensor WORLD-Z, reference and WORLD
point velocity. It reconstructs no link kinematics or Physics trajectory.
The Server control is
`altimeter::multiple_altimeters_native::actual_native_multiple_altimeters_keep_all_42_packets_and_headers_byte_exact`;
it feeds captured typed readings through the unchanged encoder and compares
all complete packets and standalone headers byte for byte. These two controls
have distinct obligations. Neither treats a missing packet as an internal
update result or claims native/Rust RNG or individual-demand equivalence.

Independent whole Source review of both integrated consumers, module hooks,
audited fixture closure, provenance and guides is clear. All 441 literal input
rows, 42 observed records and provenance bytes remain exact under `include!`.
One consolidated formatter and complete normal/strict coverage qualification
remain to run, followed by independent retained local DATA.
