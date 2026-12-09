# Current candidate scope: Main 8e2da06e and IMU demand callback witness

The current isolated candidate starts at official Main
`8e2da06e0872998640a4e7f24c06c00dbe04959d`, direct child of `c53898c2`.
It retains the exact 277-path C15 retirement/correction delta while preserving
all twenty-four disjoint newer Main paths and every other nonowned Main byte
and mode. The optional Python delivery remains excluded and separately queued.

C15 passed its full local normal, independent retained DATA and checked review
publication. Its exact hosted renderer run 48178229195 then failed one case:
`real_wire_custom_world_packets_keep_motion_noise_demand_pause_reset_and_removal`
at the requirement for an actual full due interval without acquisition. The
retained log does not prove the transport's underlying scheduling cause. Core
and the whole run remain unobserved at this Source checkpoint. Frozen C15 and
all earlier failures and passes remain separate, immutable history.

## Fixture-local retirement contract

The previous client undeclaration returned before any sender-side callback
receipt was required. The following sixteen synchronous ten-millisecond
simulation windows had no packet drain or wall-clock handshake. Prior lifecycle
history work repaired exact packet/sample lookup; it did not acknowledge demand
retirement.

Only the first drop before that absence check now retains one temporary
publisher on the actual sending session and exact IMU route. It sends no data.
Its listener must deliver a positive callback with a matching routing snapshot
before client undeclaration, then a newer negative callback with a negative
snapshot. Both phases share one five-second readiness deadline. Initial or
stale negative receipts, callback/snapshot disagreement, closed sessions,
expired time and more than 64 callbacks fail closed. Callback waiting uses the
remaining deadline; snapshot convergence yields without a fixed sleep or any
simulation update.

This is a receipt from the fixture's own listener, not proof that the production
IMU listener's independent callback has completed or run in a particular order.
The unchanged sixteen ten-millisecond full-due windows and twenty-millisecond
hold remain the authoritative acquisition and queue-counter oracle. No packet
is discarded, no acquisition history is evicted, and no numeric, Clock, packet,
FIFO, reset/removal, timeout or wire assertion is relaxed. Other unwatch sites
and the three other IMU/AirSpeed fixture helpers are unchanged.

The local pure control rejects missing/stale/wrong-state/snapshot-only/expired
receipts and callback overflow. The local live control uses the actual Server
session and real subscriber, observes positive then newer negative callbacks,
and checks that the handshake leaves elapsed time, epoch, held sample and
queued acquisition count unchanged with all sessions still open. It publishes
no synthetic packet and performs no Server update. These are new Source
declarations, not observed passing results.

At this Source checkpoint, no new tests or lint have run. Whole Source review
and batched fixes must precede one consolidated full normal and strict gates,
independent retained DATA, exact hosted/official proof and fresh Main/nonforced
merge guards. Later qualification is recorded separately; older proofs never
transfer to this Source and no C++ cancellation receives pass credit.

# Historical C15 and earlier scope checkpoints — unchanged below

# Current candidate scope: C++ retirement on Main c538

The current isolated integration starts at official Main
`c53898c21a802bb2ce0c0ee33b03a3118e0534f5`, direct child of `c572ad7`.
Root applied the exact 274-path C++ retirement and wire-fixture delta through
frozen C13 tree `619767e6` without conflicts. The thirty-seven newer Main
physics, example and measurement paths are disjoint; retain their exact bytes
and modes along with all other nonowned Main work. Frozen C13 is unchanged.

Only code is reused. C13 full verification was never invoked, and older local,
DATA or hosted results do not qualify this integration. Whole Source/custody
review, one consolidated full normal with strict gates, independent retained
DATA, exact hosted/official evidence and fresh Main/nonforced merge checks
remain mandatory. No tests or runtime result are claimed here. The optional
Python feature is excluded and separately queued; no cancelled C++ obligation
receives pass credit. The finite wire contract and all retained Rust, golden,
GPU, Fuel and persistent-demo obligations below remain in force.

# Historical C13 camera-fixture checkpoint — unchanged below

# Current candidate scope: camera listener fixture correction

This successor starts at checked review `b6e302b9`, retaining its complete C++
retirement and the nonowned Main `c572ad7` physics, GPU and Fuel work. That
predecessor's full local hook and independent retained audit passed, but hosted
renderer job 147481585640 in run 48067593656 failed one camera fixture. The CLI reported
`127.0.0.1:39212` already in use before the fixture timed out waiting for its
first Clock. The log does not identify the occupying socket. The earlier IMU
case passed; Core and the whole-run conclusion remain unobserved here.

The bounded correction concerns test listener-port isolation, not a demonstrated
production transport defect. It reserves three distinct ports outside the actual
private namespace's automatic port range, without changing sysctls, upstream
Zenoh, deadlines or wire/lifecycle assertions. See
[the fixture contract](CAMERA_LISTENER_PORT_FIXTURE.md) for its controls and
limits. Implementation, regressions and documentation require complete Source
review before one final verification cycle. The predecessor's local passes and
public review ref do not grant hosted, Main or release acceptance to this tree.

# Historical checkpoint: C++ retirement on Main c572ad7

This isolated candidate starts at official Main
c572ad726a175c4ab0ff088bf8c734b3b0da563f and applies only the reviewed retirement
and lifecycle-witness delta from Main 738 through checked 4709558. All twenty-one
new Main paths, including lateral ankle support, return/load-transfer behavior,
examples and retained measurements, remain byte/mode exact. All prior nonowned
Main physics, GPU and Fuel work is preserved.

The optional Python feature from f687 remains separately queued and is not
introduced. The old 4709558 local normal and independent DATA passes qualify only
that exact older Source; its ancestry does not qualify this integration. Complete
Source review, one consolidated full normal, strict retained DATA, exact hosted CI
and official evidence must precede a fresh guarded Main fast-forward. At this Source
checkpoint, no checks have run for this integration; later actual qualification is
recorded separately. Earlier scope and outcomes below remain historical where
superseded; none grants current acceptance.

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Wire interoperability

The owner selected wire-protocol interoperability on 2026-12-05 and cancelled
C++ interoperability completely. The supported boundary is the configured
message/service contract across the existing transport. It does not include
Gazebo C++ headers, class layouts, plugin ABI, C++ API equivalence, a client SDK,
or executing a native C++ peer as a qualification prerequisite. Cancelled
C++-specific obligations are retired scope, not completed tests. Their original
fixtures, provenance and actual failures remain historical records in frozen
originals and Git history. The owner expanded D34 to remove all C++ code and
dedicated C++ infrastructure from the owned candidate, including unsupported
entry-point tombstones. Remove C++ peers, probes, fixture generators and the
dedicated build, provisioning, capture and executable benchmark paths; do not
retain them as callable historical alternatives. Captured binary/JSON/text
goldens, attribution, existing wire schemas and recorded results remain intact.

This document describes the finite contract to retain while that retirement is
implemented and reviewed. The wire-only candidate is Source under preparation;
this document is not evidence of a passing run, release or acceptance. Earlier
local or hosted outcomes qualify only their exact source and selected scope.

## Selected protocol surface

A client written in any language must implement the selected schema, endpoint
and transport semantics. Language choice does not grant compatibility. The
baseline world endpoints below use the generated Gazebo protobuf messages:

| Logical endpoint | Interaction | Schema/type identity |
| --- | --- | --- |
| `/world/{world}/clock` | Publication | `gz.msgs.Clock` |
| `/world/{world}/pose/info` | Publication | `gz.msgs.Pose_V` |
| `/world/{world}/control` | Request/reply | `gz.msgs.WorldControl` → `gz.msgs.Boolean` |
| `/world/{world}/remove` and `/world/{world}/remove/blocking` | Request/reply | `gz.msgs.Entity` → `gz.msgs.Boolean` |
| `/model/{model}/joint/{joint}/cmd_force` for a loaded supported controller | Subscription | `gz.msgs.Double` |

These names do not promise every field or every Gazebo endpoint: the loaded
configuration, supported capability guide and retained endpoint controls define
the admitted operations and values. Configured sensors, controller and command
families retain their existing schema/type names and finite admission in their
own capability guides. This decision neither enables an unsupported family nor
claims all Gazebo versions, discovery environments or language bindings.

`crates/gz-sim-server/src/options.rs::qualified_name` remains the key-mapping
source: partition and namespace normalization, absolute versus relative topic
handling and configured remapping precede the qualified `@{partition}@{path}`
key. A nonempty partition is normalized with its leading slash; an empty one
produces `@@/...`. Empty topics, forbidden names and overlong qualified keys
remain refused. Do not replace these keys with a new namespace or hide a
mapping difference through normalization in a comparison.

Existing configured discovery metadata is also wire data. Preserve the typed
publication/subscription/service liveliness token format, including message
full names and request/response pairs, wherever that profile is admitted. The
current native-format presence helper requires a nonempty partition; accepting
an empty canonical data key does not establish empty-partition discovery
compatibility. Retiring a C++ client does not authorize changing these bytes or
loosening the configured discovery-domain admission.

## Encoding and observable behavior

Payloads use the retained protobuf field numbers, scalar/message encodings,
units, frame conventions and schema type identities. Preserve the actual
transport encoding/metadata emitted by each endpoint; do not invent an encoding
label or a private envelope. Unknown protobuf fields follow the existing
schema/decoder behavior, not a new blanket refusal. Existing malformed-message,
size, nonfinite-value, invalid-key, unsupported-operation and identity checks
remain required where declared for that endpoint.

Publish/subscribe and request/reply keep their current admission, queue limits,
loss/rejection counters, response types, acknowledgement meaning and ordering
where specified. Service discovery or a matching subscriber is not proof that a
sender or callback has completed readiness. A mutating request must not be
retried merely to conceal an initial readiness or delivery failure. The selected
endpoint's actual readiness and lifecycle controls must still be demonstrated.

Keep simulation timestamps, pause behavior, requested step counts and configured
cadence. A matching type name or decoded payload alone does not establish rate,
physical value, loss or lifecycle correctness. Preserve reset generations,
retirement, stale-work refusal, owned callback/channel shutdown and actual child
reaping where a process is part of the supported product. There is no added
promise of global async thread disappearance or finite library shutdown. The
persistent interactive demo still requires owner confirmation to stop or restart.

The simulator uses unmodified upstream Rust Zenoh directly. This scope introduces
no transport wrapper, custom protocol, framework, router replacement or upstream
Zenoh patch. It does not remove ordinary system-library or package provenance
requirements for dependencies the retained Rust product actually uses.

## Qualification and exclusions

Retained behavior and wire tests must use independently meaningful protobuf
bytes/type identities, canonical keys and actual pub/sub or request/reply across
the configured transport. Keep positive exchange and negative admission controls,
real values, cadence, reset/loss/lease/fault ownership and lifecycle assertions.
A language-specific API test, mocked delivery, missing peer or unrun case is not
wire qualification. C++ peer, compiler, SDK, header and ABI checks are no longer
required proofs; do not replace their removed count with a fabricated wire pass.

The ledger must identify cancelled C++-specific work separately from retained
language-neutral behavior and record each owned source/infrastructure removal.
Frozen original fixture source, old binary/provenance records and recorded hashes
may explain semantics without keeping executable C++ code in this candidate.
Source-hash controls can bind those exact historical identities while retaining
all golden-byte, source-pin, numeric and wire assertions; they must not recreate
a compiler, source mount or native client requirement.
No failed historical run becomes successful through this scope decision. The
exact `f6877006` local normal and retained DATA passed, while its hosted attempt
failed both verification jobs; the wire-only successor must obtain its own
applicable proof after the complete retirement batch is independently reviewed.

Rust formatting/Clippy, retained unit/integration and physical oracles, strict
production line/region and changed-line coverage, required headless/renderer
profiles, staged custody, exact hosted checks, retained official audit and
applicable package/install/lifecycle proof remain required. Their inventories
must reflect the reviewed retirement; no C++ SDK/native-process requirement may
be smuggled back through a generic inherited gate. Unrelated Rust items named
native, C FFI/fault controls, protoc/schema inputs and actual system-library
provenance remain where required by retained behavior. This is a scope cancellation,
not permission to skip remaining checks or loosen their thresholds.

The queued optional empty-world Python API has a separate CPython/PyO3
contract and is not part of this C++-only Main integration. Its interpreter ABI,
installed module provenance and lifecycle obligations are not current merge gates. Broader Contact/weld,
M77/browser and other retained migration obligations stay separate. Set up the
owner-queued bounded 1.0 milestone only after the current delivery is complete.


## Discovery process and node identifiers

The shared wire fixture preserves the existing `uuid::Uuid::parse_str` process
acceptance predicate and additionally accepts a public `zenoh::session::ZenohId`
only when parsing and displaying it returns the original string. These are the
two actual producer domains, not interchangeable encodings to rewrite: WorldIO
uses UUIDs, while force, wrench, rate and camera declarations can use the owned
session's Zenoh ID. Pinned Zenoh 1.8.0 delegates its ID display to uhlc 0.8.2's
nonzero, unpadded lowercase hexadecimal representation, which may have fewer
than 32 digits. No process ID is padded, replaced or forced in a live session.

The added canonical Zenoh branch does not impose its lowercase, leading-zero
or nonzero rules on UUID spellings already accepted by the original parser.
Node identifiers still use the original UUID parser and the two node segments
must remain equal. The exact 13-field layout, partition and topic mapping,
MP/MS/SS roles, type names, record bounds and lifecycle predicates are unchanged.
This clarifies fixture validation of existing bytes; it changes no producer,
transport, protocol, timeout or supported endpoint surface.


## Historical port inventory and current wire selection

The original `planning/local-physics-cases.json`, its pinned hash and the full
1,087-case integration evidence remain unchanged. The existing two distributed
case dispositions still yield the historical 1,085-case local inventory. D34
then applies a separate closed current selection: three exact wire-ID renames
and five qualified C++-only cancellations yield 1,080 current port cases. These
are harness occurrences: the cancelled foreign-clock driver is one physical
body, while the two cancelled SDK metadata bodies each appeared in two harnesses
(five qualified occurrences, three physical bodies). No cancellation is a pass.

The current overlay binds each old qualified identity exactly once, refuses
collisions and duplicate selectors, checks the three replacement definitions in
their exact Source leaves, and refuses returned retired definitions. It never
discovers a smaller roster by filtering missing names. The Light pose and both
force/queue wire cases remain mandatory under their current names. Every other
port case, the 62 additional local cases, pressure courses, GPU controls and all
physics/wire assertions remain required as before.

The existing accounting keys retain `full_integration_registered=1087` for the
historical full proof; `historical_local_registered_passed=1085` explicitly names
its historical local projection. `local_registered_passed=1080` describes the
current port proof and is emitted only after the exact current registered runs.
Accounting records all three renames and five qualified cancellations and states
that cancelled work is not passed. Retention rechecks every selected identity,
complete success summary, bound stdout and the exact accounting record.

C6's actual normal remains failed: both pressure courses passed in each profile,
but renderer registration requested obsolete IDs and rejected the native
harness's one-case summary. The final LLVM mismatch warning remains preserved
with cause unknown. This selection correction changes no product physics, test
assertion, timeout or quality threshold, and supplies no predicted execution,
coverage or acceptance result.


## First-packet sample-history witness

A new isolated test-fixture correction over frozen `27a10af` records the actual
held entry sample before the first advance in CUSTOM/world IMU, named-reference
IMU, world-heading IMU and wind-relative AirSpeed priming. The sensor sample is
last-value storage: a due advance can replace it while the real publication IO
owner still delivers its earlier packet. Matching/discovery alone is not a
queue-drain barrier. The fixture keeps that entry witness and subsequent distinct
(epoch, timestamp) observations in a bounded history, and associates the actual
first packet only with an exact recorded timestamp in the current entry epoch.
A truly unknown timestamp still fails; no bytes are invented or normalized.

The failed hosted run `47744233828` attempt 1 reported one actual failing CUSTOM
IMU case at the missing first-demand history lookup. Its paired reference case
passed and the renderer job succeeded. The log does not record the packet stamp,
configuration, lifecycle phase or actual scheduling, so this Source-permitted
entry-overwrite race is a bookkeeping premise defect, not a demonstrated Zenoh,
production sensor or physics cause. It was already present in the inherited
pre-wire fixture. All failed evidence remains unchanged; no corrected result is
predicted. LLVM profile warnings remain a separate unknown cause.

Three pure bookkeeping regressions cover entry A replaced by B while the first
packet identifies A, no entry followed by a newly acquired sample, and refusal
of an unknown timestamp or another epoch. They supply no wire, physics or runtime
pass credit. Actual packet canonical-byte, sequence/FIFO, demand, motion/noise,
orientation/covariance, pause/reset/removal, first-positive and later explicit
cutoff assertions remain. The existing 256-advance, 20 ms poll, five-second
phase deadlines and 8192-byte route limits remain unchanged; the history permits
only the entry witness plus those 256 advances. Failure context is limited to
phase, epochs, elapsed times, packet stamp/sequence and history count/range.
No production code, transport, timeout, tolerance or protocol changed.
