<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R10: bounded compound contact attribution

R10 extends the accepted R2 contact geometry path from one collision to at most
two primitive collisions on each Rapier f64 link. This document selects the
implementation and its acceptance criteria; this combined Source has no passing
qualification result. The integration base is Main `9b0c0878b14b0c427efb580da921fc5935dd943d`.
It preserves the independently delivered Touchdown, sensed-terrain and restored-
sensor regressions. R10 production and regression code are unchanged from checked
commit `115f5558` on base `574f78e2`; that commit's normal/local DATA/exact hosted
CI evidence remains frozen and does not qualify this combined Source. Complete
whole independent Source review before one consolidated normal/strict, exact
hosted CI and independent local/official DATA cycle. Accepted R2–R9 remains at
`a2f7c607`, with its phase-only exception unchanged.

## Admitted input

Keep flat, unjointed models and finite box, sphere, cylinder and capsule geometry.
A contact world has one or two collision shapes per link, at most 128 collision
identities in total and at most two contact sensors. Each sensor explicitly names
one collision belonging directly to its parent link. Sensors retain independent
topics, sampling schedules and subscriber demand. The existing shared topic and
immutable blueprint reservations still apply. Missing/default names, multiple
selectors and unsupported inputs fail before construction.

Use the existing compound-link construction for finite local collision poses and
authored inertia. This slice adds no material, joint, mesh, self-collision,
backend, solver or transport contract. Contact-free worlds retain their existing
admission. Force/torque measurements and inferred wrench fields remain outside
this geometry-only scope.

## Attribution and acquisition

Native compound child indices correspond to authored collision order. Bind each
index to its immutable public collision identity; a body identity alone cannot
identify a compound child. Match both selected and counterpart collision IDs and
names, including when both contacting links have two children. Validate identity,
parent and part-index drift before querying the backend.

Compound observations must use native witnesses retaining their actual child
identity and transform. Solver manifold clustering may combine child manifolds;
such a combined manifold cannot establish a child identity. Apply each native
child pose and collider pose to its local surface anchor before computing the
world midpoint. Normals act on the selected collision; depth is the negated
finite, nonpositive native separation. No solver advance, repair, force estimate
or retained observation cache is permitted. Preserve the legacy primitive reader.

Select the sensor's child before enforcing the unchanged 64-point sample bound.
Overflow fails rather than truncating. Keep canonical `gz.msgs.Contacts`, public
world/collision identities, acquisition timestamps, paired geometry arrays and
empty-publication suppression. No protobuf schema or transport change is needed.

Subscriber demand gates acquisition. Paused updates do not sample; disconnect
clears held data without consuming a schedule slot. Reset restores original
identities and sampling phase and removes old-epoch work. Removal retires the
existing sensor callbacks, lease and publisher. No sensor means no installed
contact callbacks or backend observation resources.

## Required evidence

The complete code, meaningful regression source and documentation batch must
clear independent review before one consolidated final verification cycle.
Required controls cover:

- Native child identity, opposite selected-side normals, transformed anchors,
  actual depth, deterministic read-only observation and counterpart child IDs.
- Both child selectors, two independent sensors, demand/rate behavior, paused
  stability, reset/restored identity, removal and recycled native slots.
- Rejection of more than two children/sensors, unsupported geometry/backends,
  invalid selectors/indices, identity drift and exact point/identity bounds.
- Real upstream Zenoh subscribers, canonical attachments and decoded messages,
  independent stream demand, endpoint conflicts and publisher retirement.

The authored regression batch is mapped to the existing test harnesses:

| Source | R10 controls |
| --- | --- |
| `gz-physics-rapier/tests/contact_geometry_parts.rs` | Five real native cases: child selection/clustering/bounds, transformed anchors, primitive equivalence/speculation, removal/reset and unsupported counts. |
| `gz-physics-rapier/tests/private/contact_geometry.rs` | Ten added native-boundary cases: raw clustering authority, invalid frames/leaves, generation/sleep/topology preservation, exact child-pose headers and separately collected capsule/cylinder raw-record oracles with independent leaf dimensions, axes and support bounds; public ownership, zero/multiple collider membership, stale child indices, invalid shape domains and the primitive solver-selected subset. |
| `gz-sim-scene/tests/private/contact_sensor.rs` | Ten added cases: all primitive children/counterparts, independent schedules/lifecycle, immutable drift, exact admission bounds, offset part zero and ghost native bodies after direct despawn; counterfeit runtime collisions, missing identity/blueprint, missing/foreign physics owners and propagated native admission failure. |
| `gz-sim-server/tests/private/contact_compound.rs` | Four real wire cases: two-stream geometry/cadence/reset, metadata/owner refusals, demand/empty suppression and endpoint conflicts. |

Rounded compound controls compare every finite touching native raw witness one-to-one,
including its actual depth and normal; they do not assume all generic GJK/EPA
witnesses equal the ideal deepest penetration or a coordinate-axis normal.
Independent pre-step leaf shape, authored-frame, support and AABB checks retain
the existing `1e-12` geometric tolerance. Existing standalone capsule/cylinder
solver-selected contact tests and analytic box/sphere controls stay unchanged.

Wire setup checks data matching and liveliness separately. Standard Zenoh
history receipts for both Contacts publishers share the original five-second
setup budget; the original one-second discovery query still checks exactly two
canonical topic/type identities. Receipt of discovery metadata does not stand
in for any geometry, cadence or lifecycle assertion.

The retained wrench/odometry regression paces each update through a fresh valid
same-session Clock callback and the server's cumulative queued-Clock count,
including paused updates with equal timestamps. A shared five-second phase
budget covers queue progress and the three exact GT packet drains. Clock
progress is not a cross-publisher delivery acknowledgment; every expected GT
callback remains mandatory. Expired-boundary and invalid-Clock controls retain
strict failure and mutex usability. Publisher QoS, production queue bounds and
single-send command semantics stay unchanged.

The retained canonical-wrench reset regression also observes replacement MS
discovery identities for all three input routes. Each route must have one new
node identity with the same process/type, with its old token absent. Discovery
and matching share the original five-second readiness budget, with expired and
late-success vetoes. These are route-generation preconditions, not command or
callback receipts; the original single sends, admission counters and numerical
reset/shutdown assertions remain mandatory. The observed missing command’s
actual cause is unknown.

These are Source mappings, not recorded passing results. Existing R2 assertions
remain in their original harnesses. First-frame anchor oracles transform authored
surface points through the actual post-step body pose; later cadence controls
observe sample timestamps and retain empty-publication suppression rather than
assuming a dynamic contact persists.

Retain the mandatory normal staged hook, strict workspace/per-crate/changed-line
coverage, exact hosted CI and independent local/official retained-data audits.
Earlier R2–R9 evidence identifies the base; it does not qualify these changes.
The owner's R2–R9 browser closeout exception applies only to that closed phase.
Preserve its four failed/incomplete attempts and all other original evidence.
R10 requires actual native and wire application behavior; it changes no viewer
or binary distribution profile. Leave the persistent manual demo running.
