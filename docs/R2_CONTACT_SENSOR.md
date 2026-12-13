<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R2: bounded ContactSensor geometry publication

## Later source checkpoint

R2 was accepted within R2–R9 on Main `a2f7c607`, with the browser-based closeout
exception explicitly waived and unverified. The original bounded contract below
still describes the one-collision/one-sensor R2 slice. Current
[R10 development](R10_COMPOUND_CONTACTS.md) extends child attribution separately;
its code and new acceptance evidence do not inherit a passing result from R2.


This candidate adds one loaded contact sensor to Rapier f64. It is implementation
source awaiting independent review and consolidated qualification, not a passing
release or a change to the frozen 1.0 distribution.

The world has at most 128 collision-bearing links. Each link has exactly one
finite box, sphere, cylinder or capsule collision. Models are flat and unjointed.
The single sensor names exactly one collision directly owned by its parent link.
Missing names, default placeholders, repeated selectors, unsupported backends,
planes, meshes, compounds and joints are refused before scene construction.
Wrenches, force/torque sensing, multiple sensors, nested models and runtime sensor
creation are outside this slice. Their retained obligations are not cancelled.

The locked sdformat parser already supplies contact collision references and the
contact-specific topic. No parser upgrade, transport facade or solver is added.
The contact topic overrides the generated default; `__default_topic__` selects
`/world/W/model/M/link/L/sensor/S/contact`. The ordinary sensor envelope topic is
not the Contact system's override. Keys, partition/namespace remapping, `MP`
discovery and the `gz.msgs.Contacts` attachment use the existing server machinery.

Each acquired frame selects native, active Rapier manifold points with finite
nonpositive signed separation; positive-distance speculative points are omitted.
Depth is the negated native manifold separation, not a guessed distance or a
zero substitute. Positions are the midpoint of its two native surface anchors in
world coordinates. Rapier may recycle its native manifold geometry between full
narrow-phase updates; this reader neither refreshes nor advances it. Normals are
world-space unit vectors acting on collision1, the selected sensor collision.
Collision2 identifies the other collision; the world and both collisions carry
public identities and names. The server groups points by the other collision,
with paired position/normal/depth arrays. It sends no fabricated wrench fields.
Stream construction binds the full collision, world and topic metadata to the
immutable loaded blueprint before obtaining a publication lease. Current peers
and removed loaded originals retain their endpoint reservations across reset;
remapping cannot donate one family's key to another.
The whole sample has a hard 64-point bound; overflow faults rather than truncates.

Both Contacts and each Contact carry the acquisition simulation timestamp.
No invented sequence or frame header fields are added. Empty contact acquisitions
are retained locally but are not published, matching the reference Contact
system. Empty frames therefore cannot be used as loss acknowledgements.

The scene uses its existing nanosecond SampleSchedule: nonpositive rates sample
each advancing update, positive rates are phase aligned and missed periods are
not replayed. Paused updates do not acquire. Server subscriber interest gates
acquisition before any backend query; InterestPolicy::Always remains an explicit
local override. Disconnect clears held samples without consuming a sampling slot.
Reset restores original IDs, resets phase and clears samples and queued old-epoch
work. Removal retires the sensor callbacks, lease and publisher through existing
scene and world-IO ownership. There is no backend observation cache or lease.

The reference contracts inspected without executing C++ were external gz-sim
`9d9cd030e48242185855805a0d0a3729750a1173`,
`src/systems/contact/Contact.cc`, and gz-physics
`include/gz/physics/GetContacts.hh`. They establish the contact-specific topic
fallback, suppression of empty publication and world-space force-normal direction.
This is a finite wire admission, not complete native ContactSystem parity. The
historical multiple-selector/extra-data cases remain outside this slice; retained
Rust lifecycle, real Zenoh, numerical and schema checks remain required.

The regression source uses `crates/gz-sim-scene/tests/fixtures/r2_contact.sdf`:
a penetrating sphere above a finite static box. Physics tests check genuine depth,
opposite selected-side normals, deterministic read-only observation, speculation
and invalid bounds. Additional regression source checks complete four-point face
geometry and ordering on horizontal and vertical surfaces, exact capacity versus
overflow, unrelated identities, cylinder/capsule contacts, reset and recycled
native slots after removal. Live unbounded public planes and nonpublic ground
remain refused; a private native-anchor fault case checks error propagation
without solver advancement or repair. The face oracle transforms independently
authored dynamic corners by the reported post-step rotation and translation,
then matches all anchor midpoints bijectively at the existing tolerance. Exact
returned ordering is checked separately from geometric matching.
Scene tests cover demand, rate, pause, reset/restored identity,
removal, selector/topic rejection and terminal identity faults. Server tests use a
real Rust Zenoh subscriber, canonical type attachment and actual geometry; they
cover empty suppression, reset, pause, subscriber loss, direct/remapped peer and
removed-original endpoint conflicts, immutable identity drift and
weak lease retirement. No test or performance pass is claimed by this document.
