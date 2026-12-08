# Wire input publisher lifetime in the odometry fixtures

The five wrench and odometry wire cases retain the same three typed input
publishers from initial readiness until the peer is dropped. One-shot wrench,
persistent wrench and clear commands use those exact handles. Readiness,
reconnection, loaded reset, model removal and removal followed by loaded reset
observe matching and the Server's exact MS discovery records through those
handles. The fixture never substitutes a new publisher at a lifetime boundary.

This restores the witness lifetime in the historical client: its three input
publishers were declared before initial readiness and remained alive throughout
the command loop. It does not restore C++ API, ABI, SDK or process compatibility.
The supported interoperability contract remains the wire protocol.

The existing five regression cases are:

- `actual_wire_commands_drive_one_body_and_all_three_feedback_streams_through_lifecycle`
- `actual_wire_xyz_motion_and_three_odometry_streams_survive_loaded_reset_and_retirement`
- `actual_wire_noisy_two_and_three_streams_survive_motion_reset_and_retirement`
- `actual_wire_rotated_two_and_three_streams_survive_motion_reset_and_retirement`
- `actual_wire_translated_two_and_three_streams_survive_motion_reset_and_retirement`

Each case labels its boundaries `initial`, `reconnect`, `loaded-reset`, `removal`
and `removal-reset`. A matching failure records the phase, requested presence,
route, expected and observed matching, and remaining deadline. Discovery failures
retain the role, exact type, records and deadline context. The original shared
five-second boundary deadline, MS/MP type and key checks, message encoding,
attachments, counters, covariance and transform predicates, cadences, paused
state, reset identity and physical assertions remain required. No Server
progress, topology, production implementation, sleep or timeout is changed.

The preceding C3 normal failed these five cases at an input-lifetime check. Its
counter diagnostic remains failed because LLVM reported thirteen mismatched
functions. A separate standard-library read confirmed current retained bytes;
that did not turn the diagnostic or normal into a pass. Positive function rows
support a limited retirement-phase inference under primary LLVM 22.1.6 source
semantics, with the exact Rust fork mapping still unconfirmed. This fixture
correction addresses the independently demonstrated publisher-lifetime
difference. It does not establish an underlying Zenoh defect or predict a pass.

No verification has been run for this source batch. Independent source review,
the consolidated staged hook, coverage gates and hosted CI remain outstanding.


## Process-identity fixture correction

The subsequent C4 normal completed as a failure. The five lifecycle cases above
passed as substeps, but the isolated
`unread_wire_force_queue_is_discarded_when_subscriptions_restart` case rejected
a 30-digit process identifier at the shared discovery fixture's UUID-only
process guard. Its parent wrapper reported that same child failure. Those
substeps do not qualify the failed normal, and all original evidence remains.

The force producer intentionally uses `session.zid().to_string()` for its
process slot and a fresh UUID for its node. The shared fixture now retains the
original UUID process acceptance branch and adds only the public Zenoh-ID
parse/display round-trip branch described in WIRE_INTEROPERABILITY.md. Node,
layout, route, role, type, record cardinality and all existing five-second
lifetime boundaries remain unchanged. No production or transport code changes.

The one new pure regression,
`wire_discovery_process_identity_preserves_uuid_and_accepts_canonical_zenoh`,
retains hyphenated, simple, braced, URN, uppercase, nil and leading-zero UUID
controls. It derives short, 30-digit and 32-digit inputs from the actual public
Zenoh-ID formatter and rejects only inputs outside both accepted domains.
These are parser inputs, not fixed live-session IDs or synthetic wire packets.
Every existing case body and physical assertion remains exact. This batch has
not been verified; independent Source review and the consolidated qualification
gates remain required. It makes no claim of an upstream Zenoh defect or a
predicted pass.
