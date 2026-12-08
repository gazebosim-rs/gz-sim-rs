# Current Main integration checkpoint

This Source checkpoint ports the reviewed retirement and lifecycle-witness
implementation from 4709558 onto official Main
c572ad726a175c4ab0ff088bf8c734b3b0da563f. The four fixtures, shared 257-witness
helper and all pure/numeric/wire assertions remain exact to that frozen donor.
The new Main physics and measurements remain unchanged. Prior local normal and
DATA passes remain historical exact-Source evidence, not qualification here.
Fresh full normal, retained DATA, exact hosted/official proof and Main guards are
required. At this Source checkpoint, no formatter, tests or product checks have
run for this integration; later actual qualification is recorded separately.

The earlier fixture explanations and Source checkpoints follow unchanged.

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

## Acquisition witnesses across a fixture lifecycle

The checked Main-738 candidate passed its full local hook and retained DATA
audit, then hosted renderer run 48004428865 failed the CUSTOM/world IMU wire
case at reconnect. The retained packet carried stamp 70 ms and sequence 6; the
new phase's history contained only its held 100 ms sample and the 131 ms
advance. The first packet's lookup therefore failed before its payload could be
compared. This is a fixture evidence gap, not proof that the received payload
or production behavior was correct. The publication worker owns queued bytes
independently of the latest CPU sample. The transport scheduling cause remains
unknown. Core's outcome was still unknown when this Source batch was prepared.

Each of the three IMU fixtures and the AirSpeed fixture now owns one
acquisition history per Server scenario. Its update path records each actual
sample before and after every update, including acquisitions observed during
demand-loss settling; paused held samples and absent samples add no row.
Reconnect retains earlier witnesses. Loaded reset and removal-reset retain the
old rows with their old epochs, so the exact current epoch and packet timestamp
select the corresponding original reading. The first packet still undergoes the
complete canonical bytes and numeric comparison. Unknown timestamps or epochs
still fail. The wire IMU header has no epoch field; the lookup uses the actual
current Server epoch, not invented packet telemetry. The subsequent unique
same-topic cutoff, FIFO/sequence checks, demand assertions, physical
comparisons and deadlines remain unchanged. No packet is discarded to make the
first lookup succeed.

The unchanged hard limit is 257 witnesses for the entire scenario, without
eviction or a ring buffer. At 100 Hz with 1 ms steps, a block of N advancing
steps has at most ceil(N / 10) + 1 acquisitions. The four priming windows each
retain at most 256 steps plus at most 10 cutoff steps: at most 4 * (27 + 2) =
116 witnesses. Six measured 10-step intervals contribute at most 12; four
phase-entry witnesses are conservatively counted again. The custom/reference
fixtures' sixteen 10-step demand-settling blocks contribute at most 32, and the
following 20 steps at most 3. The conservative total is 167, below 257,
separately for each scenario. The initial no-demand advances assert that no
sample or queued acquisition exists. AirSpeed's demand-retirement loop is
paused and adds no acquisition; its bound is 135. Reset and service-removal
updates are paused, or remove the sensor, and add no new sample identity. Outer
XML/noise/orientation combinations start new histories.

Heading's existing demand-settling loop advances 10 ms per iteration with only
a five-second wall-time deadline. Its iteration count has no fixed Source
bound. The fixed portions contribute at most 135 witnesses, but the complete
heading scenario is not guaranteed to fit 257 under every scheduling path.
Overflow is an additional explicit evidence refusal; it fails before changing
or evicting any witness. Neither that loop nor its deadline is relaxed or
silently capped.

Two new pure controls retain a delayed reconnect witness through an identical-
time reset in a different epoch, and prove that the 258th distinct acquisition
refuses without evicting any of the 257 prior witnesses. They do not synthesize
wire packets or claim runtime credit. Production, wire-peer queue semantics,
old assertions and all old test IDs remain unchanged. At this Source
checkpoint, no tests, lint, formatter or product verification have run for this
successor. Later actual qualification is recorded in the canonical retained
records. Independent Source review and one consolidated full normal/retained
DATA/hosted/official sequence remain required before Main.
