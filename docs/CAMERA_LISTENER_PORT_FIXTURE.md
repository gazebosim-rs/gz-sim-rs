# Current correction: keep every camera port control in the runtime registry

The C14 check cycle on staged tree `d5c0c49b` over Main `c53898c2` failed
before qualification. Its mandatory Python suite ran 323 tests in 55.954 seconds
and reported one failure:
`test_rgb_registry_matches_every_actual_cli_integration_case` found 24 actual
RGB case declarations against 21 expected registered cases. The three new
camera-listener port controls below had not been added to the runtime RGB
registry. The actual full-cycle exit was 1, with the child reaped, no capacity
fault, no adopted commit and unchanged Source/basis. The original failure stays
failed; no Rust runtime pass is inferred from this registry observation.

This isolated C15 correction starts from the exact C14 Source on Main `c53898c2`.
Keep all 21 prior RGB cases and add the three mandatory port controls: 24 declared
cases in total. Synchronize the registry and all corresponding positive count
controls with the actual declarations. Do not skip the new controls, narrow the
case scan, weaken equality checks or count these declarations as passed tests.
The allocation, reservation, Clock, packet, lifecycle and cleanup assertions and
all existing deadlines remain unchanged. This correction changes registry and
regression bookkeeping, not production networking or the Rust fixture behavior.

The three required declarations are:

- `camera_listener_port_selection_preserves_inclusive_bounds_and_distinctness`
- `camera_listener_port_selection_refuses_malformed_and_insufficient_ranges`
- `camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses`

At this context-authoring checkpoint C15 has no test, lint, formatter or full
normal result. Complete the bounded implementation/regressions/docs/ledger and
independent whole Source review before one consolidated unchanged check cycle.
Strict coverage, independent retained DATA, exact hosted/official proof and fresh
Main/nonforced merge guards remain mandatory. No C14, C13 or older qualification
transfers, no cancelled C++ obligation receives pass credit, and no acceptance or
merge is claimed. The optional Python feature and later 1.0 milestone remain
separate from this current C++ removal delivery.

## Historical camera-listener fixture contract — unchanged checkpoint below

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Camera listener port fixture

This bounded correction changes the CLI camera test fixture, not production
networking. Its source is based on exact commit
`b6e302b9fbddd72f115528ef153b51f3c7e75a49`. The correction is unqualified:
no tests, lint, formatter or new check cycle have run at this Source checkpoint.

## Retained failure and scope

C12's local full checks, independent retained DATA audit and checked review-ref
publication passed for that exact source. Hosted run `48067593656` then recorded
one unique renderer failure in
`listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker`
(`gz-sim-cli --test rgb_camera`). The child and parent reported the same failure,
producing two failed summary rows. An earlier CLI message reported
`127.0.0.1:39212` already in use; the first Clock receive later timed out at its
unchanged five-second deadline. The occupying socket and cause are unknown.
Automatic source-port allocation or TIME_WAIT is possible but was not observed;
these records establish neither a transport defect nor a production defect.
The earlier IMU failure case was observed `ok` in this renderer transcript.

At this Source-preparation checkpoint Core and the whole hosted run remain
unknown under the existing Root watch. Retained metadata is
`renderer-job-147481585640-metadata-and-logs-once/result.json` (`0ccb6c33`),
`renderer-failure-capture-root-actual.json` (`1b18bb64`) and
`renderer-failure-census.json` (`edadc4d2`). The independent census and original
failure remain evidence of the predecessor, not qualification of this correction.

## Fixture allocation contract

After the existing child proves its private network namespace, the fixture reads
both `/proc/sys/net/ipv4/ip_local_port_range` and
`/proc/sys/net/ipv4/ip_unprivileged_port_start` once. Each read is limited to
129 bytes to detect excess over a 128-byte admitted text cap. Strict ASCII decimal
parsing requires exactly two ordered, nonzero `u16` range bounds and one `u16`
first-unprivileged scalar; the range must not start below that scalar. Invalid,
oversized or inconsistent settings fail closed.

The [Linux IP sysctl documentation](https://docs.kernel.org/networking/ip-sysctl.html#ip-variables)
defines the automatic TCP/UDP local-port range with inclusive endpoints and a
per-namespace first unprivileged port. The fixture uses the actual snapshots,
not assumed defaults. Its listener minimum is `max(1024, actual_start)`. It
selects three distinct ports at or above that minimum and outside the inclusive
automatic range, refusing if fewer than three exist. Range, effective minimum
and selected endpoint are retained in a first-Clock failure diagnostic; this
Source checkpoint does not claim any new actual kernel values.

All three exact loopback listener addresses are reserved once before the first
scenario opens a client. Only the selected scenario's reservation is dropped,
immediately before its configured CLI command spawns. There is no alternate-port
or bind-retry path, sysctl write or traffic on the reserved addresses. The
release/spawn handoff is not atomic: a real bind failure still fails the case.
Existing namespace isolation and cleanup remain required.

## Regression and acceptance contract

The affected listener-only case keeps its Clock, CameraInfo, discovery, control,
no-worker and shutdown assertions and every existing deadline. A first-Clock
failure adds case, endpoint, range, minimum and `try_wait` context, with at most
4096 bytes from each existing CLI stdout/stderr file. It retains the five-second
refusal and existing process cleanup.

Three new Source regression declarations cover the allocation contract:

- `camera_listener_port_selection_preserves_inclusive_bounds_and_distinctness`
  covers inclusive endpoints, both-side selection and changed minimum settings.
- `camera_listener_port_selection_refuses_malformed_and_insufficient_ranges`
  refuses malformed, non-ASCII, oversized, inconsistent and insufficient inputs.
- `camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses`
  uses the existing private child, proves duplicate binds fail while reservations
  are held, observes an automatic client source port through a separate `:0`
  listener/client inside the actual range and outside the selected set, then
  proves exact-address rebind after each reservation release. It sends no traffic
  to the selected ports.

These are Source declarations, not observed passes. The completed batch requires
independent Source review, one consolidated full local cycle with unchanged
strict gates, independent retained DATA, exact hosted and official proof, and
fresh Main compatibility/nonforced merge checks. Earlier passes do not transfer.
C++ obligations remain cancelled, without pass credit; retained wire, Rust,
golden-data and renderer requirements remain in force. No acceptance is claimed.
