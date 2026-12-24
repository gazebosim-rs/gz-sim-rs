<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Current delivery: v2.6.0 repeatable warehouse operations (R36–R38)

The owner authorized completing this release on 2026-12-24, based on published
Main `74ca0c844ee28ef770108a28c8a1204d6391d651`. Deliver bounded job queues,
physical outbound and return deliveries, fair crossing reservations and complete
shift recordings with deterministic reset.
Preserve all existing workflows, walking, Fuel, frozen evidence and the live demo.
Finish implementation, regression source, documentation and independent review
before consolidated verification. Reuse valid evidence and warm compiler caches;
retain hooks, strict coverage, hosted CI, independent audits and installed proof.
Browser proof is required; v2.5's exception does not transfer. Publish only after
Main integration and maintained release admission. Report inclusive elapsed time
and actual cache conditions; 45 minutes is a performance goal, not a waived gate.

## Outcome

Run a small, repeatable warehouse shift: two simulated robots perform several
queued deliveries through the existing crossing, take turns fairly, and produce
recordings that explain completed, blocked and unfinished work.

The release extends the existing fixed-route example. It does not introduce a
general navigation stack or fleet-management framework.

## Bounded scope

| Phase | Deliverable | Acceptance |
|---|---|---|
| R36 | Validated, bounded delivery queues | A versioned scenario document identifies jobs, release steps, eligible robot and predefined pickup/drop-off route. Reject duplicate IDs, invalid references and excessive work before simulation. Demonstrate at least two successive deliveries per robot, including physical return travel; never teleport a robot or reset the world between jobs. |
| R37 | Fair crossing reservations | Admit waiting robots in deterministic request order, with robot ID only breaking simultaneous ties. A robot cannot repeatedly reacquire ahead of an already waiting peer. Transfer ownership only after measured clearance; a stopped robot inside the zone retains ownership. Bound waiting and report failure or blocked work honestly. |
| R38 | Shift-level recording, reset and diagnosis | Record job transitions, queue order, reservation requests/grants/releases and actual sensed motion. Compare two complete reset epochs with different caller batching, including the first differing step/field. Retain archive playback and independent geometric, payload and outcome checks. |

Keep two robots, one crossing and a small documented job-count cap. Reuse existing
DiffDrive, odometry, lidar, kinematic payload attachment and trace/archive tooling.
Each robot has one predefined lane used in both directions. A return delivery
is a separate job carrying its previously delivered payload back to the original
pickup. It acquires a fresh FIFO reservation before crossing again. This avoids
introducing extra intersections outside the controlled crossing.

## Acceptance scenarios

1. Clear shift: both robots finish at least two jobs, with measured pickup,
   transport, drop-off and return travel. Every admitted job has one terminal
   outcome; no duplicate delivery or payload ownership.
2. Contention: staggered and simultaneous requests show deterministic ordering,
   no overtaking of an already waiting request, exclusive occupancy and at least
   the existing 1.0 m chassis separation throughout the complete course.
3. Temporary blockage: stop on sensed obstruction, resume only after a fresh
   clear scan, then complete the remaining queue without lost or duplicated jobs.
4. Permanent blockage outside the crossing: report the affected work as blocked
   or unfinished while the other robot can finish its eligible work.
5. Blockage inside the crossing: never release an occupied zone merely because
   a timer expired. End within a finite bound with an explicit unsuccessful result.
6. Reset and corruption: clear job, reservation, sensor and attachment state;
   reproduce the same observations in the same build. Altered job order,
   reservation ownership or claimed completion must produce a useful difference
   and a nonzero result.

The schema admits one to eight jobs over a fixed120,000-step horizon, with1ms
physics steps. Each robot queue alternates `outbound` and `return`, starting with
outbound; release steps must be nondecreasing within its queue. Job IDs are unique
ASCII alphanumeric/hyphen/underscore strings of1–64bytes. Robot IDs are0 or1;
unknown fields are rejected. A return job carries that robot's previously delivered
payload back along the same lane, under a new crossing reservation. No physical
work occurs merely because a job is labelled complete: measured arrival, cargo
release and settled state are checked. At119,500ms remaining jobs become unfinished and commanded motion stops, leaving
500ms to settle before the120,000ms horizon.

Usage and a complete job document are in [Warehouse shifts](WAREHOUSE_SHIFT.md).

## Verification efficiency: one focused supporting change

Observed v2.5 baseline: full hosted CI 60m26s; longest producer 45m37s; core
aggregation 15m18s. These intervals overlap. Both examined slowest producers
missed every cache restore key, unlike v2.4. The logs establish cache misses and
extra compilation, but do not establish why the caches were unavailable.

- Inspect retained cache keys, save admission, branch accessibility and retention
  before choosing a fix. Address the demonstrated cause in the existing build-only
  cache tooling; do not add another cache or reporting framework speculatively.
- Preserve toolchain/profile compatibility keys, trusted cache provenance,
  bounded storage, single-writer rules and all coverage/evidence exclusions.
  Compiler-cache reuse never substitutes for exact-source test evidence.
- Review the independent audit's scheduling projection together with any producer
  scheduling change, preventing another stale-table audit retry.
- Target a complete warm verification cycle below 45 minutes. This is a measured
  performance goal, not permission to time out successfully or waive a gate.
- Report cache hits/misses, compilation, producer and aggregation durations,
  retries, setup, audits and cleanup. Separate owner-decision wait from active
  work. Compare equivalent cache states where possible; otherwise state the
  limitation and do not claim a causal speedup.

Do not also redesign aggregation or reweight scheduling unless investigation
shows it is a concrete blocker. Cache warming belongs in reported elapsed time.

## Delivery sequence

1. Confirm Main, resources and preserved work. The fixed bidirectional lanes and
   branch-scope cache correction are selected. Resolve browser acceptance early.
2. Complete the implementation, regression source and documentation batch.
   Independently review it, including installed scenarios, audit bindings and
   compatibility with existing `run`, `navigate` and `traffic` workflows.
3. Batch review fixes, then run one consolidated required verification cycle.
   Use warm caches and eligible unchanged evidence. Batch genuine failures and
   rerun only affected checks where the maintained gates permit it.
4. Require normal hooks, strict coverage, exact hosted/downstream checks,
   independent local/official audits, isolated install and actual application
   proof. Browser proof is required unless separately waived for v2.6.0;
   the v2.5.0 exception does not transfer.
5. Integrate into authoritative Main, authenticate review reuse, publish the
   immutable tag, pass tagged downstream and trusted-Main/local release admission,
   then publish and read back the release. Update the tracker and report timing.

Aim for one working-day delivery with meaningful milestone/overrun updates,
not a guarantee before the route design and cache diagnosis are complete.
Keep finite operation/cleanup watchdogs without treating the 45-minute goal as
a renewed or overriding deadline. Do not rerun suites after individual edits.

## Explicit exclusions and preservation

No arbitrary fleets, multiple intersections, dynamic detours, general path
planning, SLAM, ROS/Nav2 integration, physical payload reaction forces or new
walking features. Keep unmodified upstream Rust Zenoh and wire-only compatibility.
Do not restore retired C++, Ruby, DART or MuJoCo infrastructure.

Preserve walking work, Fuel, frozen/pending worktrees, original evidence and the
persistent live demo. Do not stop or restart that demo without owner confirmation.
The owner authorized implementation on 2026-12-24. Qualified v2.5.0 Source remains unchanged.
