<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Current delivery: v2.5.0 coordinated warehouse traffic (R33–R35)

The owner authorized this release through completion on 2026-12-24. Base Main
is `5a096583acc043b3018d27e8258c1e20a4dcb618`, the published v2.4.0 release.
R33 adds two robots sharing a predefined conflict zone with deterministic
reservation and yielding. R34 adds temporary-obstacle recovery and bounded
permanent-blockage outcomes. R35 records coordination and measured separation,
with complete reset and exact same-build replay comparison.

Preserve existing navigation, walking, Fuel, pending trees and the persistent
demo. Scope excludes general planning, SLAM, arbitrary fleets and physical
payload reaction forces. Use actual DiffDrive motion, odometry and lidar.
Finish implementation, regressions, documentation and independent review before
consolidated checks. Reuse eligible evidence and warm caches; preserve strict
coverage, hooks, exact hosted CI, audits and installed application proof.
Browser proof remains required unless the owner explicitly waives it for v2.5.0;
no prior waiver transfers. Integrate into authoritative Main before tagging and
pass trusted-Main release admission before publication. Report elapsed time,
including failed attempts and waits. The 45-minute verification target is a goal.

## Acceptance

- Both robots complete predefined deliveries through a shared conflict zone in
  the clear scenario. Reservations are exclusive and deterministic; actual
  measured occupancy and separation, rather than status labels alone, prove it.
- Temporary obstruction causes a measured stop and fresh-lidar recovery.
  Permanent obstruction reaches a finite blocked outcome without unsafe entry.
- Reset clears all reservation, sensor, attachment and controller state.
  A second epoch with different caller batching exactly reproduces observations.
- Record requested/effective commands, reservation ownership, yielding, poses,
  odometry, lidar and mission outcomes. Diagnose the first different step/field.
- Failed or partial runs never emit a passing result. Retain bounded input/output
  and finite operation watchdogs, and preserve original failed evidence.

## Verification efficiency

Use v2.4.0's retained producer timings to identify a bounded improvement. The
longest hosted producer took 34m59s and hosted CI took 43m24s. Retain all test
units, RAW data, strict thresholds and authentication. Report observed durations
without claiming a controlled speedup from unlike workloads or cache states.

Usage and exact geometry: [Shared-aisle warehouse traffic](WAREHOUSE_TRAFFIC.md).
Measured scheduling inputs: [Verification timing](R33_VERIFICATION_TIMING.md).
