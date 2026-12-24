<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Repeatable warehouse shifts

`gz-sim-warehouse shift OUTPUT --scenario clear` runs a two-robot shift and repeats
it after a complete reset, using different caller batch sizes. Each robot delivers
its own payload through the crossing and physically carries it back on a distinct
return job. The world is not reset between jobs, and neither robot is teleported.
The route remains a fixed demonstration, not a general fleet or navigation system.
Cargo attachment is kinematic; payload reaction forces are not simulated.

Use `--jobs jobs.json` to supply a versioned, bounded job document instead of the
default queue. The document scenario must match `--scenario`. Invalid references,
duplicate IDs, unsupported schema versions and oversized documents fail before
creating output. The generated `jobs.json` records the admitted input. A complete default document is:

```json
{"schema_version":1,"scenario":"clear","jobs":[
  {"id":"delivery-0","release_step":0,"robot":0,"route":"outbound"},
  {"id":"delivery-1","release_step":0,"robot":1,"route":"outbound"},
  {"id":"delivery-2","release_step":0,"robot":0,"route":"return"},
  {"id":"delivery-3","release_step":0,"robot":1,"route":"return"}
]}
```

There are at most eight jobs. Each robot's queue alternates outbound and return,
with nondecreasing release steps below120,000. The full shift lasts120seconds at
1ms per step. At119,500ms remaining jobs become unfinished and motion is stopped,
leaving500ms to settle before the final observation.

The scenarios are `clear`, `temporary`, `permanent` and `inside`. Temporary
obstruction requires a measured stop and a fresh clear lidar scan before motion
resumes. A permanent outside obstruction blocks that robot while the other can
finish. An inside obstruction retains crossing ownership; it must not release an
occupied crossing on a timer. Its unfinished deliveries are explicitly recorded.

Requests are ordered by their simulation request step, with robot ID breaking
simultaneous ties. A returning robot cannot reacquire ahead of an already waiting
peer. Actual chassis poses determine occupancy, release and minimum separation;
labels alone do not prove safe completion.

Each output directory is newly created and never overwritten. It contains the
world, admitted jobs, every control-step observation, two gzweb archive epochs,
and a result only after all configured-scenario assertions and reset comparisons
pass. `qualification_passed` describes those assertions, not successful delivery
of deliberately blocked jobs. Inspect the final job outcomes for mission status.
Archive frames are sampled every100ms; the JSONL traces retain every1ms step.

```sh
gz-sim-warehouse shift /tmp/warehouse-shift --scenario clear
gz-sim-warehouse compare /tmp/warehouse-shift/observations-0.jsonl /tmp/warehouse-shift/observations-1.jsonl --shift
```

The comparator streams bounded traces and returns nonzero for malformed input,
incomplete traces or the first differing step/field. Replay equality is a same-build
claim, not cross-platform numerical equivalence. The existing viewer can play
`epoch-0` and `epoch-1` archives; no change to its protocol is required.

See [the release contract](R36_SHIFT_RELEASE.md) and [cache scope diagnosis](R36_CACHE_SCOPE.md).
