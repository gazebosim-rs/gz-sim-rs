<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Shared-aisle warehouse traffic

`gz-sim-warehouse traffic` runs two loaded differential-drive robots across one
shared crossing. A deterministic coordinator reserves the crossing for robot 0,
holds robot 1 outside it, then transfers ownership after measured clearance.
The existing `run`, `navigate` and their comparison modes remain unchanged.

## Run and reproduce

```sh
cargo build -p gz-sim-cli --bins
./target/debug/gz-sim-warehouse traffic /tmp/traffic-clear
./target/debug/gz-sim-warehouse traffic /tmp/traffic-temporary --scenario temporary
./target/debug/gz-sim-warehouse traffic /tmp/traffic-permanent --scenario permanent
./target/debug/gz-sim-warehouse compare /tmp/traffic-clear/observations-0.jsonl /tmp/traffic-clear/observations-1.jsonl --traffic
```

Use a fresh output directory for each run. `--scenario` admits only `clear`,
`temporary` and `permanent`. These are fixed, predefined routes; this command
does not accept the separate-lane `navigate --routes` document.

Each invocation executes 40,000 fixed 1 ms physics steps, resets the entire
course and coordinator, then executes another 40,000 steps. The first epoch uses
one step per caller iteration; the second batches seventeen. Every control
transition and observation is still recorded individually. Events use simulation
steps, not wall time. Exact reset comparison covers reservations, yielding,
occupancy, measured separation, robot and payload poses, commands, odometry,
lidar observations and mission progress. This establishes repeatability within
the same build, not across different CPUs, toolchains or physics versions.

## Geometry and coordination

Robot 0 starts at `(-1.5, 0)` facing +X, crosses `(1.5, 0)` and delivers at chassis
position `(3.2, 0)`. Robot 1 starts at `(1.5, -2)` facing +Y, crosses `(1.5, 0)`
and delivers at `(1.5, 2)`. Coordinates are world XY meters. Payloads attach
0.55 m ahead of their carrier; expected cargo destinations are approximately
`(3.75, 0)` and `(1.5, 2.55)`.

The visible crossing tile has half-width 0.3 m. Reservation occupancy uses a
conservative expanded square centered at `(1.5, 0)` with half-extent **1.05 m**,
including a 0.75 m robot/cargo envelope. An observation occupies that zone when
both absolute coordinate offsets are at most 1.05 m. Every occupied zone must
have its corresponding owner, and the two robots may never occupy it together.
The validator independently recomputes occupancy and XY chassis separation from
recorded poses; separation must stay at least **1.0 m**.

Robot 1 remains at its start while yielding, with zero effective velocity
commands. Sensors and physics continue running. Robot 0 releases ownership only
when its measured X coordinate exceeds 2.55 m, or when it is terminal and outside
the zone. Robot 1 releases after its measured Y coordinate exceeds 1.05 m.
A terminal robot inside the zone retains ownership. Reservation waiting is
bounded to 30,000 simulation milliseconds; exhausting it fails the run.
Yielding pauses the separate 25,000 ms waypoint-motion budget. Obstacle waiting
has a 7,000 ms limit. No indefinite wait counts as success.

## Expected scenarios

- **Clear:** robot 0 crosses first; robot 1 yields, then crosses. Both stop,
  release their payloads and remain delivered.
- **Temporary:** an obstacle at `(0, 0)` blocks robot 0 before the crossing.
  Lidar commands a stop. The obstacle moves below the floor at 6000 ms, before
  observation 6001. Resumption requires a fresh clear scan; robot 0 completes
  its crossing, then robot 1 proceeds. Both deliver.
- **Permanent:** the obstacle remains. Robot 0 reaches the bounded blocked state,
  remains outside the crossing with its payload attached and relinquishes the
  reservation. Robot 1 crosses and delivers. This proves the specified blocked
  outcome; it does not claim that robot 0 delivered.

All scenarios validate physical waypoint arrival, observed obstacle clearance,
terminal stability and payload state. A timeout, invalid trace, insufficient
separation, unowned occupancy or unexpected outcome fails qualification.

## Recorded output

The output retains `world.sdf` and `scenario.json`, followed by each epoch's:

- `observations-N.jsonl`: 40,000 observations numbered 1 through 40,000. The outer
  fields contain coordination evidence; `navigation` holds the underlying robot,
  payload and sensor measurements.
- `applied-N.jsonl`: 40,000 entries numbered 0 through 39,999. Entry K contains
  requested/effective commands and reservation/yield decisions for transition
  K to K+1. Its occupancy is measured **after** that transition, matching
  observation K+1.
- `epoch-N/`: a gzweb archive containing the initial frame and one frame every
  twenty steps, for 2,001 frames per epoch.

Each JSONL stream is limited to 256 MiB; each serialized row is below 64 KiB.
Observation memory is bounded by the fixed 40,000-step epochs. Archive memory is
bounded by the fixed sampling schedule. Existing outputs are rejected instead of
overwritten. Failed runs retain partial output and never write a passing
`result.json`. Reset mismatches additionally retain `difference.json` naming the
first differing simulation step, JSON-pointer field and expected/actual values.
Only both complete validated epochs, matching exactly, with completed archives
produce a passing result.

`compare --traffic` streams its inputs and applies the same 40,000-frame and
256 MiB bounds. Empty, malformed, oversized or nonconsecutive traces fail. A
field difference prints the first diagnostic and returns a nonzero exit status.
`--traffic` and `--navigation` are mutually exclusive.

Open either epoch archive using the existing [viewer instructions](WHEELED_WORKFLOW.md).
The robots, crossing tile, obstacle, payloads and mission-state markers are scene
visuals. Exact reservation and yield decisions are in the JSONL traces. Playback
controls change recorded playback; they do not rerun or alter the controller.
Archive/CLI success does not establish actual browser qualification. Preserve
existing live demos; use a separate authorized session and stop only owned
qualification processes.

This is a bounded simulation example with two fixed routes and fixed priority.
It uses actual DiffDrive motion, wheel odometry and lidar; carried cargo remains
kinematic and contributes no reaction force. It supplies no general route
planner, detour, localization/SLAM, arbitrary-fleet arbitration, physical gripper
or certified real-robot safety controller.
