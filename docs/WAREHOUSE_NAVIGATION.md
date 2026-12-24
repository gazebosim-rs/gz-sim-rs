<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Warehouse waypoint navigation

`gz-sim-warehouse navigate` drives two differential-drive robots through pickup,
waypoints and drop-off using measured pose feedback and lidar clearance. It adds
turns, temporary-obstacle waiting and resumption to the existing
[straight-lane warehouse workflow](WAREHOUSE_MISSIONS.md). The `run` command and
its command-timeline schema remain available unchanged.

## Run a scenario

Build the CLI with the workspace's supported toolchain, then select a new output
directory for each invocation:

```sh
cargo build -p gz-sim-cli --bins
./target/debug/gz-sim-warehouse navigate /tmp/navigation-clear
./target/debug/gz-sim-warehouse navigate /tmp/navigation-temporary --scenario temporary
./target/debug/gz-sim-warehouse navigate /tmp/navigation-permanent --scenario permanent
./target/debug/gz-sim-warehouse compare /tmp/navigation-clear/observations-0.jsonl /tmp/navigation-clear/observations-1.jsonl --navigation
```

Each invocation runs 24,000 fixed 1 ms physics steps, resets the loaded simulation,
then runs the same 24,000 steps again. The first epoch advances singly and the
second batches seventeen steps per caller iteration. Controller decisions and
obstacle changes use integer simulation steps, never wall time. Exact reset
comparison covers the full recorded observations, including controller commands,
poses, wheel odometry, lidar samples, cargo ownership, waypoint progress and
status markers. This is same-build repeatability, not a promise of bitwise
identity across CPUs, toolchains or physics-engine versions.

The scenarios have explicit expected outcomes:

- `clear` (the default): both robots visit their configured route points, stop,
  release their payloads and finish delivered.
- `temporary`: an obstacle initially occupies robot 0's route. Lidar stops that
  robot while robot 1 continues. The obstacle moves below the floor immediately
  at 6000 ms, before the transition producing observation 6001. Robot 0 resumes
  after fresh safe clearance and must
  finish delivered. The obstacle event is visible in the recording.
- `permanent`: the obstacle remains. Robot 0 must wait, reach the obstacle-wait
  timeout, remain stopped and retain its payload. Robot 1 must finish delivered.
  This expected blocked outcome is a successful scenario proof, not a delivery
  claim for robot 0.

A waypoint timeout or an unfinished delivery is a failed scenario. Legal custom
routes are not guaranteed to finish within the 24-second recording limit.

## Configure routes

Supply `navigate OUTPUT --routes FILE`. The document is limited to 1 MiB and is
fully decoded and validated before simulation or output creation. Unknown fields,
missing fields, nonfinite coordinates and invalid bounds are rejected. The
default document is:

```json
{
  "robots": [
    {
      "pickup": [0.0, -1.5],
      "waypoints": [[1.2, -1.5]],
      "dropoff": [1.2, -2.5]
    },
    {
      "pickup": [0.0, 1.5],
      "waypoints": [[1.2, 1.5]],
      "dropoff": [1.2, 2.5]
    }
  ],
  "arrival_tolerance_m": 0.1,
  "waypoint_timeout_ms": 16000,
  "obstacle_timeout_ms": 7000
}
```

Coordinates are chassis targets in the world XY plane, in meters. Exactly two
routes are required, ordered robot 0 then robot 1. Each needs one to six waypoints.
All X coordinates must lie in `[0, 3]`; robot 0's Y coordinates must lie in
`[-2.6, -1]`, and robot 1's in `[1, 2.6]`. Consecutive route points must be at
least 0.3 m apart and the sum of route-segment lengths must not exceed 6 m.
Arrival tolerance is 0.05–0.15 m. Waypoint timeout is 100–30,000 ms and obstacle
wait timeout is 100–10,000 ms. These are simulation durations. Waiting consumes
waypoint time; a short waypoint timeout can fail before obstacle clearance.

Robots start at `(0, -1.5)` and `(0, 1.5)` facing +X. Each payload starts 0.55 m
in front of its configured pickup target. On pickup it attaches 0.55 m in front
of the chassis; drop-off coordinates still describe the chassis, not the cargo
center. The visible delivery pad is placed ahead of drop-off along the last
route segment. The controller turns toward the next target, drives forward at
up to 0.35 m/s and turns at up to 0.4 rad/s. It does not reverse or search for a
route around obstacles.

Lidar uses the existing guarded-command behavior: absent, stale or obstructed
measurements prevent motion. Resumption requires fresh measurements beyond the
clearance threshold, providing hysteresis after an obstacle stop. Payload release
requires the chassis to be near drop-off with low measured linear and angular
velocity for 100 consecutive simulation steps. The final proof also checks
physical arrival, cargo location and stability rather than trusting phase labels.

## Retained output and comparison

Existing output directories are rejected. A run preserves `world.sdf`,
`scenario.json` and the admitted `routes.json` before stepping. Each epoch writes:

- `observations-N.jsonl`: one full observation after each physics step, numbered
  1 through 24,000.
- `applied-N.jsonl`: requested and effective velocities for each transition,
  numbered 0 through 23,999. Entry 0 is the command applied before observation 1.
- `epoch-N/`: an existing gzweb archive with an initial frame and one frame every
  twenty steps, for 1,201 frames per epoch.

Each JSONL stream is bounded to 128 MiB and each row to 64 KiB. Output work is
bounded by the fixed step count and route-size limits. Failures preserve partial
output and do not write a passing `result.json`. A reset mismatch additionally
writes `difference.json` with its earliest step and JSON-pointer field path.
Only two complete, independently validated epochs with exact matching observations
write the passing result.

Use `compare EXPECTED ACTUAL --navigation` for these traces. It streams both
files, checks consecutive step numbering and rejects malformed, empty, oversized
or longer-than-24,000-frame traces. A difference returns a nonzero exit status
with its first step, field path and expected/actual values. Omitting
`--navigation` preserves the existing command-timeline comparison limits of
20,000 frames and 64 MiB per file.

## View and interpret the recording

Open either `epoch-0` or `epoch-1` with the existing replay server, following
[the wheeled viewer instructions](WHEELED_WORKFLOW.md). Robot turns, carried and
released cargo, delivery pads, status indicators and the obstacle are ordinary
scene visuals. The status indicator moves between pickup, carrying, waiting or
settling, delivered and blocked or timed-out positions. Trace fields distinguish
states that share a display position. Replay controls change playback pacing;
they do not rerun the controller or alter stored inputs.

Preserve any existing persistent demo. Use unused loopback ports for a separate
session and stop only processes started for that session. An archive or CLI test
pass does not establish browser/application qualification.

This is a bounded simulation demonstration. Robot motion, wheel odometry, lidar
and released cargo use the simulation; carried cargo uses the existing kinematic
attachment and applies no reaction forces to the carrier. Global measured pose
is available directly to the controller. There is no SLAM, localization estimate,
global path planner, obstacle detour, fleet conflict resolution, physical gripper,
ROS integration or certified physical-robot safety control.
