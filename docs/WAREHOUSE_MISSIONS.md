<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# Warehouse missions: deliver, reset and reproduce

This bounded example runs two independently sensed differential-drive robots in
separate straight warehouse lanes. Each collects its own payload at the starting
station, carries it to the marked destination, stops and releases it. An optional
obstacle blocks the first lane; the second robot must still finish. The controller
uses measured position and lidar, not a wall-clock delivery timer.

For configurable waypoints, turns and temporary-obstacle resumption, see
[warehouse waypoint navigation](WAREHOUSE_NAVIGATION.md). The straight-lane
commands below remain unchanged.

Payload carrying is the existing kinematic attachment: the cargo follows its
carrier without applying reaction forces. This is not physical lifting, route
planning, SLAM, ROS integration or a physical-robot safety controller.

## Run and inspect

From the qualified source checkout, build the CLI binaries with the workspace's
normal supported toolchain, then use a new output directory:

```sh
cargo build -p gz-sim-cli --bins
./target/debug/gz-sim-warehouse run /tmp/warehouse-clear
./target/debug/gz-sim-warehouse run /tmp/warehouse-blocked --blocked
./target/debug/gz-sim-warehouse compare /tmp/warehouse-clear/observations-0.jsonl /tmp/warehouse-clear/observations-1.jsonl
```

Each run performs twelve simulated seconds twice, resetting the loaded world,
controller latches, cargo attachment and markers between runs. The first pass
advances singly; the second groups seventeen steps while applying every input
at the same integer simulation boundary. This checks batching independence;
it does not claim bitwise portability across CPU architectures or solver versions.
No file or existing output directory is overwritten. Failures retain partial
output and omit `result.json`; only successful mission completion and exact reset
comparison write a passing result.

`commands.json` records the admitted input log. `applied-0.jsonl` and
`applied-1.jsonl` record every step's requested and effective velocities, including held inputs.
`observations-*.jsonl` record actual guarded commands, phases, poses, cargo and
sensor observations. A missing, stale or obstructed scan prevents forward motion.
A blocked robot keeps its cargo attached. Comparison returns nonzero and prints
the first differing step and JSON field path. Malformed or excessive traces fail.

## View the recorded mission

Use the existing gzweb replay server with `epoch-0` or `epoch-1` from the output,
following [the wheeled viewer instructions](WHEELED_WORKFLOW.md). Recordings capture
actual robots, cargo and mission markers every twenty simulation steps. Each lane
has fixed named status pads; the white indicator moves between pickup, carrying, settling,
delivered and blocked states. Cargo motion and release are ordinary scene visuals.
Use replay pause, speed and step controls to inspect the delivery. Playback speed
changes display pacing; it never resimulates or changes the stored command steps.

Do not stop or restart an existing persistent demo to view this recording. Use
unused loopback ports for a separate qualification session and terminate only the
processes started for that session.

## Custom commands

Supply `run OUTPUT --commands FILE`. The file is capped at 1 MiB and validated
before output creation or simulation. Schema version 1 uses a fixed 1 ms step,
2–4 robot slots (this fixture requires exactly two), at most 20,000 steps and
4,096 events. Steps start at zero, before the corresponding physics transition.
Commands hold until replaced; initial commands are zero. Linear speed must be
0–0.4 m/s and angular speed must have magnitude at most 0.4 rad/s. Nonfinite,
duplicate, unordered, late and unknown-field inputs are rejected. A legal input
that fails to deliver within its selected duration still fails mission acceptance.

The supplied `commands.json` is the schema example and can be reused directly:

```sh
./target/debug/gz-sim-warehouse run /tmp/warehouse-reproduced --commands /tmp/warehouse-clear/commands.json
```
