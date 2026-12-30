<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Input logs

An input log holds what changed a running world from outside, with the step each
input took effect on. Given back to the same world, it repeats the run.

```bash
gz-sim-rs world.sdf --server --run --record-inputs run.log
gz-sim-rs world.sdf --server --run --replay-inputs run.log
```

Load the same file with the same options both times, `--seed` among them. An input
names what it changes by entity id. The step an input lands on does not depend on the real-time
factor, on pauses or on stepping. Nothing else may send commands to the replaying
world: give it a `GZ_PARTITION` of its own. Neither option works with cameras.

## Format

Text, one input per line, in the order they took effect:

```text
0 412000000 diff_drive 8 0.5 -0.25
0 900000000 reset
1 20000000 set_pose 12 1 -1 0.5 0 0 0 1
```

A line is the reset epoch, the simulation time in nanoseconds, the kind of input,
an entity id and values. The input was applied at the end of the step that ends at
that time.

| Kind | Entity | Values |
| --- | --- | --- |
| `reset` | none | none |
| `remove_model` | model | none |
| `set_pose` | model | x y z in m, then the orientation as x y z w |
| `diff_drive` | model | m/s and rad/s |
| `joint_controller` | controller | its command |
| `joint_force` | joint | N or N m |
| `link_wrench`, `persistent_link_wrench` | link or model | force in N, then torque in N m |
| `clear_link_wrench` | link or model | none |
| `imu_rate` | sensor | Hz |

At its end a replay prints how many inputs it applied, how many the world refused
and how many it did not reach. A refused input means a different world.

The log leaves out what was refused, pauses, steps, times to run to and the real-time
factor, since none of them changes where the world goes. It also leaves out edits from
the browser viewer and link impulses on the GPU engine, so a run with those does not
repeat. Noise on a lidar or an IMU is drawn only while something subscribes to it, so
noisy readings repeat only with the same subscribers. The create
services refuse while a world is recorded.

## In a program

`Server::record_inputs` starts recording and `take_recorded_inputs` returns what
took effect since it was last called. `schedule_input` applies a `TimedInput` at
the end of the first tick at or after its time, which also serves to script a run.
What an application changes by calling `Server` itself is not recorded, except a
reset.
