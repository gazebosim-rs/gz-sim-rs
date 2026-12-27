<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# State logs

A state log holds what moves in a simulation, step by step. Two runs of the same
world with the same inputs write the same log, so comparing two logs finds the
first step and value where the runs part.

```bash
gz-sim-rs world.sdf --iterations 5000 --state-log a.log
gz-sim-rs world.sdf --iterations 5000 --state-log b.log
gz-sim-rs a.log --compare-state-log b.log
```

The comparison prints `no difference`, or fails and prints the step and both
values. `--state-log-every STEPS` writes fewer states, and then the step named is
the first one written, not the first that differed: run again with a shorter
interval to close in on it. An existing log is not written over.

## Format

Text, one block per state:

```text
step 0 21000000 8c1f0a52b9d3e477
7 position 0.0104 0.0 0.2 default::robot::base_link
```

The first line is the reset epoch, the simulation time in nanoseconds and a hash
of the lines below it. Each of those is an entity id, a field, its values and the
entity's name. Links have a pose and velocities, joints their coordinates and
rates, models their battery's charge, percentage, voltage and current, and deformables each particle's position
and velocity by index. Values read back to the same 64-bit floats.

It holds no sensor readings, contacts, commands or controller state. Runs that
differ only there match until the difference moves something.

## In a program

`write_state` writes the block for the last completed step, `state_hash` gives
its hash alone, and `first_state_difference` compares two logs. A
simulation that failed within a step has no state to write.
