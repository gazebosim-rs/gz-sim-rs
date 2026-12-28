<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Recording to MCAP

`gz-mcap` records the topics of a running simulator to an
[MCAP](https://mcap.dev) file, which Foxglove, Rerun and the `mcap` tools open:

```sh
gz-mcap run.mcap
gz-mcap run.mcap --topic /clock --topic '/robot_1/**'
```

It runs until SIGINT or SIGTERM, writes what has arrived, and says how many
messages it wrote, dropped and refused. It finds topics by
`GZ_PARTITION` and `ZENOH_CONFIG`, as the simulator does. `gz_mcap::Recorder` and
`gz_mcap::record` do the same in a program.

- Messages are stored as published, in protobuf, with the definition of each
  type in the file.
- A message is at simulation time: its header stamp or, without one, the last
  clock message recorded before it. Without `/clock`, or a world's clock,
  messages with no stamp are at 0.
- A sensor that runs only while it is read runs while it is recorded.
- A message that is malformed or not of a known `gz.msgs` type is refused.

**Limits**

- It sees what a subscriber sees: a simulator drops messages a slow network
  cannot take, and those are not counted. Messages the file cannot take are
  dropped beyond `--max-queued-bytes`, and are.
- A reset starts simulation time again, so messages from before and after it
  overlap. Record each run to its own file.
- The file is not compressed; `mcap compress` does that.
- A recording that is killed, as by closing its terminal, or whose disk fills up
  loses about its last second and whatever waited to be written. The rest has no
  index; `mcap recover` restores it.
- It goes on when the simulator stops, and records one that starts later in the
  same partition to the same file.
- A file holds at most 65,535 topics. Stamps are not checked: a message stamped far
  in the future makes the recording look that long.
