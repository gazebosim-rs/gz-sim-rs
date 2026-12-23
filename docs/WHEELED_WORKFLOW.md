# Drive, sense, reset and replay

This course uses the existing Rapier-backed multifidelity engine, DiffDrive
and a mounted CPU lidar. A freely rotating rear caster stabilizes the two
driven wheels; this four-link topology uses the existing mixed-joint loading path. It is a small simulation demonstration, not SLAM, navigation or a physical
robot safety controller. The robot drives at up to 0.4 m/s; a forward scan within
0.75 m latches a zero-velocity command. Braking uses the wheel torque limits,
not an instantaneous pose or velocity clamp.

## Build from the source release

Use the Rust toolchain in `rust-toolchain.toml` and the prerequisites in
[the CPU setup guide](LOCAL_CPU_MVP.md). From the tagged simulator checkout:

```sh
cargo build --release --locked -p gz-sim-cli --no-default-features \
  --bin gz-sim-rs --bin gz-sim-control --bin gz-sim-wheel-course
cargo build --release --locked -p gz-sim-server --no-default-features \
  --example drive_command --example wheel_guard
```

These commands build the tools; they do not run qualification. The source release
includes the course world, and the course binary also embeds it, so generating a
recording does not depend on the current directory or Fuel downloads.

## Run and repeat

Choose new output directories; existing results are never overwritten.

```sh
target/release/gz-sim-wheel-course wheel-course
target/release/gz-sim-wheel-course wheel-course-unseen --obstacle-x 2.2
```

Each command simulates eight seconds twice, resetting both the world and the
controller between runs. The initial command turns gently left for one second,
then drives straight. The controller uses sensor ranges, not the wall position.
The second command moves the obstacle without changing that controller.

`result.json` appears only after both runs meet the motion, turning, clearance,
braking and reset checks. The observations must match exactly across reset on
the same build. This is not a cross-platform bitwise determinism promise.
`observations-0.jsonl` and `observations-1.jsonl` contain simulation milliseconds,
scan acquisition milliseconds and ranges, commanded velocities, stop reasons,
world poses and encoder odometry. A null range inside a present scan means no
return; an absent scan is represented separately. Encoder odometry can differ
from the world pose when wheels slip. For example, with ripgrep installed,
show the first sensor-triggered stop and its measured ranges:

```sh
rg -m 1 '"stop_reason":"Obstacle"' wheel-course/observations-0.jsonl
```

## Watch the recording

Start the maintained gzweb frontend using [the frontend setup](LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend).
Then serve one generated recording on an unused port:

```sh
target/release/gz-sim-rs wheel-course/epoch-0 --server --replay --web-viewer 9002
```

[Open playback](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F).
Use Play, Pause and Reset. The recording samples poses every 20 ms; observations
are recorded every simulated millisecond. Match the viewer time to the observation
milliseconds to inspect the ranges and `Obstacle` stop reason. Sensor rays are not
painted over the 3D scene. Replay is read-only and does not rerun physics or the
controller. Serve `epoch-1` to inspect the repeated run.

## Drive the live world

Use free ports and a distinct partition. Do not stop another demo to reuse its
ports. Save this as `wheel-zenoh.json5`:

```json
{
  "listen": {"endpoints": ["tcp/127.0.0.1:7449"]},
  "scouting": {"multicast": {"enabled": false}}
}
```

```sh
GZ_PARTITION=wheel_course ZENOH_CONFIG=wheel-zenoh.json5 \
  target/release/gz-sim-rs examples/wheel_course.sdf --physics-engine multifidelity --server \
  --web-viewer 9003 --web-lifecycle --record-scene live-wheel-recording
```

[Open the live world](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9003%2F).
Press Play. In another terminal, select **one** command source at a time:

```sh
# Forward, then turn; each finite command ends by sending zero.
GZ_PARTITION=wheel_course target/release/examples/drive_command tcp/127.0.0.1:7449 0.4 0 2
GZ_PARTITION=wheel_course target/release/examples/drive_command tcp/127.0.0.1:7449 0 0.3 1
# Explicit brake.
GZ_PARTITION=wheel_course target/release/examples/drive_command tcp/127.0.0.1:7449 0 0 0
```

Pause and Reset in the viewer, then Play to start the sensor-driven demonstration
from the initial pose:

```sh
GZ_PARTITION=wheel_course target/release/examples/wheel_guard tcp/127.0.0.1:7449 12 > live-wheel-observations.jsonl
```

This client subscribes to canonical `gz.msgs.LaserScan` on `/wheel_course/scan`
and publishes canonical `gz.msgs.Twist` on `/model/robot/cmd_vel` through
unmodified upstream Rust Zenoh. After braking and closing, it writes the scan time, nearest return, command
and stop reason. Output is buffered with a fixed sample limit while driving, so
a blocked output reader cannot prevent the scan watchdog from running. Odometry remains available as `gz.msgs.Odometry` on
`/model/robot/odometry`.

The client stops on malformed or nonadvancing scan timestamps, a missing scan
for 150 ms, or expiry. It attempts a final zero command even on error; network
loss can prevent its delivery. Use this only with the demonstrated course and
one command publisher. Pausing may trip the scan watchdog. Stop the client before
resetting, then invoke it again after Play; canonical scans have no reset epoch.
A scan received after a network delay is not proof of physical-world freshness.

A manually launched viewer server has no automatic expiry. When you choose to
end your own session, use Ctrl-C to finalize its recording, then replay
`live-wheel-recording` with the replay command above. Do not stop or restart the
owner's separate persistent demo. Finite release-qualification sessions use their
own bounded watchdogs and owned-process cleanup.
