<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# ROS 2 bridge

`gz-ros-bridge` relays Gazebo topics to and from ROS 2 nodes that use
`rmw_zenoh`. It needs no ROS installation: it speaks the Zenoh keys, discovery
tokens and CDR messages those nodes use. It works with any simulator that
publishes Gazebo messages over Zenoh, embedded or in another process.

| `Relay` | Gazebo message | ROS 2 message |
|---|---|---|
| `Clock` | `gz.msgs.Clock` (simulation time) | `rosgraph_msgs/Clock` |
| `LaserScan` | `gz.msgs.LaserScan`, one plane | `sensor_msgs/LaserScan` |
| `Odometry` | `gz.msgs.Odometry` | `nav_msgs/Odometry` |
| `OdometryTf` | `gz.msgs.Odometry` | `tf2_msgs/TFMessage` |
| `Tf` | `gz.msgs.Pose_V` | `tf2_msgs/TFMessage` |
| `Imu` | `gz.msgs.IMU` | `sensor_msgs/Imu` |
| `Image` | `gz.msgs.Image` | `sensor_msgs/Image` |
| `CameraInfo` | `gz.msgs.CameraInfo` | `sensor_msgs/CameraInfo` |
| `JointState` | `gz.msgs.Model`, the first axis of each joint | `sensor_msgs/JointState` |
| `String` | `gz.msgs.StringMsg` | `std_msgs/String` |
| `CmdVel` | `gz.msgs.Twist` | from `geometry_msgs/Twist` |
| `CmdVelStamped` | `gz.msgs.Twist` | from `geometry_msgs/TwistStamped` |
| `Bool` | `gz.msgs.Boolean` | from `std_msgs/Bool` |
| `Float64` | `gz.msgs.Double` | from `std_msgs/Float64` |

- `Bridge::update` follows ROS nodes as they come and go. The bridge
  subscribes to a Gazebo topic only while a ROS node reads it, so a sensor
  nobody reads is not simulated.
- Several robots share one bridge. Give each its own ROS domain to keep topic
  and frame names the same on all of them, or its own topic names on one domain.
- Frames come from the Gazebo message, with `::` as `/`: set `<frame_id>` and
  `<child_frame_id>` in the world.
- Topics are reliable and volatile. `Route::depth` sets the queue depth their QoS
  states, to match the driver a simulated sensor stands in for.
- `Image` keeps the pixels as they are: depth is `32FC1` in metres. The 32-bit integer
  and 16-bit float formats are dropped, as in `ros_gz_bridge`, and so is an image whose
  data is not `height` rows of `step` bytes that each hold `width` pixels.
- `CameraInfo` needs its `k`, `r` and `p` matrices in full.
- Images are converted on the thread that delivers them, which is the simulation's when
  the bridge shares its session.
- `JointState` leaves out joints without a first axis and names no frame. Its efforts
  are zero when, as from `gz-sim-server`, the Gazebo message states none.
- A message that is not what its route carries is dropped and counted by
  `Bridge::rejected`.

Not covered: services, actions, parameters, `/tf_static` (run
`robot_state_publisher`) and covariances of `gz.msgs.Odometry`, which has none.

## Checks

`tests/relay.rs` compares every message with the bytes ROS 2 itself serializes.
Jazzy and Lyrical produce the same bytes and type hashes; Humble has no type
hashes and is not supported. `tests/ros2_messages.py` regenerates them.

To check against live ROS 2 nodes, with `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
from `crates/gz-ros-bridge`:

```sh
ros2 run rmw_zenoh_cpp rmw_zenohd
cargo run --example two_robots -- 60
ROS_DOMAIN_ID=1 python3 tests/ros2_client.py 1
ROS_DOMAIN_ID=2 python3 tests/ros2_client.py 2
```

The client checks discovery, every topic but those of `Image`, `CameraInfo`,
`JointState`, `String`, `Bool` and `Float64`, and that commands of both kinds move its
robot. It passes on Jazzy and Lyrical. CI does not run it. Navigation with Nav2 (FW13's
acceptance) is not yet checked.