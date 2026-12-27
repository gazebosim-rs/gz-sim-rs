# Mobile robot fleets and downstream embedding

Confirmed decisions D36, D37 and D38 make two new things first-class: a
downstream Rust crate that embeds the simulator and adds its own systems, and
fleets of wheeled robots in large indoor worlds. This page lists what the simulator lacks today
for both, with the current limit and the check that closes each gap. Each item
is a bounded phase under D30/D31; none is selected or implemented by this page.

Target workload: at least 200 differential-drive robots, each with one or two
planar lidars, in an indoor world of at least 100 m by 100 m built from Fuel
meshes, running headless at real-time factor 1.0 or faster on one machine.

## Embedding and distribution

| ID | Gap | Today | Done when |
| --- | --- | --- | --- |
| FW1 | Public embedding API: build a `Simulation` from a world, add systems, components, resources and startup configuration from another crate | `gz_sim_scene::load_world_with_runtime` and `Simulation::add_systems` exist but are not a documented or versioned contract | A documented API, semver-covered under D38, and an out-of-tree example crate built and run in CI against the tag |
| FW2 | Plugin claims: a downstream crate claims an SDF `<plugin>` name before load | `world_systems.rs` admits exact built-in names and rejects the rest | A world with a claimed plugin loads and lists it in `ClaimedPlugins`; an unclaimed unknown plugin is still rejected. The embedder schedules its system only when a record it claimed is present, which meets the D26 absence rule. Claims cover load, not runtime spawn |
| FW18 | Consumable releases: semver tags, no consumer `[patch]`, range dependencies, MSRV, aarch64 | 2.0.0 ships the patched crates as `gz-rapier3d-f64` and `gz-prost-derive`, uses range dependencies, and builds the example without a lockfile on MSRV, stable and aarch64 (`downstream.yml`); not yet tagged | The example crate builds from the tag with no `[patch]` and with a newer compatible `bevy_ecs`/`zenoh`; CI builds on MSRV, current stable and aarch64 Linux |

## Fleet scale and mobile robots

| ID | Gap | Today | Done when |
| --- | --- | --- | --- |
| FW3 | Fleet scale | `MAX_DIFF_DRIVES = 256` (`diff_drive.rs`), measured by the `diff_drive_fleet` example at about 10 µs per robot per 1 ms step up to 256; `MAX_CONTROLLER_OWNERS = 8` (`joint_controller.rs`) | Caps replaced by measured bounds; B03 fleet benchmark at 64 and 200 robots recorded and gated per release |
| FW4 | Kinematic mobile base: velocity-commanded body with acceleration limits that stops on contact, without full wheel dynamics | `command_base` (`mobile_base.rs`) moves a model of one link at a planar velocity, with acceleration limits, on the multifidelity engine; 200 bases step in about 0.26 ms (`mobile_base_fleet 200`). Physics keeps the vertical and a wall stops the base, which rests on a frictionless surface. Its odometry comes from `OdometryPublisher`. No `VelocityControl` plugin or command topic yet | 200 kinematic bases step within the target budget; contact stop and reset are tested |
| FW5 | Fleet lidar: 1080+ beams per scan, hundreds of sensors, BVH over static and moving geometry, optional GPU backend, scan period and delivery delay, range noise and `<laser_retro>` intensity | `MAX_PLANAR_BEAMS = 4096` and `MAX_PLANAR_LIDARS = 512`, CPU only. Scanners due on one step share a BVH over every collider and run on the task pool: two 1,080-beam scanners at 40 Hz on each of 200 robots add a mean of about 0.5 ms to a 1 ms step on 32 threads, 4.1 ms on one (`diff_drive_fleet 200 1000 1080`). They all fall due on the same step, so that one step in 25 takes 11 to 14 ms. Intensity comes from `<laser_retro>` on collisions, since rays meet collisions, not visuals. No delivery delay | Target workload's lidars run within budget; CPU and GPU backends agree on fixtures; timing and noise are configurable from SDF |
| FW6 | Warehouse worlds: mesh and compound colliders, typical Fuel models admitted | Bounded primitives; strict admission rejects other configurations | A reference warehouse world built from Fuel models loads and its static meshes collide |
| FW7 | Resource fetching: world from an http(s) URL; opt-in Fuel download on cache miss | `gz-sim-rs URL` and `LocalResources::read_world` load the world a Fuel URL names; `--fuel-download` downloads it and its models on a cache miss. Worlds outside Fuel do not load by URL | Both work behind an explicit option, outside the simulation step, with offline behavior unchanged by default |
| FW8 | Runtime world control: set real-time factor, reset, spawn, remove, list entities, set pose, set seed, run to a simulation time | Pause, exact multi-step, reset, remove, set pose, set real-time factor and run to a simulation time | Each request has a wire service with tests for success, refusal and effect on the next step |
| FW9 | Attach and detach (DetachableJoint) and a prismatic lift actuator carrying a payload | `attach_payload` and `detach_payload` (`payload_carry.rs`) carry a world-editable model rigidly with a link, set at a raised offset to lift it. This is a kinematic weld: the payload puts no force on its carrier. No SDF `DetachableJoint` plugin or wire service yet | A robot lifts, carries and sets down a model; reset restores both |
| FW10 | Battery with charge and discharge hooks and a contact-based charger | `LinearBatteryPlugin` (`linear_battery.rs`) drains by power loads an embedder sets and recharges on request; no state or recharge topics, no draining on joint commands, no contact charger | Drain from motion and idle, charge on contact, state published |
| FW11 | Proximity fields: polygon zones fixed to a link, evaluated against lidar returns or nearby shapes, reporting which zones are occupied | None | Zone occupancy is published per step and matches fixtures for both evaluation modes |
| FW12 | IMU bias random walk and wheel-odometry noise | IMU white noise only; no odometry noise | Seeded, deterministic noise for both, configured from SDF |
| FW13 | ROS 2 interoperability over Zenoh, compatible with rmw_zenoh: clock, scan, odometry, TF, IMU, velocity commands, many robots in one process | Clock, scans, odometry, transforms, IMU and velocity commands for any number of robots, each on its own ROS domain or under its own names; no services, actions or static transforms. See [ROS_BRIDGE.md](ROS_BRIDGE.md) | Nav2 can drive a robot in a reference world with unmodified upstream ROS 2 packages |
| FW14 | Viewer at fleet scale (gzweb-rs): hundreds of moving models, glTF meshes, a documented streaming contract | gzweb-rs is early | The target world streams to the browser at 30 Hz pose updates |
| FW15 | Occupancy map export: slice a world at a height to PGM and YAML, also as a build-time command | `--export-map` and `occupancy_map` ([OCCUPANCY_MAP.md](OCCUPANCY_MAP.md)), checked against small worlds written in the tests; no reference world has a fixture | Exported maps match fixtures for the reference worlds |
| FW16 | Recording: sensor and state streams to MCAP; record inputs and replay them | Scene replay for viewing only (M11); `--record-inputs` and `--replay-inputs` record and replay wire inputs. See [INPUT_LOG.md](INPUT_LOG.md). No sensor or state streams, and no MCAP | A recorded run replays to identical state at each step |
| FW17 | Fault injection at sensor and actuator boundaries (drop, freeze, offset, stall) | `set_sensor_fault` and `set_drive_stalled` (`faults.rs`): silence, a repeated reading or an offset on a lidar or an IMU, and a stalled `DiffDrive`, each from the next step until cleared. No other sensors or actuators, and no wire service | Each fault is requested at runtime, takes effect at a step boundary and clears |
| FW19 | Scripted actors: named bodies on sim-time paths with waits and loops, seen by sensors and contacts | `set_actor_script` (`actor_script.rs`) moves a kinematic model of one link and one primitive collision through timed waypoints on the multifidelity engine. Lidar sees it and it pushes what it meets; contact sensors do not load on that engine. No SDF `<actor>` | An actor follows its script on whole steps, lidar sees it, contacts report it, and reset restores it |
| FW20 | Timed command queue: requests applied at a sim-time moment, a command log that replays the run, streaming waits on a moment, step or command result | `Server::schedule_input` applies an input at a simulation time, and `Server::record_inputs` logs what a run took in ([INPUT_LOG.md](INPUT_LOG.md)). No timed requests over the wire, and no waits | The same timed commands land on the same steps at any real-time factor or under stepping; resending a run's log repeats it |
| FW21 | State hash every N steps and a tool that names the first step and field where two runs differ | `write_state` and `first_state_difference` (`state_log.rs`), and `--state-log` and `--compare-state-log` on the command line. See [STATE_LOG.md](STATE_LOG.md). Not on a running server yet | Two runs with the same inputs hash equal; a changed input is reported at its first differing step and field |
| FW22 | Admit the upstream `UserCommands` and `Imu` world systems, which upstream worlds commonly include | Both load as empty metadata and install nothing; `Sensors` also takes `<render_engine>ogre2</render_engine>`, upstream's default. Any other configuration is rejected | Both load as built-ins: `Imu` with the IMU sensors already supported, `UserCommands` with the world-control services (FW8); other configuration is still rejected |

## Order

FW1, FW2 and FW18 come first: every later item can then be checked by a
downstream crate, not only inside this workspace. FW3 and its benchmark come
before the other fleet items, so each one is measured against the same budget.
