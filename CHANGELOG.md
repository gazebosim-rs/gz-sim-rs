<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Changelog

Releases are semver git tags (D38). Earlier tags have no entries here; see
[DELIVERY_PLAN.md](docs/DELIVERY_PLAN.md).

## Unreleased

Added:

- ROS 2 bridge (FW13): the `gz-ros-bridge` crate relays the clock, planar scans,
  odometry, transforms, IMU, images, camera infos, joint states and text to ROS 2
  nodes that use `rmw_zenoh`, and velocity, boolean and number commands back, with no
  ROS installation. See [ROS_BRIDGE.md](docs/ROS_BRIDGE.md).
- Batteries (FW10): `LinearBatteryPlugin` loads with upstream's linear
  voltage model, power loads, recharge and `fix_issue_225`. A battery must state
  `<start_draining>`, since draining on the first joint command is not modelled,
  and power-draining topics are refused. `battery_state`,
  `set_battery_recharging`, `set_battery_draining`, `set_battery_power_load` and
  `set_battery_charge` read and drive it, also on `Server`; reset restores it. Its state and recharge
  topics are not served yet.
- `CollisionGeometry` holds the shape each collision declares, on collision
  entities, runtime clones included; reset restores it.
- Occupancy map export (FW15): `gz-sim-rs WORLD --export-map DIRECTORY` and
  `occupancy_map` cut a world's fixed collisions at a height into the PGM and YAML
  that ROS map servers read. See [OCCUPANCY_MAP.md](docs/OCCUPANCY_MAP.md).
- Mobile bases without wheels (FW4): `command_base` holds a model of one link at a
  planar velocity and yaw rate, within acceleration limits, on the multifidelity
  engine. Physics keeps the vertical. The linear limit bounds the base's push, to
  which a slope's pull can add downhill, so what it cannot move stops it. It costs
  about 1.3 µs per base per step, against 9 µs for a `DiffDrive` robot
  (`mobile_base_fleet COUNT`). `Server` exposes it.
- `OdometryPublisher` loads on the multifidelity engine, and on up to
  `MAX_ODOMETRY_PUBLISHERS` (256) models instead of eight.
- State logs (FW21): `write_state` writes every link, joint, battery and
  deformable particle at a step, with a hash, as text that reads back exactly;
  `state_hash` gives the hash alone and `first_state_difference` finds the first
  step and value where two logs part. `gz-sim-rs WORLD --state-log LOG` and
  `gz-sim-rs LOG --compare-state-log LOG` do both. See
  [STATE_LOG.md](docs/STATE_LOG.md).
- `run_to_sim_time` in `/world/<name>/control` runs to a simulation time and pauses
  there, as upstream (part of FW8).
- `gz-render-worker` is also a library: an application that embeds the simulator can build
  the program of its cameras from `gz_render_worker::run`.
- `/world/<name>/set_physics` sets the real-time factor a world runs at (part of
  FW8). It refuses another step size or gravity, which cannot change in a run.
  An embedder paces by `Server::real_time_factor`.
- `/world/<name>/create` and `/world/<name>/create_multiple` add models from SDF to a
  running world, as upstream's `UserCommands` (part of FW8). The reply says whether they
  were created, and why not. See [HEADLESS.md](docs/HEADLESS.md) for which models can be.
  An embedder calls `Server::create_model`.
- `/world/<name>/set_pose` and `/world/<name>/set_pose_vector` put models at poses
  while a world runs, as upstream's `UserCommands` (part of FW8). The reply says
  whether they were put there; upstream's says only that the request was queued.
  Models with joints are refused; sensors on the link move with it.
- Scripted actors (part of FW19): `set_actor_script` moves a kinematic model through
  timed waypoints, with waits and repeats, on the multifidelity engine. `Server`
  exposes it. A model of one kinematic link and one primitive collision now loads
  there without a `PrescribedMotion` plugin.
- Hardware faults (part of FW17): `set_sensor_fault` makes a lidar or an IMU fall
  silent, repeat a reading or read with an offset, and `set_drive_stalled` holds a
  `DiffDrive` model's wheels still. `Server` exposes both. A reset clears them.
- Input logs (part of FW16 and FW20): `gz-sim-rs WORLD --server --record-inputs FILE`
  writes each input that changes a world with the step it took effect on, and
  `--replay-inputs FILE` applies them on those steps again. An embedder uses
  `Server::record_inputs`, `take_recorded_inputs` and `schedule_input`. See
  [INPUT_LOG.md](docs/INPUT_LOG.md).
- `gz-render-worker` is also a library: an application that embeds the simulator can build
  the program of its cameras from `gz_render_worker::run`.
- `DynamicBackend::ray_caster` prepares the current collision poses for many
  rays, answered from several threads exactly as `cast_ray` answers them.
- On the multifidelity engine, a model takes up to 32 `JointPositionController`
  systems in upstream's default force mode, on its revolute and prismatic joints,
  and a world up to 64 in eight models. Only a model with a single hinge could
  have one before. A model with force controllers cannot take the prescribed tier,
  where they faulted the simulation.
- A model may have several `JointStatePublisher` systems that name different
  joints. Each sends its own message, on the topic and at the rate they share.
  `JointStateJointPublication` gains `plugin`.
- The multifidelity engine applies the `<friction>` of a revolute or prismatic
  joint's `<dynamics>` where it applies `<damping>`: in a model that also has a
  joint of a kind other than revolute and fixed. It used to be refused.
  A joint that friction holds still sags slowly under a load with a lever arm, most
  in a chain of such joints and at long steps; on a robot mounted to the world,
  `<additional_pgs_iterations>` of its `SwitchableArticulation` system reduces that.
  Such a robot cannot be parked while friction holds a load.
  `set_robot_joint_friction` sets friction on the engine.
- On the multifidelity engine, a model with a `DiffDrive` may have other links and
  joints of the kinds that engine loads, such as a lift or sprung castors. Only one
  ball caster was admitted. A fixed joint or damping still needs a joint in the model
  that is neither fixed nor revolute.
- The multifidelity engine enforces the `<velocity>` limit of a revolute or prismatic
  joint in such a model, also under a force controller. It used to be refused. A
  driven joint may travel a few percent below its limit, and one with a limit of zero
  is locked. Loaded chains of joints exceed their limits, by up to 75% for six hinges
  with a heavy tip at 1 ms, and more with a longer step. More
  `<additional_pgs_iterations>` reduces that. A `DiffDrive` limits its own wheels by its commands alone. Limits roughly
  double the time a small robot takes to step. `set_robot_joint_speed_limit` sets one on the engine.
- The collisions of one link may have different `<friction>` on the multifidelity
  engine, such as frictionless castors on a chassis. It used to be refused, and still is
  on a model with `ReducedScalarJoints` or `SwitchableArticulation`, or a prescribed
  one. `spawn_mixed_friction_link`
- A jointed link may have no collisions, or only ones masked out, on the multifidelity
  engine, such as a lift platform that only shows. It moves and weighs as authored,
  and nothing touches it. Models with `ReducedScalarJoints` or
  `SwitchableArticulation` still need one on every link. `spawn_untouchable_link`
  makes such a link on the engine.
  on a model with `ReducedScalarJoints` or `SwitchableArticulation`.
  `spawn_mixed_friction_link` makes such a link on the engine. A link whose sides
  differ and touch with flat faces turns too little, or not at all, unless friction is
  resolved per point (`--rapier-per-point-friction`); spheres and braking are exact to 1%.
  makes such a link on the engine. A `ContactMaterial` that names one is refused.
- A revolute or prismatic joint in such a model may have a finite `<effort>` without a
  controller. All efforts on it in a step, such as those of `ApplyJointForce`,
  controllers and `queue_joint_effort`, apply no more than that together.
  `set_robot_joint_effort_limit` sets one on the engine.
- All of these also hold for a model whose moving joints are all hinges, such as an arm,
  and such a model may have fixed joints. It is then solved as one
  robot. The limits of a joint that a `DiffDrive` or a controller drives do not make a
  model one, except a `<velocity>` under a force controller, which used to be refused.
- `weld_links` fixes two dynamic links to each other while a world runs, and
  `release_weld` lets go, as a gripper holds a box (part of FW9). The held link keeps
  its dynamics and loads the robot, unlike a payload of `attach_payload`. `Server`
  exposes both, and `touching_links` tells what a link touches. They need the
  multifidelity engine, and refuse links of reduced-coordinate models.
- The multi-fidelity engine takes mesh collisions: a static link's single mesh as its
  triangle surface, and any mesh that states `optimization="convex_hull"` as its convex
  hull, beside other collisions of a link too. `--convex-hulls` and
  `WorldRuntimeOptions::convex_hulls` ask for the hulls of all meshes of moving links.
  `spawn_link_of_parts` and `spawn_material_mesh_link` do both on the engine.
- A collision or visual mesh may have a `model://` URI, found on the resource paths as
  included models are. The meshes of an included Fuel model come from the cache.
  Applications pass `WorldRuntimeOptions::mesh_resources`.
  robot. The limits of a joint that a `DiffDrive` drives do not make a
  model one. A `<velocity>` under a force controller, which used to be refused, does.
- On the multifidelity engine, `JointController` and `JointPositionController` with
  `use_velocity_commands` drive the revolute and prismatic joints of a model, up to 32
  of them, beside controllers that command a force. Such a model is solved as one robot,
  with more solver passes for a longer chain and step, up to 128.
- Joints with heavy `<damping>` get more solver passes, up to 128, by their damping, step
  and inertia. Arms of them moved far too fast. Six joints with 100 N·m·s/rad on links of
  0.005 kg·m² take about five times as long to step as with 0.1.
- The `Sensors` system may be declared on a model, as robots described in URDF do, and
  on several. It serves the world, as upstream.
- `DynamicBackend::ray_caster` prepares the current collision poses for many
  rays, answered from several threads exactly as `cast_ray` answers them.
- An RGBD camera may have a `<depth_camera><clip>`, and a camera Gaussian noise without
  mean and deviation, which adds nothing. Robot descriptions often have both.
- Cameras show an OBJ mesh visual without a `<material>` in the materials of its file, as
  Gazebo does. It used to end the run.
- Collada (`.dae`) meshes load for collisions and in cameras, there also in the materials of
  their files.
- Cameras show the diffuse texture of Collada and OBJ meshes, from a PNG or JPEG file.
- Collisions of meshes leave out also triangles whose three corners are on one line, if an edge
  of another triangle or two of its own cover it.

Changed:

- Beside friction that an engine accepts, a collision's `<contact>` with the
  default masks and its `<bounce>` with a coefficient of zero load as omitted
  ones. Both used to be refused. Such a `<bounce>` conflicts with a `ContactMaterial`
  that gives the link a restitution. The restitution that a deformable or GPU
  plugin states for its own contacts applies whatever the `<bounce>`.
- Zero `<torsional>` friction beside `<ode>` friction loads on the engine that
  accepts the latter. It used to be refused.
- An `<atmosphere>` with the default values loads. It used to be refused.
- A model with a `DiffDrive` may start at any tilt, such as on a ramp. A pose had to
  be level to within 1e-12, which a saved world seldom is.
- Bodies slide over the edges within a flat mesh floor, on Rapier and multi-fidelity. A
  box stuck fast on a floor of 0.1 m tiles. Contacts on mesh surfaces change slightly.
- An OBJ collision mesh may name materials (`mtllib`, `usemtl`), as most exporters
  write them. They are ignored there, and still refused for visuals.
- An OBJ collision mesh may name materials (`mtllib`, `usemtl`) and have triangles with
  two equal corners, as exporters write them. Both are ignored; the web viewer still
- A collision or visual mesh may have a `model://` or `package://` URI, found on the
  resource paths as included models are. The meshes of an included Fuel model come from the cache.
  Applications pass `WorldRuntimeOptions::mesh_resources`.

Changed:

- Worlds with cameras can be edited: `/create`, `/create_multiple`, `/set_pose`,
  `/set_pose_vector` and their functions on `Server` no longer refuse them, nor do payloads
  and welds. `CameraServer` refuses to create a model that its cameras could not show; other
  owners of camera output do so with `Server::add_create_check`. `Error::CameraWorldEdit` is gone.
- A created model may name meshes on the resource paths. `Server::set_resources` takes
  `ModelResources`.
- A world runs up to 16 RGB and depth cameras of any mix and size, not only one or
  two of one kind, each in its own renderer process. `CameraServer::new_with_server_session`
  and `Server::with_external_cameras` take them, and `--camera-worker` needs no
  `--camera-mixed-pair` for one of each.
- `<sensor type="rgbd_camera">` renders: `<topic>/image`, `<topic>/depth_image` and
  `<topic>/camera_info`, the images of one render. Its `<topic>/points` is not served.
  `CameraOutputConfig` gains `depth_key`.
- Cameras render worlds with up to 4,096 visuals, not only 128.
- Cameras render worlds with lights, which used to end the run: directional lights with
  shadows, point and spot lights, the `<scene>`'s ambient light and background, and the
  diffuse, specular and emissive color of materials, in the colors of Gazebo with Ogre 2.
  See [AUTOMATIC_CAMERA.md](docs/AUTOMATIC_CAMERA.md#lights-and-materials).
- Cameras render plane visuals, from their front only.
- Cameras render mesh visuals: local glTF, STL and OBJ files, in the diffuse color of the
  visual's `<material>`. `SnapshotError` is no longer `Copy`.
- Depth and RGBD cameras render worlds with visuals behind them or before their near
  plane, which used to end the run. As in Gazebo, a surface between 0.9 of the near
  distance and the near plane reads `-inf`, and what is nearer is not seen. `RenderError::DepthNearClip` is gone.
- RGB and depth cameras, alone, as a pair or synchronized with a point cloud, take
  images of any size with sides up to 4,096 and at most 4,000,000 pixels, not only
  64×64 and 320×240. Pixels leave the render worker as raw bytes, protocol version
  10: rebuild `gz-render-worker` with the simulator. A `ZENOH_CONFIG` that states the
  drop waits must state [those of camera worlds](docs/ZENOH_IO.md#supported-tcp-candidate).
- An STL collision mesh may have attribute words, such as colors, and triangles with two
  equal corners on an edge of another triangle. Both are ignored; the web viewer still
  refuses a visual that has them.
- An OBJ collision mesh may name materials (`mtllib`, `usemtl`) and have triangles with
  two equal corners on an edge of another, as exporters write them. Both are ignored;
  the web viewer still refuses a visual that has them.
- A world loads up to 512 planar lidars (`MAX_PLANAR_LIDARS`), up from 8, each
  with up to 4,096 beams (`MAX_PLANAR_BEAMS`), up from 128. Scanners due on one
  step share an index of the collision poses and run in parallel, with the same
  ranges as before. The web viewer draws at most 128 evenly spaced beams of a
  denser scan. `diff_drive_fleet COUNT STEPS BEAMS` measures it.
- A server's per-tick drive checks no longer search the world once per robot,
  nor repeat a wheel binding check just made. A server with 64 robots steps
  about 1.9 times as fast.
- Lidar range noise no longer needs a zero minimum range. Noisy ranges clip to
  the declared minimum and maximum.
- Lidar scans carry intensities: the `<laser_retro>` of the collision each beam
  meets, or zero. The value is not limited to 0 to 2000 as in
  native rendering, and the element has no effect on visuals.
  `LidarSample` gains `intensities`, and backends gain `cast_ray_hit`, which
  names the body and collision a ray meets.
- The wheels of a `DiffDrive` carry their share of the robot's weight beside castors
  that are part of its chassis. The ground yielded far more under light wheels than
  under the heavy chassis, which left the weight to the castors, so a heavy robot
  slipped. It now yields as much under both, so such a robot sinks deeper: by about
  3 mm at 100 times the mass of a wheel, and more with a payload, since sinking follows
  the load. Its height then takes seconds to settle. Drives with a link heavier than
  their lightest wheel that rests on fixed ground move differently for it. Moving floors
  keep the old behavior. `set_support_mass` does the same for other bodies on the engine.
- A joint's `<physics>` may state SDF's default values, and a fixed joint may have an
  axis, which has no effect. `gz sdf` writes both when it converts URDF. Other
  `<physics>` values stay refused.

## 2.6.0 — repeatable warehouse operations

- Add bounded, versioned delivery jobs with physical outbound and return travel.
- Admit crossing requests in deterministic FIFO order, retaining ownership while
  occupied and reporting finite blocked or unfinished work.
- Record whole shifts, compare reset epochs and diagnose the first differing job,
  reservation or measured observation. Preserve existing warehouse commands.
- Retain the trusted review branch across releases so compatible branch-scoped
  compiler caches remain eligible; report actual cache availability and timings.

## 2.5.0 — coordinated warehouse traffic

- Coordinate two physical robots through a predefined shared conflict zone with
  deterministic exclusive reservations and yielding.
- Record actual zone occupancy, separation and obstacle recovery; terminate
  permanent blockage within a bounded simulation duration.
- Replay recorded traffic and reproduce coordination state after full reset,
  reporting the first differing simulation step and field.

## 2.4.0 — warehouse navigation and recovery

- Follow configurable bounded waypoint routes with physical turns, pickup and
  drop-off positions, arrival tolerances and explicit timeouts.
- Stop for lidar obstacles, resume after a temporary obstruction clears, and
  report persistent blockage without claiming delivery.
- Record clear, temporary and permanent obstruction scenarios; compare reset
  observations and replay actual robot, cargo and mission indicator poses.
- Reduce serial coverage-object decoding while retaining complete authentication,
  RAW evidence, strict coverage and all required qualification jobs.

## 2.3.0 — warehouse missions

- Run two sensed robots delivering kinematically carried payloads, with an
  obstructed-lane variant and visible mission state in gzweb recordings.
- Admit bounded simulation-step command logs; record requested and effective
  inputs and reproduce every observation after reset.
- Compare traces with first differing step and field diagnostics.
- Preserve the integrated payload-carrying and walking work and require every
  release commit to be contained in authoritative Main.

Added:

- Carried payloads (FW9): `attach_payload` moves a dynamic, world-editable model
  with a carrier link after every step, at its current or a given offset, until
  `detach_payload` releases it; reset drops every carry. The payload puts no
  force on its carrier. `Server` exposes both behind its world-edit checks.

Changed:

- `model_state` and `set_model_state` admit a single-link model with several
  collisions and visuals, such as a table. Templates and `model_visual_pose`
  still take one of each.
- A world loads up to 256 DiffDrive robots, up from 8, in the scene and the
  server (`MAX_DIFF_DRIVES`). Per-step drive checks no longer scan the whole
  scene for each drive, so a 200-robot step costs 1.9 ms instead of 4.2 ms.
  `cargo run --release -p gz-sim-scene --example diff_drive_fleet COUNT`
  measures it.

## 2.2.0

Added:

- A complete wheeled-robot course with mounted lidar, sensor-triggered braking,
  odometry observations, reset repetition and gzweb recordings. A finite Rust
  Zenoh client demonstrates the same range guard against the live simulator.
  See [the release scope](docs/R26_WHEELED_RELEASE.md).
- The accepted eleven-step terrain walk cushions three placements ahead;
  the last landing retains its load time with lower peak impulse and less
  travel on both feet. This extends the ten-step work in 2.1.0.

Changed:

- Compiler-cache retention counts hardlinked executable bodies once and keeps
  their Cargo aliases together under the existing byte limits. This preserves
  more reusable outputs without expanding cache budgets or removing checks.
  See [the measured limits](docs/R26_BUILD_CACHE.md).

## 2.1.0

Added:

- An ideal demand-activated force/torque sensor on one world-mounted Rapier
  fixed joint, with measured six-axis reaction impulses and wire lifecycle
  checks. See [the supported scope](docs/R16_FIXED_FORCE_TORQUE.md).
- A sensed-terrain walker can cushion a returning foot with two planned
  placements ahead and use its measured footprint to steady the final landing.
  The `terrain_walk` example supports up to twelve placements.
- Worlds may declare the `Imu` and `UserCommands` world systems, and give
  `Sensors` the upstream default `<render_engine>ogre2</render_engine>`. Each
  is metadata only: IMU sensors and world controls already run without them.
- `LocalResources::with_downloading_fuel` and the CLI's `--fuel-download`
  download a Fuel model include the cache misses, with its dependencies,
  instead of failing. Cache-only lookup stays the default.
- `gz-sim-rs URL` and `LocalResources::read_world` load the world a Fuel URL names
  (FW7), from the cache or, with `--fuel-download`, from the server.
- A collision `<surface>` that only sets `<torsional><coefficient>0` loads
  on every engine as an omitted surface. No engine models torsional
  friction, so it states what they already do. Fuel's warehouse models and
  ground planes carry it.

Changed:

- Verification compiles owned Python source before expensive tests and coverage,
  so syntax errors fail early without executing test modules. Staged checks use
  the exact exported index. All existing regression and coverage gates remain.
- CI reuses renderer compiler caches, distributes complete test workloads, and
  streams authenticated coverage objects. Timing is reported without a promised
  whole-run speedup.
- `gz-sim-proto` builds from a committed descriptor and needs no `protoc`.
  Setting `GZ_SIM_PROTO_PROTOC` regenerates the descriptor with that compiler
  and checks it against the pin.
- `DiffDrive` drives its wheels the same way on every engine: torque-capped
  velocity servos, the plugin's acceleration limits, and Gazebo's one-tick
  command delay. On the default Rapier engine a robot now reaches a commanded
  speed within its acceleration limits instead of over tens of seconds.

## 2.0.0

Breaking:

- `LoadError` is `#[non_exhaustive]`; match it with a wildcard arm.
- The patched Rapier and prost-derive are the packages `gz-rapier3d-f64` and
  `gz-prost-derive`. A downstream crate builds without `[patch.crates-io]`.

Added:

- Downstream embedding (D36): `gz_sim_scene::sdformat` re-export,
  `WorldLoadOptions` and `PhysicsEngine` implement `Default`, and an
  out-of-tree example in `examples/embedder` that CI builds on the MSRV and
  current stable, on x86-64 and aarch64 Linux, without a lockfile.
- Plugin claims (FW2): `WorldRuntimeOptions::plugin_claims` lets an embedder
  claim exact SDF `<plugin>` names; claimed plugins load and are listed in the
  `ClaimedPlugins` resource instead of being rejected.

Changed:

- Dependencies use compatible ranges instead of exact `=` pins, so a consumer
  resolves current patch releases. `Cargo.lock` still fixes CI.
