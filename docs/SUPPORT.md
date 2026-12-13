## Current selected source work: R11 synchronized RGBD

R11 now integrates on Main `4f9ecae4bb6eb5f1cf939ffaacb75055cb251eea`,
including its unchanged soft-touchdown work. R10 remains accepted at
`c5ad39b34bf2dc64acf945a114071724c361f53f`; that was R11's original selection base.
Root adopted the independently Source-cleared contract and released implementation.
The third normal retired failed at strict coverage, with no failed test rows
in the twelve retained runtime channels. Its 32 controls and actual GPU/wire
oracles passed only as components; the full normal did not pass. Meaningful
camera and worker boundary regression Source is complete and independently
reviewed: 36 declarations retain all original assertions and strict gates, with
R11 production unchanged. Final documentation review precedes Root's next
consolidated required cycle. All three failed roots remain frozen; no successor result or
qualification is claimed. R11 remains unaccepted. Follow the [R11 contract](R11_SYNCHRONIZED_RGBD.md) for
implementation. It selects programmatic-only co-located 64 by 64 RGB + metric
depth from one completed GPU render, one worker/schedule/capture cohort, strict
both-image demand and truthful zero-skew, coincident K/P/frame calibration.
Preserve M71 independent pairs, scalar 320 by 240 and all one-slot/lifecycle guards.
Dependencies are accepted R7 and R10/current Main. No CLI, distribution, browser,
point-cloud, stereo, ROS 2 or larger-pair expansion. Existing exact-source gates
and applicable real software-Vulkan camera proofs remain mandatory; no inherited
browser waiver or passing result. Root owns integration and operations.
R10 is accepted on Main c5ad39b3; its geometry-only scope and the published
binary/package boundaries remain distinct. The versioned support matrix below
retains its historical text; R11 supplies no new supported runtime yet.

## Historical source checkpoint before R11 selection

<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Gazebo Rust 1.2 support

## Current source development: R10

The accepted R2–R9 source at Main `a2f7c607` adds bounded ContactSensor geometry,
explicit URDF loading/trees, exact-step control, the independent Python wire
client, scalar 320x240 cameras and a separate CPU/viewer installation profile.
Its owner-waived browser/control/shutdown proof remains unverified. These source
increments do not relabel the published 1.2 binary assets described below.

[R10](R10_COMPOUND_CONTACTS.md) is in development: up to two primitive collisions
per Rapier link and two contact sensors with truthful child geometry/identity.
R10 is not yet qualified or accepted. Its own strict Source/review/runtime/wire
and coverage/hosted/audit gates remain required; there is no force/torque claim.


Version 1.2 adds [walking on finite supports](measurements/local-manipulation/terrain-walk.md) to [level walking and repeated foot impacts](measurements/local-manipulation/walking-robot.md). A supported configuration
must satisfy its backend, feature, topology, geometry, rate and resource limits.
Parsing an SDF element alone does not establish simulation or wire support.
The matrix describes source capabilities; the package section identifies what
is selected for the 1.2 binary distribution. Release acceptance requires the
recorded checks and publication evidence for the exact released source.

| Area | Admitted behavior | Boundary and guide |
| --- | --- | --- |
| Local CPU physics | f64 rigid-body simulation, local multi-fidelity scheduling, articulated robot controls and contact observations; bounded XPBD deformable examples | Fixed, revolute, prismatic, ball, universal and screw joints belong to the admitted local robot configurations. They are not a common guarantee for every backend. [Run local robots](LOCAL_CPU_MVP.md), [robot examples](LOCAL_RIGID_ROBOT.md), [measurements](PHYSICS_RELEASE_ROADMAP.md) |
| Articulated foot contact | Configured local steps resolve multiple returns of an isolated passive ankle or refine the coupled robot during approach to a fixed horizontal plane. | The analytical comparison covers a box foot with a single hinge, zero bounce and sticking transfers. The full humanoid uses the native coupled solver and is qualified for the supplied walks. |
| Terrain and recovery | The local coupled solver refines approaching box feet against registered fixed boxes. The Bevy walking controller accepts 3,000–7,000 ms steps and a level starting deck. | Six measured courses include a 2.54° ridge, millimeter steps, friction changes, a timed push and one platform drop. No guarantee for arbitrary stairs, materials, speeds, disturbances or quadrupeds. |
| Rapier | Full-f64 solver with supported loaded shapes, joints and inputs | Scene admission remains selective. Local multi-fidelity articulation coverage does not expand Rapier topology support. [Initial scene contract](SCENE.md), [joint contract](JOINTS.md), [inputs](PHYSICS_INPUTS.md) |
| TPE | Selected model kinematics and overlap observations | Top-level unjointed model subset; no gravity acceleration or collision response. [TPE loaded worlds](TPE_SCENE.md) |
| SDF and resources | Validated world construction, semantic frames, local resources and cache-only Fuel includes; admitted primitive and local mesh paths | Unsupported configurations fail explicitly. No general SDF/plugin compatibility or online asset-download promise. [Local assets](LOCAL_ASSETS.md), [robot inputs](LOCAL_RIGID_ROBOT.md) |
| Simulation and systems | Integer simulation time, pause/step/reset, model removal; configured force and joint controllers, differential drive, joint-state, pose and odometry publication | Only loaded supported system records activate built-in systems. No dynamic Gazebo plugin loader. [Headless server](HEADLESS.md), [controller IO](M9_JOINT_CONTROLLER_IO.md), [odometry](M34_ODOMETRY_PUBLISHER.md) |
| Sensors | Bounded loaded IMU, altimeter, air-pressure, magnetometer, air-speed, CPU-lidar and logical-camera families, with their configured noise/rate/demand and lifecycle rules | Family-specific configurations and counts apply. Local physical contact observations do not implement the loaded ContactSensor wire family. [IMU](M4_IMU.md), [lidar](M7_CPU_LIDAR.md), [logical camera](M53_MULTIPLE_LOGICAL_CAMERAS.md), [sensor scheduling](SENSOR_SCHEDULING.md) |
| RGB and metric depth | Feature-gated `rgb-camera` source profile and separate renderer worker; finite calibrated 64 by 64 scalar and explicitly admitted paired camera paths | Independent mixed-pair demand/rates do not promise synchronized exposures or RGBD registration. Signed projection offsets are CameraInfo metadata, not physical stereo. Existing calibration, geometry, count, clipping and visibility limits remain. [Camera application](AUTOMATIC_CAMERA.md), [mixed pair](M71_DELIVERY.md), [projection offsets](M76_DELIVERY.md) |
| Optional GPU physics | `gpu-batch` source profile and local Vulkan compute courses | Requires the selected shader-f64 adapter/runtime and admitted scene. Hardware results apply to the recorded device and workload. [GPU package](LOCAL_GPU_PACKAGE.md) |
| Viewer and replay | Live/replay export to the separate gzweb-rs frontend; local robot journals and recorded trajectories | The browser renderer and physics backend are distinct. Playback does not prove physical accuracy or native-renderer image parity. [Run and replay](LOCAL_CPU_MVP.md) |
| Interoperability | Canonical protobuf schemas and retained golden payloads; declared topic/type/discovery metadata, services, commands, timestamps, rejection and lifecycle behavior | Only the configured finite wire contract is supported. No C++ headers, API, ABI, plugin SDK or native-client process requirement. [Wire contract](WIRE_INTEROPERABILITY.md) |

## Binary distribution

The 1.2 distribution selects the Linux x86-64 local CPU package and its maintained
robot/control/replay tools. Follow [installation and runnable tasks](LOCAL_CPU_MVP.md).
The artifact's build identity, checksums and release evidence identify its exact
contents and supported runtime. A checkout, compiler, C++ SDK or Ruby runtime is
not an installed CPU runtime requirement.

The CPU package does not imply an RGB/depth renderer worker, optional GPU course
binary, Vulkan driver or gzweb-rs frontend is bundled. Build or install each
separate profile using its guide. The historical `m70-preview` camera package and
`physics-mvp-v0.1.*` packages keep their original source identities and contents;
they are not relabeled as 1.2 binaries. Historical capability guides describe
those exact generations even when they use the word “Latest”.

## Retained limits and remaining work

Loaded ContactSensor wire publication remains unsupported. Local contact forces,
pressure studies and collision response are separate capabilities. The old
mixed-weld Rapier reference case is outside the current admitted loaded-world
contract; 1.2 does not claim that case has been fixed or qualified. These retained
feature intentions are not cancelled by the release boundary.

The release does not establish complete upstream test parity, arbitrary robot
accuracy, all Gazebo plugins, unrestricted SDF, physical stereo, RGBD registration,
point clouds, broad OS/GPU portability or distributed physics. Existing measured
step-size sensitivity and workload-specific accuracy limits remain applicable.
DART, MuJoCo and C++ product/client infrastructure are retired scope, not passing
checks. Historical reference data, provenance and original outcomes are preserved.

Earlier delivery documents retain historical source and qualification checkpoints.
Use this matrix for the 1.2 boundary, their detailed contracts for exact admission,
and the release's actual qualification evidence for pass/fail claims.
