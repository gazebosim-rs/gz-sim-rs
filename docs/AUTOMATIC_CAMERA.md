<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->
# Programmatic loaded-camera application

`CameraServer` in `gz-camera-output` composes the existing headless `Server` and
single-camera output pump. A recognized, bare
`gz::sim::systems::Sensors` / `gz-sim-sensors-system` record and one to 16
supported loaded cameras are required: `CameraServer::new_with_server_session` takes
any mix of RGB, depth and RGBD cameras, `CameraServer::new` one. Each camera that has an
image subscriber runs its own renderer process, and one that fails ends the run.
The simulation loop publishes the images: on a workstation with 16 cameras, 30 images
of 640×480 a second from each halved its speed, and it paused 0.7 s for the renderers
to exit on a reset. Two cameras whose topics lack `<camera_info_topic>` may derive the
same one, which is refused. A camera has one of the supported
[image sizes](CAMERA_CALIBRATION.md#image-sizes) and the existing calibration,
visual and capture limits. Camera metadata
without that world intent retains the manual API; it does not activate output.
As upstream, a Sensors record on a model, where a robot described in URDF has it,
serves the world. Several models may have one. Unlike upstream, it stays when the
model is removed. Two records on the world, and any
payload but `<render_engine>ogre2</render_engine>`, are refused in this first
application slice. These are scope limits, not native-invalid input.

The ordinary Server refuses configured camera execution with
`CameraOutputRequired` before creating world IO. A configured empty world stays
headless. `with_external_camera_output` is an explicit ownership contract for the
validated camera ID, and `with_external_cameras` for all those of a world, not a
renderer inside Server. Only the camera crate
depends on Server; neither default Server nor CLI gains a rendering dependency.
CLI ownership and full native Sensors/Manager behavior remain pending.

## RGBD cameras

An `rgbd_camera` renders color and depth at once. Its `<topic>`, or by default its
scoped name, is the parent of its topics, as in Gazebo: `image`, `depth_image` and
`camera_info`. Both images have the same stamp, frame and calibration, and an image
without a subscriber is not sent. Its `points` topic is not served; a node such as
`depth_image_proc` can derive the cloud. Skewed intrinsics without a `<projection>` are
refused. The color image is not antialiased, since its pixels are those of the depth
image.

Depth is `+inf` where nothing is seen or beyond the far plane, and `-inf` where a surface
is before the near plane, where the color is the background's. Like Gazebo's, the
camera renders from 0.9 of the near distance: what is nearer still is not seen.
The `<depth_camera><clip>` of an RGBD camera clips the depth image further, and the color
image not at all. Other cameras ignore it, as upstream.

## Plane and mesh visuals

Cameras render box, cylinder, sphere, ellipsoid, plane and mesh visuals. A plane is a
rectangle that shows from the side of its normal only, as in Gazebo, and its normal must
not be zero. A mesh is a whole local `.gltf`, `.glb`, `.dae`, `.stl` or `.obj` file of
triangles, of at most 16 MiB; a `.dae` may have polygons too. An STL or OBJ may have
131,072 vertices and 262,144 triangles, the others eight times as many. A triangle shows
only from its front, as a closed shape needs.

A Collada (`.dae`) file has its unit applied and its up axis not, as in Gazebo. One with
skinned meshes is refused.

A visual must have a `<material>`, whose diffuse color the mesh has. Only an OBJ or
Collada mesh may go without: as in Gazebo, it then has the materials of its file. An OBJ
has them in the `.mtl` files that it names, which must be in or below its directory.
Diffuse, specular and emissive colors show, the roughness (`Pr`) of an OBJ, and a
diffuse texture. Other textures, transparency, metal (`Pm`), constant shading and faces
of an OBJ without a material are refused. Faces of a Collada file without one glow
white, as in Gazebo. A file may have 4,096 materials, and each that a face has counts as
a visual. Colors, materials and textures of other files are not used.

A texture is a PNG or JPEG of at most 16 MiB and 8,192 pixels a side, and those of a
file may have 64 Mi pixels together. The process of each camera holds its own copy, of
5.3 bytes a pixel, and more while it loads. The file must be in the directory above that
of the mesh, in the directory of the model or ROS package, or below either; one not found from the mesh is
sought in `../materials/textures`. A missing one is an error, where Gazebo shows the
mesh without it. It repeats beyond its edges, and its alpha does not show. As in Gazebo,
a greyscale image without alpha, and any image of 16 bits a channel, gives amounts of
light, not sRGB colors. A texture multiplies the diffuse color of an OBJ and replaces
that of a Collada file. An OBJ material with one but without `Kd` has a diffuse color of
0.6; in Gazebo that holds only until a material of the file has a `Kd`, and later ones
are black.

The web viewer refuses a mesh visual that has a `<material>`, an OBJ that names materials,
and every `.dae`, so a world with any of these cannot have both a camera and the viewer.

The renderer of each camera reads a file when it first sees it, and again when it starts
again, as after a reset. A file that cannot be read ends the run with its name.

A world with cameras may have 4,096 visuals, and one that is also shown in the web viewer 128.
Every image reads all visuals of the world between two steps: about 0.3 ms for 4,000 boxes, and
3 ms for 4,000 meshes.

## Lights and materials

If the world has a `<light>`, color images are lit as Gazebo's with the Ogre 2 engine, and
most pixels differ by at most one level of 255. They show:

- directional, point and spot lights, up to 16, with their diffuse and specular color,
  intensity, attenuation, cone and falloff;
- shadows of up to 10 directional lights, up to 500 m from the camera;
- the diffuse, specular and emissive color of each material;
- the ambient light and the background color of the world's `<scene>`.

As in Gazebo, a material's `<ambient>` and `<shininess>` change nothing, nor does the
constant attenuation of a light. A visual casts no shadow with `<cast_shadows>false`, nor
does the back of a plane, but one that the camera's `<visibility_mask>` hides does. A light
without range shows nothing, nor does a spot without a cone, or with one of more than half a
turn or an inner angle above the outer.

Some things differ from Gazebo. It keeps the shadows of eight directional lights and drops
the rest with a warning; here an eleventh light with shadows, or a seventeenth of any kind,
ends the run. A light with `<light_on>false` is off. An ellipsoid is
shaded by its true surface. A mesh has flat triangles, also where the normals of its file
would make it look smooth.

A world without a light shows each visual in its plain diffuse color on a dark background,
while Gazebo still has the ambient light. An emissive color is refused there. Point and spot
lights that cast shadows end the run, as do transparent, textured and physically based
materials. Shadows need a Vulkan driver with depth clip control; a camera of a world with
them stops without it. Far from the camera they are coarse. A depth camera sees no lights,
so it takes any.

An application that embeds the simulator can ship its own renderer program: one whose
`main` is `gz_render_worker::run()`, built from the same revision, with its absolute path
in `CameraServerOptions::worker_path`.

## Preparation and ownership

Construct from a loaded `Simulation`, `ServerOptions`, explicit world Zenoh
configuration, command budget and borrowed `CameraServerOptions`. Pure preflight
validates world intent, camera count, public identity, scoped hierarchy, topics,
loaded frame, calibration, bounds and operator worker path. Camera IO is prepared
before Server construction; construction failures release that prepared IO.
This is not an atomic network-advertisement guarantee.

With no configured camera, the application retains no camera runtime, Session,
writer scope, schedule, endpoint, worker path or callback. Its advancing path
skips camera dispatch. With a configured camera, existing declarations advertise
the image and camera-info topics. Image interest alone starts the existing
out-of-process renderer. Info-only publication uses the existing CPU packet path;
this ownership choice is not proof of native info publication without a renderer.

Every preparation, update, pump, retirement and destruction belongs **outside the
critical step**. They can resolve Zenoh state, spawn/join a worker or close a
Session. The Server raw tick remains the explicit critical-step API. Camera work
uses no registered Bevy callback or second scheduling algorithm. The application
reads committed `UpdateInfo` through the existing `ScheduledCameraOutput`.


`camera_demand(&mut self)` observes `(image, camera_info)` matching on the actual
current declarations without advancing time, cadence or sequence. It returns
`None` for an absent owner, and applies the same terminal, pending-reset and
identity/epoch retirement checks as pumping. It belongs outside the critical
step and can retire invalid native state. Matching remains advisory; actual
native receipts establish delivery.

One acquisition per camera remains the bound. A full update may advance physics before a
camera error such as Busy. The error is returned; no capture or frame is silently
retried. Phase consumption follows the existing scheduler, including no-demand,
partial-info, failure and pause semantics. Explicit steps while configured paused
are governed by their committed nonzero dt, not by the configured pause flag.

Normal removal retires the camera family. Identity, topology, metadata or name
replacement invalidates the old output rather than rebinding it. An accepted
pending reset makes `pump` retire old output and return `IoPreparationRequired`
before the Scene epoch changes. An update that accepts reset during its raw
Server tick also retires before its camera phase and returns the same typed
error; its already-committed physics/counters are preserved. Explicit
`prepare_io` commits reset and rebuilds
from restored metadata using borrowed operator options. Committed preparation
errors release old output before returning; there is no stale-frame publication.
Shutdown through either application or exposed Server is terminal for camera
work even though the preserved Scene and epoch remain inspectable. Dynamic
camera insertion/registration is outside this loaded-world slice.

## Native mapping and current evidence

The selected native default server configuration does **not** include Sensors.
SimulationRunner may merge operator/default plugin settings. The bounded CPU
constructor probe observes the selected default three systems and a fourth
Sensors system only with explicit Sensors configuration; it executes no frame.
Duplicate world records and unknown payload are accepted by that reference and
are explicitly outside the Rust admission domain above.

Native Sim `RenderUtil::AddNewSensor` supplies a world-stripped scoped sensor
name and, when topic is empty, the typed world/model/link/sensor path plus
`/image`. `CameraSensor::Load` normalizes that topic. Explicit camera-info topic
is normalized separately; an empty or invalid override derives a sibling
`camera_info` from the normalized image **before** transport remap/namespace.
Each resulting topic receives exactly one `ServerOptions::topic_key` mapping.
Loaded frame precedence uses the existing checked helper; an explicitly empty
frame remains subject to the existing constructor refusal.

The CPU metadata probe covers the two unchanged native camera fixtures plus six
supplemental topic cases, with captured expanded compiler argv, dependency
selection and mapped libraries. The separate immutable-image activation probe
covers eight zero-step constructor cases. Source pins are Sim
`71c60db31fddd5c98d2aa689e9a2cccb3548a0a3`, Sensors
`8ddf4c17be8a434c51b51d5be7c866fb69aaa54f` and SDFormat
`1249805d9fceeff94ca1fe63e26ab9c051cea24e`. The checked-in [probe record](../reference/automatic-camera-native.json) binds
the historical topic and activation programs
(`loaded_camera_topics.cc` and `loaded_camera_activation.cc` in the frozen
`f6877006` source),
all sixteen exact inputs/results, expanded compiler flags and mapped libraries.
Its paths are explicitly projected aliases; full actual argv, dependency files
and raw byte/hash records remain privately under `artifacts/render03-single-camera`.
The owned C++ programs and their dedicated capture infrastructure are removed
under the expanded D34 instruction; the record, captured data and existing Rust
oracles remain unchanged. No compiler/SDK replay or new pass is selected.
The recorded ELF hashes identify those captures, not portable cross-host golden binaries. They establish
metadata/activation facts only, not native Scene rendering, Update/RenderUtil
execution, info-only image-free rendering, full original-case credit or physical
GPU parity. Native camera `set_rate`, full always-on/trigger behavior, Manager,
CLI integration and broader RENDER-03/SENSOR-05/ACT-01 remain open.

Focused CPU qualification passes 52 CameraOutput, 166 Server and 64 Scene
library controls plus selected Clippy. A first new-test host-port failure
(46/49) remains separately recorded; independently reviewed namespace isolation
preserves every predicate and default suite threading. Three software-worker
lifecycle cases and two shared native-helper controls pass. The unchanged C++
subscriber also passes separately through this wrapper's default-derived,
once-remapped topics and explicit loaded frame: exact first 1ms Image/CameraInfo,
RGB pixel/type/header/sequence checks, exit zero and empty stderr.

Two earlier 5/6 worker outcomes remain separately retained. A downstream Peer
matching witness was invalid under the selected routing contract; the application
now exposes `camera_demand` on its own declarations. That advisory observation
adds no sample, listener or worker, and does not acknowledge delivery. The next
attempt proved delivery but failed a strict stderr assertion on native interface
fallback warnings in the isolated loopback namespace. Child-only `GZ_IP=127.0.0.1`
provides the actual interface explicitly, preserving all assertions and backend
selection. Only the corrected C++ case was replayed: these are composed passing
proofs, not a fresh single-batch 6/6 claim. Actual native stdout/stderr/status and
compiler/library provenance are retained together under the private worker
capture. Independent final source and composed-evidence review passed. The candidate based on
Main `3d290ee` preserved collision density and Sensors intent together across
reset. The first integrated normal hook failed CameraOutput's strict region
coverage gate at 1267/1365; its failed stage is retained and no commit was
published. The repair added meaningful lifecycle and identity/hierarchy controls,
independently reviewed on Main `ce071305`, without changing production behavior,
retained assertions, deadlines or coverage policy. The complete normal hook,
exact hosted run `41307067791` and independent official source/profile/native
audit passed before Main `e0b1f6b` publication: 832 headless, 509 renderer and 237
tooling checks. The
existing renderer timeout history and unchanged lifecycle deadlines remain part
of qualification; no new retry, timeout relaxation or coverage exclusion applies.


| Original native case | Bounded mapping; remaining assertions |
| --- | --- |
| `CameraSensorTest.ImagesWithBuiltinSDF` | Unchanged fixture CPU Load metadata only. Its 256×257 images and forced inactive updates are not completed by this 64×64 path. |
| `CameraSensorTest.CustomCameraInfoTopic` | Original topic preprocessing plus separate Rust CPU packet receipts. Native image rendering and complete case parity remain open. |
| `SensorsFixture.HandleRemovedEntities` | Actual loaded default-topic source and zero-step activation; Rust one-camera removal/cancellation controls. The native multi-family Manager test remains open. |
| `SensorsFixture.UpdateRate` | Existing native Sensor-clock/scheduled-output phase contract reused. Multi-family scheduling and camera `set_rate` remain open. |


To reproduce the native observations, materialize each record's exact `input_xml`,
compile its checked-in program using `command_path_projected` with the declared
filesystem aliases resolved to the selected source/build/install roots, and run
its recorded case arguments with the allowlisted backend/configuration settings.
Change only capture/source/output filesystem locations; keep compiler flags,
header order and library selection. The topic program intentionally supplies
`SetName`/`SetTopic` only for its explicitly labeled supplemental case. The
activation program runs inside the recorded immutable image and never invokes
Run/RunOnce. Compare structured results, loaded library identities and source
pins; a new build's ELF hash is its own provenance, not presumed equal to this
capture. Full dependency/raw command data remains in the private capture named
by the record hashes.
