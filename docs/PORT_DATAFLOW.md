<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Current simulator and viewer dataflow

Reviewed simulator `fb6d7e6c240505c589d7d9b59f12bfae18db8c53` and
viewer `b8420b395bc3928391530678746e5c4c70d1f436` on 2026-12-30.
This supplements the historical architecture proposal with current source
boundaries. It does not certify every configuration or a fresh runtime test.

```mermaid
flowchart LR
    SDF["Pinned sdformat / explicit URDF import"] --> Admission["gz-sim-scene: admission and lifecycle"]
    Fuel["Owner-maintained Fuel / local resources"] --> Admission
    Admission --> Physics["Rapier f64 / TPE / admitted local physics"]
    Physics --> Samples["Scene state and sensor observations"]
    Samples --> Server["gz-sim-server: canonical wire outputs"]
    Server --> Zenoh["Unmodified upstream Rust Zenoh"]
    Samples --> Camera["gz-camera-output: demand and acquisition"]
    Camera --> Worker["Bounded render protocol / worker / Bevy"]
    Worker --> Camera
    Camera --> Server
    Samples --> Bridge["gz-sim-cli: WebSocket scene/control bridge"]
    Bridge --> Viewer["gzweb-rs SimBackend / inbox"]
    Viewer --> Bevy["Derived viewer entities, poses and assets"]
    UI["Viewer controls and inspectors"] --> Viewer
    Viewer --> Bridge
    Bridge --> Admission
```

The diagram shows conceptual data ownership, not direct Cargo dependencies.
Authoritative simulation state is f64 with integer simulation time. Render poses
are derived. The server owns canonical publication/commands; the CLI bridge owns
its own admitted browser protocol. These are distinct interfaces. The viewer's
existing SimBackend seam is not evidence that a native Zenoh backend is complete.

| Boundary | Current source | Important constraint |
| --- | --- | --- |
| Loaded world and runtime create | [scene](../crates/gz-sim-scene/src/lib.rs), [create admission](../crates/gz-sim-scene/src/world_create.rs), [server creation](../crates/gz-sim-server/src/create.rs) | Prepare/validate before commit; startup and runtime domains differ. |
| Canonical wire | [server](../crates/gz-sim-server/src/lib.rs), [input log](../crates/gz-sim-server/src/inputs.rs), [wire contract](WIRE_INTEROPERABILITY.md) | Upstream Zenoh and consumer-generated protobuf bindings; no owned transport framework. |
| Camera acquisition | [camera output](../crates/gz-camera-output/src/lib.rs), [worker](../crates/gz-render-worker/src/lib.rs) | Demand, queue limits, acquisition time and worker lifecycle remain explicit. The embeddable worker runs in its own process; RGBD depth clips are applied to the returned depth image without clipping color. |
| Browser snapshot, assets and controls | [web bridge](../crates/gz-sim-cli/src/web.rs), [snapshot](../crates/gz-sim-cli/src/web/snapshot.rs), [socket](../crates/gz-sim-cli/src/web/socket.rs) | Bounded publication and acknowledged lifecycle operations; a displayed pose is not a physics assertion. |
| Viewer backend and updates | [SimBackend](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/crates/gz-bevy/src/backend.rs), [connection](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/crates/gz-bevy/src/connection.rs), [primitive integration](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/crates/gz-bevy/src/primitive/mod.rs) | Different supported backends/protocols must preserve reconnect, epoch and subscription ownership. |
| Viewer presentation | [current design](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/.agent/DESIGN.md), [UI design](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/design/ui/DESIGN.md) | Scene transforms, rendering and UI are derived consumers, not authoritative simulation state. |

The viewer already has reconnect/backoff, explicit Retry now, hierarchy and
inspectors, world-axis transforms, Fuel browsing/insertion, Collada loading,
playback controls and touch gestures. Preserve these implementations. Native
Zenoh controls, residual material/visual inspection, local axes, scaling,
additional displays and mobile qualification have separate Halyard children.
Do not reinterpret the original viewer roadmap's historical `0/8` as current fact.

## Existing measurement evidence

| Evidence | What it establishes | What it does not establish |
| --- | --- | --- |
| [B03 physics measurements](B03_PHYSICS_BENCHMARK.md) | The report's pinned reference/domain and recorded comparison | A new baseline measurement or permission to rebuild retired owned C++ infrastructure |
| [Walking terrain measurements](measurements/local-manipulation/terrain-walk.md) | The documented humanoid courses and settings | Arbitrary robots, stairs, materials or all-backend parity |
| [R36 cache-scope diagnosis](R36_CACHE_SCOPE.md) | Recorded hosted cache scope and observed miss/availability | Guaranteed warm cache hits or a controlled current speedup |
| [Viewer parity corpus](https://github.com/gazebosim-rs/gzweb-rs/blob/b8420b395bc3928391530678746e5c4c70d1f436/.agent/PARITY.md) | Recorded snapshot/protocol comparisons and explicit allowlists/ignored Fuel cases | Frame-time or memory performance parity, or a fresh pass for this release |

No new equal-work performance benchmark is claimed by this maintenance slice.
[Milestone 67](https://halyard-ai.com/natekoenig/GazeboRS/milestones/67) owns the
pinned same-world viewer benchmark: cold/warm readiness, frame p50/p95, pose
throughput and memory with matching settings and disclosed hardware. Historical
measurements keep their original source and limitations. Verification elapsed
time is reported separately from product performance and excludes no retries.
