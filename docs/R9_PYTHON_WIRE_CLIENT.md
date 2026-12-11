<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R9: independent Python wire client

Selected for implementation on 2026-12-10, at most five working days including review and mandatory verification. Original failed runtime evidence is preserved. This is one bounded external Python example, not a new transport or message runtime. Target the immutable accepted 1.0 server commit `13d674dde599afb8f93580b9e2168053c55e05bb`; R8 and its CPU/viewer packaging are not prerequisites. The isolated preparation checkout is `gz-sim-next-major-wire-client-20261210`; the bounded implementation is selected; qualification remains pending.

## Candidate dependency closure

Keep server Rust Zenoh unchanged. Both accepted 1.0 and current Cargo.lock pin `zenoh 1.8.0`, crates.io checksum `7717b0e6a0a3463680b70e567496a7e26f10dbc2584fd79af922a530f596fcf0`.

For CPython 3.12 on Ubuntu 24 x86_64, propose these unmodified upstream artifacts:

| Role | Exact artifact | Published bytes / SHA-256 |
| --- | --- | --- |
| Python transport | `eclipse_zenoh-1.10.2-cp39-abi3-manylinux_2_17_x86_64.manylinux2014_x86_64.whl` | 10,324,413 / `cd3c922c9f018568f9c7c8747f1aad81b646f5d8e98cc24bfa4aa160f35cdb96` |
| Python protobuf runtime | `protobuf-6.33.5-cp39-abi3-manylinux2014_x86_64.whl` | 323,465 / `cbf16ba3350fb7b889fca858fb215967792dc125b35c7976ca4818bee3521cf0` |
| Generation only | `protoc-33.5-linux-x86_64.zip` | GitHub displays 3.4 MB / `24e58fb231d50306ee28491f33a170301e99540f7e29ca461e0e80fd1239f8d1`; exact byte count not yet retained |

The two wheel tags are candidates for CPython 3.12/glibc x86_64, not proof of successful import or DSO closure. Their PyPI JSON declares no additional Python requirements. PyPI records uploads without Trusted Publishing/provenance. Exact URLs, upload timestamps, Python requirements, yanked flags and complete file inventories are retained in the retained research metadata JSON files. These are decoded official web metadata, not downloaded wheel bodies. [Zenoh 1.10.2 files](https://pypi.org/project/eclipse-zenoh/1.10.2/#files), [protobuf 6.33.5 files](https://pypi.org/project/protobuf/6.33.5/#files).

The inspected 1.8.0 JSON has 13 files, including a Linux x86_64 `cp38-cp38` wheel but no Linux x86_64 CPython-3.12-compatible wheel. This absence claim is limited to that exact retained file table; it is not an assertion about all repositories or historical uploads. Its sdist would introduce a Rust/maturin build, outside this binary-wheel proposal. Python 1.10.2 against Rust 1.8.0 needs actual wire qualification; matching product names or major versions do not establish compatibility. [Zenoh 1.8.0 file metadata](https://pypi.org/pypi/eclipse-zenoh/1.8.0/json).

Choose current maintained-generation inputs rather than newly adopting old gencode: the official v33.5 source identifies its Python runtime as 6.33.5. Protobuf lists Python 6.33.x as maintenance-supported through 2027-03-31 and recommends regenerating when updating. The compiler stays build-only, separate from the existing simulator's pinned 3.21.12 generation; no simulator generator or Rust dependency changes. [Compiler artifacts](https://github.com/protocolbuffers/protobuf/releases/expanded_assets/v33.5), [matching Python version](https://raw.githubusercontent.com/protocolbuffers/protobuf/v33.5/python/google/protobuf/__init__.py), [support policy](https://protobuf.dev/support/version-support/).

## Canonical generation and upstream API

Use the consumer-owned canonical sources identified by `crates/gz-sim-proto/schema-source.json`: schema-only release `d030d06e7d2b83bdd251a24a6e851605ee35a633`, upstream `89c0c3d1474f545cb889335daf930bfdab6ab852`, 216-file inventory SHA `4762e2101674aa2cdd3a6518f8a71a50acde2ce417452e46b44f42e9d02c1d39`. Verify the selected original bytes against that inventory before generation.

The exact eleven-file import closure for the five required roots is:
`boolean.proto, clock.proto, header.proto, pose.proto, pose_v.proto, quaternion.proto, time.proto, twist.proto, vector3d.proto, world_control.proto, world_reset.proto`, all under `gz/msgs/`. None imports Google Any. Generate all eleven with standard `protoc --proto_path=SCHEMAS --python_out=GENERATED`; compiling only the five roots does not generate their imported Python modules. Retain compiler/archive identity, all input/output hashes and generator channels/exit when actually authorized. The generated `gz.msgs.*_pb2` modules need only the pinned protobuf runtime; no grpcio/grpcio-tools, ROS, Gazebo SDK or handwritten codec is needed. Preserve schema and dependency licenses.

Use the tagged 1.10.2 upstream API: `Config.insert_json5`, `with zenoh.open(config)`, `declare_publisher().put(bytes, attachment=...)`, `declare_subscriber`, `ZBytes.to_bytes()`, and `session.get(key, payload=bytes, timeout=...)`. Check `reply.ok is not None` versus `reply.err`; parse canonical generated messages with `ParseFromString`/`SerializeToString`. Bound callback retention, payloads, query timeout and whole example duration; retain declarations through use and close the session. No custom transport abstraction is needed. [Tagged API declarations](https://raw.githubusercontent.com/eclipse-zenoh/zenoh-python/1.10.2/zenoh/__init__.pyi), [publisher example](https://raw.githubusercontent.com/eclipse-zenoh/zenoh-python/1.10.2/examples/z_pub.py), [query example](https://raw.githubusercontent.com/eclipse-zenoh/zenoh-python/1.10.2/examples/z_get.py).

## Exact server seams and acceptance boundary

Read against actual `options.rs::qualified_name`, `world_io.rs`, `lib.rs::apply_control` and `examples/drive_command.rs`; accepted-1.0 control code has the same selected semantics. With nonempty explicit partition P, no remaps and the M8 world `default`, keys are `@/P@/model/robot/cmd_vel`, root `@/P@/clock`, world `@/P@/world/default/clock`, `@/P@/world/default/pose/info` and `@/P@/world/default/control`. Use an explicitly owned TCP endpoint and unique nonempty partition containing no other server/publisher, no client listener and multicast/gossip disabled. Root-clock preparation suppresses this server's root publisher if another root-clock owner is discovered; do not borrow an unrelated publisher. Do not depend on default hostname/user partitions, discovery timing or the manual demo.

Twist uses linear.x in m/s and angular.z in rad/s, raw protobuf and attachment `gz.msgs.Twist`. Both Clock topics and Pose_V carry their full-name attachments. WorldControl receives protobuf on the exact query key and returns Boolean protobuf on that key; the current reply does not attach a Boolean type label. Do not invent an encoding label, JSON envelope or mandatory reply attachment. Clock.sim and Header.stamp are integer simulation time. No new epoch identity should be inferred from these messages.

Pose_V carries parent-relative LocalPose values, leaf names and IDs, with one aggregate Header stamp; it does not carry parent IDs or world-space positions. For this pinned M8 fixture, resolve the uniquely named `robot` model and `base_link` link to unique observed IDs at the initial cut, retain those IDs, and compose the explicitly authored world→robot→base_link hierarchy at each observed cut. Compose position and quaternion rotation in metres, using the known identity world frame; refuse missing, duplicate or changed identities. The physical forward/turn oracle uses that composed base-link pose. A `chassis` visual's local pose is not body displacement, and wheel-encoder odometry must not be substituted for physical motion. Arbitrary-world hierarchy recovery is outside this example.

Initial scope should demonstrate paired root/world Clock and Pose_V reception, bounded forward/turn Twist plus explicit zero, pause/unpause and reset.all with true Boolean admission and independently observed subsequent state. From an observed paused paired-clock baseline, preserve three sequential `WorldControl(pause=true, multi_step=1)` queries: after each true Boolean, independently observe the exact corresponding cut on BOTH Clock topics before issuing the next query. M8's authored step is 1,000,000 ns, so the three cuts must be baseline+1 ms, +2 ms and +3 ms, with matching root/world Clock payloads for each cut. Boolean true is admission, not a completed-step receipt; delayed, missing or mismatched clock cuts fail. This protobuf-service oracle needs no R4 JSON receipts. Unsupported seed/run_to_sim_time must return false; malformed, unavailable-peer, wrong-partition/type and deadline cases need meaningful negative controls without replaying mutating requests after uncertain outcomes.

Before acceptance, retain the actual two wheel bodies and compiler archive, verify the published hashes, inspect wheel metadata/licenses and ELF/DSO closure, generate/import the eleven modules in a fresh Python3.12 environment, and qualify these exact Python/server versions across real upstream Zenoh. Compare canonical/golden bytes and real physical/clock/control outcomes; prove bounded cleanup on success and failure, with old demo ports untouched. The failed first current-server attempt retains compiler archive/executable identities, Python version, generation/import and native-closure observations. These are partial retained observations from a failed application attempt, not successful application compatibility or installed-client qualification. Full qualification remains pending.

## Retained research metadata cards

These local research cards are retained under artifacts/next-major-integrated/next-wave-design/ in the integration checkout; they are not adjacent installed runtime inputs. They preserve complete decoded official version metadata. The hashes below identify that research text, not remote HTTP representations or wheel bodies. Runtime installation uses the exact artifact URLs/hashes and schema inventory in the tracked client inputs.

| Adjacent file | Bytes | SHA-256 |
| --- | ---: | --- |
| `wire-client-pypi-eclipse-zenoh-1.8.0.json` | 20,149 | `e88d449679bd278857e39e570b7803b21cce6040300b6a7b74a2543b05e21b54` |
| `wire-client-pypi-eclipse-zenoh-1.10.2.json` | 16,564 | `4f47174990e0cbda8bc2429d7a93edbe9d0357e00b5a0d816dc0335697ef5d87` |
| `wire-client-pypi-protobuf-6.33.5.json` | 9,571 | `19e09d4d29307b937e948d3bdd09d3842ec26b33fa53f7243d1f1fc793f31c6b` |

Official metadata endpoints: [Zenoh1.8.0](https://pypi.org/pypi/eclipse-zenoh/1.8.0/json), [Zenoh1.10.2](https://pypi.org/pypi/eclipse-zenoh/1.10.2/json), [protobuf6.33.5](https://pypi.org/pypi/protobuf/6.33.5/json). Absence and tag selection above use these complete tables, not the abbreviated HTML view.


## Ownership and acceptance

The client requires an explicit loopback endpoint and nonempty partition; it
never starts/stops a server or targets the protected demo by default. Direct
upstream APIs and generated messages are the entire client boundary. Preserve
canonical raw samples/commands, integer stamps, actual query outcomes and bounded
callback/output/deadline behavior. Boolean true is admission; each of the three
single-step mutations must also produce its independently witnessed exact next
paired-clock cut. Lost replies remain unknown and must never trigger a blind
mutation retry. Compose the known M8 model/base_link hierarchy for physical
motion/reset; leaf/visual-local poses or encoder integration are not that proof.

The bounded acceptance includes a fresh Python3.12 environment with the exact
pinned wheels/generated modules, actual retained1.0 server+M8 interoperability,
positive forward/turn/final-zero/braking, paused stability, three checked wire
steps and reset to actual initial pose/time. Meaningful wrong-partition/key,
endpoint-specific type/malformed/nonfinite/oversized and unavailable-peer cases
must distinguish isolation/timeouts from actual ingress refusals. Observe real
state and retain failures; do not turn an unknown outcome into success.

Root's qualification driver owns only newly launched private server processes,
ports and output. It must bind actual server ELF/fixture/receipt hashes, record
PID/starttime/UID/argv/listener ownership, collect actual client/server exits,
and prove reaping/listener retirement before cleanup. Keep all existing previews
and evidence intact. The product example closes its own session/declarations;
it does not stop an endpoint it does not own.

The current source-bound native-free server proof can supply the server for the
mandatory regression gate after its existing qualification succeeds; exact
artifact selection/binding belongs to Root. A separate actual immutable1.0
server application proof establishes the chosen minimum support boundary. Reuse
unchanged server acceptance rather than repeating its old installation/browser
qualification. Fresh-client runtime proof does not qualify R2–R8 or replace R8's
actual clean Ubuntu and packaged-browser obligations. A fresh client venv is not
advertised as a clean operating-system installation.

Complete all Source/regressions/docs and independent review before the final
consolidated normal hook, strict coverage, exact hosted CI and local/official
DATA. Keep new runtime evidence mandatory and source-bound; missing dependencies
must fail closed, never become a skip or synthetic pass. No per-edit tests or
lint. After the active R2–R8 run retires and its complete failure batch is reviewed,
Root integrates this isolated delta with the corrected core candidate. One
combined R2–R9 normal cycle then checks the complete source; no intermediate
core acceptance is required. The separate immutable 1.0 client application proof
and R8 installation/browser obligations remain mandatory. Preserve other owners'
work and all failed originals.

## Selected finite course and resource bounds

The bounded client course selects 0.4 m/s forward for five simulation seconds,
zero plus one simulation second braking, then 0.8 rad/s yaw for three simulation
seconds, zero plus one simulation second braking. Require signed
forward displacement greater than0.1m and vertical drift less than0.05m; wrapped
positive turn greater than0.25rad and less thanpi. During the final at least0.25
simulation second of each braking interval, require displacement below0.03m and
heading change below0.05rad. Preserve actual intervals and fail on insufficient
samples. These are new-client physical visibility criteria; existing reference
assertions and tolerances are unchanged. The first actual current-server course
failed the earlier two-second forward window. The amended finite windows preserve
every physical/error bound and require a new actual proof; they are not a speed
benchmark or a guarantee of instantaneous finite-effort M8 motor response.
Forward/turn measurements precede their predicates and retain both raw pose/clock
cut IDs, actual simulation stamps and monotonic arrival/wall intervals.

Then require two wall seconds of exact paused pose/time stability, three distinct
sequential one-millisecond cuts and reset to the actual initial state. Pose_V is
wall-throttled at60Hz and cannot be assumed present on every advancing tick; join
actual paired clock and pose stamps with bounded history. The course deadline is
60wall seconds, query timeout3seconds, at most8192queued callbacks,64KiB per
sample,100000events and64MiB output. Overflow is a failure. Root's separate120s
owned-process qualification watchdog covers native open/close calls where the
upstream API exposes no deadline; the script does not promise an internally
bounded upstream close. No server or manual-demo expiry is introduced.

## Required verification and retained evidence

The normal core verifier runs this client qualification after the source-bound
Rapier runtime proof, using its actual non-test server executable. It builds no
second server and writes new server counters only inside the client proof.
Preparation, the 23 client controls, the standalone positive course, five live
controls, independent retained-data review and owned server retirement must all
succeed. Renderer and strict Rust coverage gates remain required separately.
The standalone positive course is executed once; the live suite reads its
original receipt instead of repeating that course.

Staged and hosted evidence retain the complete environment archive, ordinary
protobuf decoder snapshot, original downloads, source snapshots, actual command
channels, wire journal, process receipts and final results. The disposable live
venv, preparation working tree, cache and temporary working directories are
excluded from recursive upload. Their selected originals survive in the closed
archive and ordinary snapshots. This does not make the venv portable or qualify
a clean operating-system installation. Partial failures remain failures and
retain their available channels; missing or changed proof blocks acceptance.

The ordinary retained-proof validator keeps its 1 GiB read and 180-second limits.
Within one validation call, repeated Source, reader-input and closed-deck roles
may share an already computed byte hash only while the same regular file retains
its device, inode, owner, link count, size, mode and modification/change times.
Every role still checks its own expected full card and byte limit. Closing always
freshly reads and hashes every distinct consumed file, including reused cards;
no cache or qualification crosses validator calls or substitutes for that closing
custody check. Changed or replaced files fail rather than triggering a new pass.
