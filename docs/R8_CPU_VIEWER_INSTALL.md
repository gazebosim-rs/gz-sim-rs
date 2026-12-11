<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Unified local CPU and viewer installation

The `local-cpu-viewer-v1` candidate combines the maintained twenty CPU tools with
the six explicitly pinned gzweb-rs frontend files and the existing Python
launcher. The source batch has cleared independent review; integrated
qualification remains pending. It does not establish a new release or passing run.
The two repositories retain separate exact commit identities in `manifest.json`;
old viewer bytes are never relabeled as a new viewer build.

This next-major twenty-tool profile is separate from the maintained
[1.2 CPU-only recipe](LOCAL_CPU_MVP.md#build-the-installable-preview), which
installs 23 commands including `walking_robot`, `rocking_sequence` and `terrain_walk`.
These examples and their measurements remain in Source; the CPU-only recipe
also carries its rocking replay. They are not implicitly added to this
profile's closed twenty-role and retained-recording catalogue. The simulator's
actual workspace version and commit are recorded independently of this profile
name; the workspace version does not turn a twenty-tool payload into the CPU-only package.

The admitted host is Ubuntu 24.04 x86-64 with Python 3.12 and the actual shared
libraries required by the selected ELFs. A compatible WebGL2 or WebGPU browser
is required separately. The package contains no compiler, source checkout,
Gazebo SDK, camera worker or GPU-renderer executable. The retained camera and
other source profiles remain separate. Historical profiles keep their own
contents and commands.

Extract a verified archive into an empty directory, preserving its file modes.
Check the archive's SHA-256 sidecar before extraction. From the extracted prefix:

```sh
./bin/gz-preview verify
./bin/gz-preview --partition robot-demo --zenoh-port 17449 run --http-port 8081 --ws-port 19014
```

Use free ports; an occupied port is refused without stopping its owner. The CPU
profile accepts any three distinct loopback ports in
1024..65535; for example use `--http-port 18081` when 8081 is occupied. Historical
profiles retain their HTTP choices 8080, 8081 and 8082. Open the
printed URL, which isolates each launch's browser asset cache. The default robot
is the packaged `share/gz-sim/m8_diff_drive.sdf`; it starts paused. Press Play,
then send a finite command from another terminal using the same partition and
Zenoh port:

```sh
./bin/gz-preview --partition robot-demo --zenoh-port 17449 drive 0.4 0 3
./bin/gz-preview --partition robot-demo --zenoh-port 17449 drive 0 0.8 3
./bin/gz-sim-control --port 19014 status
./bin/gz-sim-control --port 19014 pause
./bin/gz-sim-control --port 19014 reset
```

The drive helper ends with a zero command for braking; physical velocity is not
clamped instantaneously. Confirm forward motion and heading change. Pause must
hold the clock and robot pose; reset must restore time zero, the initial pose
and a new epoch. Keep manual interactive demos running until the owner confirms
stop. There is no automatic session-expiry timer. Cleanup and fault watchdogs
remain finite and may operate only on the launcher's own child.

The installed directory can remain read-only. The launcher creates an exclusive
0700 runtime directory outside it, with private home/runtime/tmp subdirectories
and the selected loopback-only Zenoh configuration. Launcher-started tools inherit no loader,
SDK, transport or user-configuration overrides. The runtime directory is removed
only after confirmed child retirement; uncertain spawn/retirement retains it and
reports failure. The actual simulator exit remains authoritative, including
nonzero or signal exits. Integration preserves R5's post-cleanup child outcome;
no parent/controller failure becomes a successful child exit.

All twenty tool names remain unchanged: gz-sim-rs, gz-sim-control,
gz-sim-local-replay, serial_transfer, serial_switch_soak, humanoid_terrain,
traction_course, loaded_arm_grip, moving_grip_catch, parcel_first_touch,
serial_cable, local_robot_foundations, kinematic_gates, drive_command,
loaded_joint_chain, cable_support_reference, local_cpu_smoke, turn_stop_trace,
loaded_grip_force and humanoid_foot_pressure. This profile does not require an
unused joint-command helper. Existing robot inputs and recording catalogues are
copied from the selected simulator Source, including the motor/gripper smoke data;
historical recordings remain reference data, never a new execution claim.

The launcher passes its selected HTTP port to the simulator as `--web-http-port`.
That immutable session policy admits browser WebSocket handshakes and visual-asset
CORS only from `http://127.0.0.1:PORT` and `http://localhost:PORT`. Foreign hosts or
ports, HTTPS, literal `null`, malformed values and origins containing paths are
refused. Native/operator requests without an Origin remain supported. Direct CLI
live and replay sessions accept the same explicit option; omitting it preserves
the six historical HTTP origins on ports 8080, 8081 and 8082.

## Assembly inputs

Use the existing `scripts/package-preview.py --spec INPUT --output NEW_PREFIX
--archive NEW_ARCHIVE` interface. The spec selects `profile: local-cpu-viewer-v1`,
`schema_version: 1` and `target: ubuntu-24.04-x86_64`. It supplies exact
`repositories` commits for gz-sim-rs/gzweb-rs; `binaries` has exactly the twenty
keys in CPU_VIEWER_BINARY_ROLES, with original ELF path/hash and Cargo stdout
path/hash (`cargo_messages` / `cargo_messages_sha256`), original stderr
path/hash (`cargo_stderr` / `cargo_stderr_sha256`) and integer `cargo_exit_code: 0`.
Each Cargo stdout contains one terminal successful build-finished
record; keep each invocation's raw channel separate rather than concatenating
successful and failed attempts. Every selected target must match its declared
package, bin/example kind, Source path, empty features and release profile.

The four unique `cargo_metadata` configurations are native, numerics,
viewer-webgpu and viewer-webgl2. Native and standalone numerics selected IDs must
exactly cover their compiler-artifact IDs. Viewer metadata and the six hashes
must come from the existing qualified viewer Source/build provenance; supplying
arbitrary matching-looking bytes is not accepted qualification. No frontend build,
network operation or release-asset download occurs in assembly.

`source_files` hashes the closed catalogue returned by cpu_source_names(),
including Cargo manifests/locks, exact role sources, launcher, this guide and
Source fixtures/recording archives. `rustc_version` supplies the actual bound
rustc -vV output; its Linux x86-64 host is checked. Input paths remain in the
private build spec. Installed metadata records source-relative names, repository
identities, artifact hashes, graph/transcript hashes and file modes.

Build the CLI's three binaries and ten examples in one Cargo invocation, the
server's drive_command example in another, the scene's two examples in a third,
and the four standalone numerics binaries in a fourth. Reuse only the maintained
LOCAL_CPU_MVP recipe's locked/no-default-feature build flags; select exactly
this profile's twenty listed roles and retained recording catalogue. Keep
`walking_robot`, `rocking_sequence`, `terrain_walk` and `rocking-sequence-replays.tar.xz`
with the separate 23-tool CPU-only recipe. Keep server stdout separate from CLI
stdout for this profile. Capture each original
stdout, stderr and actual exit once; do not split the historical concatenated
CLI/server transcript or rebuild a frontend to fill a missing input. The Source
recipe and accepted frontend provenance must be reviewed before these operations.

`extra_notices` supplies the existing project, font, viewer vendor/proto and Rust
standard-library source texts. The actual selected Cargo package graphs feed the
maintained notice collector. `plotters_publisher` additionally binds `license`
and `response` path/SHA-256 pairs for the publisher's full MIT text and raw
Contents response at plotters-rs/plotters commit
cb7791f6814024d85aa6f9968e73051a4b295bf0, root LICENSE, Git blob
5436c289a5f97d3bf6f065c04ec855f0cf44f156. The body is 1091 bytes with SHA-256
cab8ff38785be68c4c914b6a01f871711b7c983e98c8f5c5f7057e31c46fe05c.
The three registry `.crate` checksums must match the selected Cargo.lock, and
their LICENSE/VCS members must equal the source files. The raw VCS cards are
included in notices. All three original ten-byte ../LICENSE files remain source references, not license
texts. The supplement and notice map bind the exact three 0.3.7 Cargo IDs; SPDX
alternatives and actual attribution remain intact. This is notice provenance,
not a legal-compliance verdict.

The existing assembler writes a new ordinary prefix and closed byte/mode
manifest. It refuses linked/escaping archive members, unexpected roles/graphs,
bad ELF/Wasm headers, missing texts, mismatched hashes and inventory bounds.
Recording headers are counted while iterating, before a complete header list can
be allocated; colon, escaping and linked destinations are refused before
publication. The CPU profile preserves root/directory entries in its deterministic archive;
relocation must reproduce the same closed files and modes.

Integration regressions exercise selected HTTP origins through live bridges and
recorded replay, including the CLI dispatch and error path. They distinguish the
selected loopback origin from legacy or foreign origins, retain no-Origin
operator access for live sessions and native replay access for replay sessions,
and check owned network-resource retirement. Replay still refuses operator
opt-in rather than acquiring live control capabilities. Parser-only and
synthetic policy tests do not establish the complete public-route behavior.

Synthetic assembler
and launcher tests are admission regressions only. Actual twenty-ELF dependency
closure, clean installation, motor/gripper smoke, packaged real-browser controls
and owned shutdown still require Root's separately released qualification after
all Source review, hooks, coverage and exact hosted/official gates.
