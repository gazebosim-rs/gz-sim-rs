# Run a robot with the local Rust physics engine

The Linux CPU package runs rigid-body robots in a local Bevy world. The source includes the published Gazebo Rust port at `dddf1f4`. The two starting points are an unchanged Gazebo motor on a free base and a screw-driven gripper that lifts a 200 g parcel. Start with the gripper to see a full task, or use the motor to test your own torque commands. The examples below use the locked Rust toolchain and an empty output directory.

## Install the twelve-step walking release

The v2.1.1 Linux x86-64 package includes the simulator, both walking controllers,
the independent verifier and a gz-web-rs replay. Download and extract it in an
empty directory. [Release and checksums](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/v2.1.1)

```sh
asset=gz-sim-physics-v2.1.1-linux-x86_64.tar.xz
gh release download v2.1.1 --repo gazebosim-rs/gz-sim-rs -p "$asset" -p "$asset.sha256"
sha256sum --check "$asset.sha256"
mkdir walking-2.1.1
tar -xJf "$asset" --strip-components=1 -C walking-2.1.1
cd walking-2.1.1
./bin/gz-sim-rs --version
./bin/gz-sim-rs replay/landing --server --replay --web-viewer 12070
```

With the gz-web-rs frontend running on port 8082, open the paired landing replay.
The package README includes commands for running the comparison from scratch.
[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A12070%2F)

## Run a downloadable physics release

These commands select the most recently published stable 1.x simulator or earlier physics release. The printed tag and commit identify exactly which build you are installing. The Linux x86-64 package requires GitHub CLI, GNU tar, xz and SHA-256 utilities. [Gazebo Rust releases](https://github.com/gazebosim-rs/gz-sim-rs/releases)

```sh
repo=gazebosim-rs/gz-sim-rs
tag=$(gh release list --repo "$repo" --limit 60 --json tagName,isDraft,isPrerelease --jq \
  '[.[] | select((.isDraft | not) and ((.tagName | startswith("v1.")) or (.tagName | startswith("physics-mvp-v"))))] | ((map(select(.isPrerelease | not)) | first) // first).tagName')
commit=$(gh api "repos/$repo/commits/$tag" --jq .sha)
printf 'Installing %s (%s)\n' "$tag" "$commit"
asset=gz-sim-physics-mvp-linux-x86_64.tar.xz
mkdir physics-install && cd physics-install
gh release download "$tag" --repo gazebosim-rs/gz-sim-rs -p "$asset" -p "$asset.sha256"
sha256sum -c "$asset.sha256" && tar -xJf "$asset" && sha256sum --quiet -c SHA256SUMS
./bin/local_cpu_smoke "$commit" robot-check
```

In 1.4.0, start the paired landing from the extracted package. The green
flag beside each robot shows when its landing foot begins taking weight.
The 1.4.0 foot takes weight 2 ms sooner and slides 1.81 mm less on the
matched course. The companion guide includes the installed commands for
regenerating the comparison and testing an unseen step.
[Watch the landing and unseen walk](measurements/local-manipulation/earlier-support-replay.md)

```sh
./bin/gz-sim-rs share/gz-sim/earlier-support-replay --server --replay --web-viewer 9002
```

The source checkout also includes a paired replay for repeated bounces.
It shows both feet and compares their measured impact and sliding with
the public 1.4.0 walker. The lighter left-foot replay follows the bracing
foot for two seconds after touchdown. [Repeated landing](measurements/local-manipulation/repeated-foot-support-replay.md) · [Lighter left-foot landing](measurements/local-manipulation/light-foot-return-replay.md) · [Ninth-step comparison](measurements/local-manipulation/light-foot-return-moving-preview.md)

To repeat the walking transfer on terrain 23003, run the native example from
the checkout. Use a fresh output directory. The bare `--follow-through`
adds one moving placement and `--follow-through=2` adds two.

```sh
RUSTC_WRAPPER= cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  walking-nine --unseen-seed 23003 --cushion-recontact --follow-through --benchmark
```

[Open the side-by-side walking replay](measurements/local-manipulation/walking-foot-replay.md)
· [Walking and longer-gait measurements](measurements/local-manipulation/walking-foot-horizon.md)

The ten-step comparison exercises a catch with two placements still ahead.
Run the same command on tag `v2.0.0` with another empty output directory
to record the reference.
The current recorder also accepts `--follow-through=3` and
`--follow-through=4` for eleven and twelve placements.
The eleven-step run compares the sustained load and sliding on both feet against
main `01ef2cfa`. [Play the paired eleven-step replay and reproduce the run](measurements/local-manipulation/longer-walking-support.md).

```sh
export RUSTC_WRAPPER=
cargo run --locked --release -p gz-sim-cli --example terrain_walk -- \
  walking-ten --unseen-seed 23003 --cushion-recontact --follow-through=2 --benchmark
```

[Measurements and replay for the ten-step walk](measurements/local-manipulation/cruising-foot-replay.md)

To wake the arm by removing the loaded shelf while paused, use the same 200 g parcel in a dynamic reference and an adaptive run. The reset check restores the original workcell and repeats the task. Use fresh output paths. [Measured wake-up and gz-web-rs recordings](measurements/local-manipulation/light-arm-wake.md)

```sh
./bin/serial_transfer clear-obstacle dynamic --fidelity dynamic --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --remove-receiver-during-standby --handoff-trace dynamic.jsonl --verify-reset
./bin/serial_transfer clear-obstacle adaptive --fidelity adaptive --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --remove-receiver-during-standby --handoff-reference dynamic.jsonl --verify-reset
./bin/gz-sim-rs adaptive --server --replay --web-viewer 9002
```

To watch the arm place a light parcel on the shelf, run these commands from the extracted package and start the gz-web-rs frontend. The same course also includes a shelf that shares the load with a neighboring support. [Placement measurements and controls](measurements/local-manipulation/light-shelf-placement.md)

```sh
./bin/serial_transfer clear-obstacle placed-light --parcel-kg 0.2 --grip-friction 0.5 --threads 1
./bin/gz-sim-rs placed-light --server --replay --web-viewer 9002
```

The loaded-arm course runs a moving gripper with several payload masses and clamp settings. From the extracted package, use a fresh output directory and run the independent force check on the same observations. [Loaded-arm measurements and replays](measurements/local-manipulation/loaded-arm-grip.md)

```sh
./bin/loaded_arm_grip arm-check --verify-reset
./bin/loaded_grip_force arm-check
```

In v0.1.1 the installed wheeled robot can turn and brake across an unannounced change from dry ground to ice. Run the following commands in the installation directory to compare the normal solver with a continuously fine run and watch the result. Both runs use the same millisecond command schedule. Start the gz-web-rs frontend on port 8082, then open the replay. [Frontend setup](#start-the-gz-web-rs-frontend) · [Watch the turn and stop](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

```sh
./bin/traction_course wheel-check turn-stop
./bin/turn_stop_trace wheel-check
cat wheel-check/result.json
./bin/gz-sim-rs wheel-check/replay --server --replay --web-viewer 9002
```

The receipt is in `robot-check/receipt.json`. To watch that run, leave the replay server below running in the installation directory. Open the viewer and press Play. On a fresh machine, start the gz-web-rs frontend on port 8082 in a second terminal first. [Start the frontend](#start-the-gz-web-rs-frontend) [Open the local viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

```sh
./bin/gz-sim-rs robot-check/catch/adaptive/replay --server --replay --web-viewer 9002
```

In the measured RC 7 run the installed gripper lost its hold, caught the 200 g parcel at about 0.41 s and placed it on the receiver at about 1.08 s. Browser playback checked the poses and shapes of all six bodies across 145 frames and returned to time zero on reset. [Both clean installs and browser playback](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.0-rc.7/installed-qualification.json)

![The installed gripper catching the parcel in gz-web-rs at 410 ms](https://github.com/gazebosim-rs/gz-sim-rs/releases/download/physics-mvp-v0.1.0-rc.7/catch.jpg)

To exercise all six joint types in the same robot, download the joint journal and run the installed solver for 8,000 steps. The instructions include the input, the measured constraint errors and a portable viewer recording. [Run the loaded six-joint robot](measurements/local-manipulation/physics-mvp-rc5-robot-checks.md)

## Get the simulator source

With the `tag` variable from the download step, clone that release to reproduce the installed package. The optional browser viewer builds from its own repository alongside the simulator. The recordings and physics tests live in the simulator checkout.

```sh
git clone --branch "$tag" https://github.com/gazebosim-rs/gz-sim-rs.git
git clone --branch review/physics-worker-recovery-ui https://github.com/gazebosim-rs/gzweb-rs.git
cd gz-sim-rs
```

## Install the command-line tools

From a clean checkout, build all three tools into a directory you own. This uses the locked dependency graph and the local CPU feature set. The installation was exercised from a separate directory on Linux x86-64. A fresh process verified all 610 motor journal records using eight Bevy threads after recording them with one.

```sh
RUSTC_WRAPPER= cargo install --locked --path crates/gz-sim-cli --no-default-features \
  --bin gz-sim-rs --bin gz-sim-control --bin gz-sim-local-replay --root "$PWD/target/cpu-tools"
target/cpu-tools/bin/gz-sim-rs examples/worlds/upstream_joint_force.sdf \
  --physics-engine multifidelity --iterations 250
```

The locally packaged Linux preview, `gz-sim-local-cpu-preview.tar.xz`, includes these binaries, the unmodified source world, its command journal, the gripper recording, licenses and a checksum manifest. The archive built from `2e7d155` has SHA-256 `2983b9af0ad1164cf118f0c8b2deca79e0ed5dc65228292ef8d898423e0b7dee`. The review branch includes the source and portable recordings.

The updated package from `0eb0305` includes the reconnect diagnostic and was tested on Ubuntu 24.04.5 and 26.04.1. Its build instructions are below. [Package checksum, tests and measured replay](measurements/local-manipulation/installed-robot-control.md)

## Watch the recordings

Open the gripper replay and press Play. Both jaws touch at 1.274 s, lift the parcel 126.6 mm and release it onto the plate. Move the pointer into the viewport and press **3** for the side view. In the rotor replay, select the row ending in **rotor::visual**, move the pointer into the viewport and press **F**. The upstream ground is 100 m wide, so framing the rotor makes its rotation visible. [Gripper with tier switching](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11547%2F) · [Always-dynamic gripper](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11548%2F) · [Upstream motor](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11551%2F)

![Upstream rotor selected at 175 ms in gz-web-rs](measurements/local-manipulation/mvp-upstream-rotor.jpg)

The links use replay servers on the development machine. On another machine, build the CLI from this checkout, unpack the recordings, and start one replay server. The archive contains the original two gripper runs, both motor runs before and after reset, and the ground-plane mesh. Use a free socket port, and substitute it in the viewer URL. [Portable gz-web-rs recordings](measurements/local-manipulation/mvp-robot-replays.tar.xz)

```sh
export RUSTC_WRAPPER=
cargo build --release --locked --no-default-features -p gz-sim-cli \
  --bin gz-sim-rs --bin gz-sim-local-replay --bin gz-sim-control
mkdir -p target/mvp-replays
tar -xJf docs/measurements/local-manipulation/mvp-robot-replays.tar.xz -C target/mvp-replays
(cd target/mvp-replays && sha256sum --quiet -c SHA256SUMS)
target/release/gz-sim-rs target/mvp-replays/switched --server --replay --web-viewer 9002
```

### Start the gz-web-rs frontend

From the simulator checkout, the following command builds the sibling gzweb-rs checkout from the source instructions above and serves its WebAssembly application on port 8082. If you installed only the binary package, clone the viewer with the command under **Get the simulator source**, enter its directory, and run `./build.sh && python3 -m http.server 8082 --bind 127.0.0.1`. Leave both servers running during playback. [Open replay on port 9002](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

```sh
(cd ../gzweb-rs && ./build.sh && python3 -m http.server 8082 --bind 127.0.0.1)
```

## Drive the upstream motor

A paused server for the upstream robot is also running on the development machine in partition `gz_local_cpu_mvp`. [Open the live motor in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&url=ws%3A%2F%2F127.0.0.1%3A11552%2F)

To launch your own, start the ordinary server paused. Its gz-web view supports play, pause and reset. Gazebo clients can publish a `gz.msgs.Double` torque in N·m on `/model/joint_force_test/joint/j1/cmd_force` and send `gz.msgs.WorldControl` to `/world/default/control` to step. A 0.012 N·m command held for 100 steps spins the rotor to 10 rad/s. [Open the live server](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&url=ws%3A%2F%2F127.0.0.1%3A9003%2F)

```sh
target/release/gz-sim-rs examples/worlds/upstream_joint_force.sdf \
  --physics-engine multifidelity --server --web-viewer 9003
```

The local control client talks to that same server. In a second terminal, start with a freshly launched paused world. A checked step requires its current epoch and tick. Reset restores the authored poses, clears held commands, pauses, and advances the epoch.

```sh
target/release/gz-sim-control --port 9003 status
target/release/gz-sim-control --port 9003 step 0 0
target/release/gz-sim-control --port 9003 play
target/release/gz-sim-control --port 9003 pause
target/release/gz-sim-control --port 9003 reset
target/release/gz-sim-control --port 9003 step 1 0
```

For repeatable controls on Linux x86-64, edit the ordered JSON journal. The shipped one applies torque for 100 ms, coasts for 200 ms, reverses torque for 200 ms, resets and repeats the first drive. The verification process checks the executable identity and every observation. The two epoch directories can each be served with the replay command above.

```sh
mkdir -p target/mvp-drive
world=examples/worlds/upstream_joint_force.sdf
journal=examples/replay/upstream_joint_force.json
target/release/gz-sim-local-replay "$world" "$journal" --threads 1 \
  --trace target/mvp-drive/trace.jsonl --record target/mvp-drive/recording --record-every 5
target/release/gz-sim-local-replay "$world" "$journal" --threads 8 \
  --verify target/mvp-drive/trace.jsonl
```

To run a different supported SDF, substitute its file and world name. To exercise the live transport check or regenerate the switched and always-dynamic gripper measurements, use the ordinary workspace commands below. The gripper example accepts a fresh output directory.

```sh
cargo test --release --locked --no-default-features -p gz-sim-cli --test native upstream_motor
cargo run --release --locked --no-default-features -p gz-sim-cli --example parked_spindle -- \
  target/mvp-gripper --capped --threads 1
```

## Run the double pendulum

The latest source and package also include the upstream double-pendulum world. The two rods on each stand have an offset center of mass. Use the stiffer fixed-body contact setting for the qualified energy and angle comparison. [Run command and load range](measurements/local-manipulation/double-pendulum.md) · [Watch in gz-web-rs](measurements/local-manipulation/pendulum-view.md)

## Drive, turn and brake

The upstream vehicle starts at rest, drives straight, turns left and brakes. Run the journal with Gazebo’s SDF friction defaults at the authored 1 ms physics step. The ordinary server also accepts `gz.msgs.Twist` on `/model/vehicle/cmd_vel` when launched with `--world diff_drive --physics-engine multifidelity --sdf-default-friction --server`. [Physics measurements](measurements/local-manipulation/wheeled-robot.md) · [View the route in gz-web-rs](measurements/local-manipulation/drive-view.md)

```sh
target/cpu-tools/bin/gz-sim-local-replay examples/worlds/upstream_diff_drive.sdf \
  examples/replay/upstream_diff_drive.json --sdf-default-friction --trace drive.jsonl
```

## Run the contact and collision course

Remove a loaded foot support while the clock is paused, then let the robot tip. The installed journal command writes every committed state, including the contact impulse on each remaining support. [Support measurements](measurements/local-manipulation/contact-course-support.md) · [Fast obstacle measurements](measurements/local-manipulation/fast-obstacle-course.md) · [Three course recordings and playback commands](measurements/local-manipulation/contact-course-view.md)

```sh
target/cpu-tools/bin/gz-sim-local-replay examples/multifidelity_two_support_foot.sdf \
  examples/replay/course_paused_support.json --trace paused-support.jsonl
```

## Run the controlled arm

Run the unchanged Gazebo position-controller world through three angle commands, then use the contact-driven arm to lift and place a 1 kg parcel. The third command repeats the task with frictionless fingers. The arm writes the measured outcome to stdout and a gz-web-rs replay to the named directory. [Arm measurements](measurements/local-manipulation/arm-placement-course.md) · [Watch the three recordings](measurements/local-manipulation/controlled-arm-view.md)

```bash
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --bin gz-sim-local-replay -- \
  examples/worlds/upstream_joint_position.sdf examples/replay/upstream_joint_position.json --trace stock-position.jsonl
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example serial_transfer -- \
  clear-obstacle placed --parcel-kg 1 --grip-friction 0.85 > placed.json
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example serial_transfer -- \
  clear-obstacle rejected --parcel-kg 0.2 --grip-friction 0 > rejected.json
```

## Compare automatic switching with continuous dynamics

Use the same placement world, controller and 1 ms clock in both lanes. The dynamic run writes a reference trajectory and the adaptive run checks its handoff against it. Add `--remove-receiver-during-standby` to both commands to remove the shelf before the next solve, using fresh output paths. [Measurements and timings](measurements/local-manipulation/adaptive-arm-switching.md) · [gz-web-rs recordings](measurements/local-manipulation/adaptive-arm-view.md)

```bash
RUSTC_WRAPPER= cargo build --release --locked --no-default-features -p gz-sim-cli --example serial_transfer --example serial_switch_soak
arm=target/release/examples/serial_transfer
"$arm" clear-obstacle dynamic --parcel-kg 1 --grip-friction 0.85 --fidelity dynamic --threads 1 \
  --handoff-trace dynamic.jsonl --timings dynamic-cost.json > dynamic-result.json
"$arm" clear-obstacle adaptive --parcel-kg 1 --grip-friction 0.85 --fidelity adaptive --threads 1 \
  --handoff-reference dynamic.jsonl --timings adaptive-cost.json > adaptive-result.json
target/release/examples/serial_switch_soak soak.json --threads 1
```

## Walk on level ground and check five rocking impacts

The source example can also track the chosen foothold through touchdown and remeasure terrain that moves while a foot is airborne. [Run touchdown tracking](measurements/local-manipulation/touchdown-tracking.md). An optional softer descent reduces the first impact on the landing foot. [Compare the landing forces in gz-web-rs](measurements/local-manipulation/soft-touchdown.md).

After touchdown the humanoid can use the measured load to shift weight onto
the new foot. [Run the weight transfer and watch the load on each landing](measurements/local-manipulation/planted-transfer.md).
If the landing foot then loses support, an optional motor response cushions its
return. The replay shows the combined push on both feet. [Run the return-impact comparison](measurements/local-manipulation/return-impact.md).
To compare the two cushion revisions at one millisecond per frame, [replay the sharp return on step eight](measurements/local-manipulation/return-peak.md).


The local terrain-walking package also includes the matched right-foot
return, per-foot ground reaction recording, and a whole-course verifier.
[Compare the new controller with the bundled reference](measurements/local-manipulation/terrain-return-load.md).

Version 1.2.0 adds [six walking courses with measured contacts](measurements/local-manipulation/terrain-walk.md).
Run `./bin/terrain_walk courses --benchmark` in the installation directory.
Select one case with `--course ridge` or use a fresh output directory to repeat the suite.
Replay `courses/ridge/replay` with the server command below in place of `level-walk/replay`.

Version 1.1.0 includes [a six-step walking robot and an independent ankle comparison](measurements/local-manipulation/walking-robot.md).
The installed commands are `./bin/walking_robot level-walk` and `./bin/rocking_sequence > rocking.json`.
Use a fresh directory for the walk. See the [installed replay guide](LOCAL_CPU_PACKAGE.md#walk-and-inspect-repeated-landings-in-110)
to inspect the motion in gz-web-rs.

## Walk a humanoid over a raised platform

Run four torque-controlled steps onto a 5 mm platform and apply an 80 ms sideways push to the chest. Each fresh output directory contains the exact SDF, a per-millisecond trace of foot reactions and body motion, an outcome report and a gz-web-rs recording. Use `--height-mm 0` to repeat the trial on level ground and `--continuous --reference-substeps 2` for a 0.5 ms contact step with the same 1 ms controller clock. [Terrain and gait measurements](measurements/local-manipulation/humanoid-terrain.md) · [Measured pushes](measurements/local-manipulation/humanoid-push-envelope.md) · [Watch in gz-web-rs](measurements/local-manipulation/humanoid-terrain-view.md)

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example humanoid_terrain -- recovered --push-n=-120
target/release/examples/humanoid_terrain adverse --push-n=-60
target/release/examples/humanoid_terrain transfer --push-n=-60 --continuous --reference-substeps 4 --auto-transfer
```

With `--foot-pressure`, the recording also shows where each foot carries load on the floor and platform. The accompanying audit compares automatic transfer refinement with continuous 0.25 ms contact solves. [Run the pressure comparison](measurements/local-manipulation/humanoid-foot-pressure.md) · [Compare pressure-guided stepping at two heights](measurements/local-manipulation/humanoid-pressure-refinement.md) · [Find where the robot falls across nine platform heights](measurements/local-manipulation/humanoid-crossing.md)

The source checkout also includes [analytical motion and contact checks](measurements/local-manipulation/physics-foundations.md), an optional error-controlled step selector, [two sphere impact replays with exact contact timing](measurements/local-manipulation/plane-impact.md) and [angled impacts with friction and spin](measurements/local-manipulation/oblique-impact.md). A [tilted foot landing](measurements/local-manipulation/tilted-foot.md) shows how contact location changes the rebound. The [hinged foot comparison](measurements/local-manipulation/hinged-foot.md) shows how an ankle changes the impulse at the same landing speed. The [moving lower leg comparison](measurements/local-manipulation/moving-ankle.md) measures how much force passes through the ankle as the foot rebounds. The [frictional landing](measurements/local-manipulation/frictional-ankle.md) shows when a sliding toe grips the surface. The [edge landing](measurements/local-manipulation/edge-ankle.md) shows how two simultaneous contacts share an impulse. The [flat sole landing](measurements/local-manipulation/sole-ankle.md) shows why the heel can carry the entire impact even when all four corners touch. The [standing and rocking comparison](measurements/local-manipulation/stance-ankle.md) follows the foot after a landing with no bounce and shows how ankle torque lifts the heel or toes. The [repeated rocking example](measurements/local-manipulation/rocking-ankle.md) follows four landings in one run and shows the impulse at each end. The [rocking friction comparison](measurements/local-manipulation/friction-rocking.md) shows when the same foot grips or slides on three floors. The [airborne ankle](measurements/local-manipulation/airborne-ankle.md) leaves the floor completely and lands on the heel or toe after a motor command in flight. The [sideways slide](measurements/local-manipulation/lateral-ankle.md) shows how grip shifts weight across the sole and when one side lifts. The [rocking and settling examples](measurements/local-manipulation/settling-ankle.md) follow repeated impacts to rest, restart the foot with a second push, and replay two landings inside one motor interval. The [diagonal sliding comparison](measurements/local-manipulation/diagonal-ankle.md) shows how the two directions share one friction limit and how braking moves the load toward a corner. The [free ankle example](measurements/local-manipulation/free-ankle-slide.md) releases the brake and follows the turning foot until a whole side unloads. The [tipping ankle](measurements/local-manipulation/tipping-ankle.md) follows the same foot onto two sliding corners and measures how far the opposite side lifts. The [first grip comparison](measurements/local-manipulation/gripping-ankle.md) shows a foot turning around a stationary heel or toe while its other loaded corner keeps sliding. The [stationary edge example](measurements/local-manipulation/anchored-ankle.md) shows how the foot keeps rocking after both loaded corners stop sliding. The [return impact example](measurements/local-manipulation/returning-ankle.md) measures the impulse at each corner when the raised side lands and the old side lifts. The v0.1.7 binaries predate these additions.

## Place a cable on a moving platform

The screw-driven gripper picks up a loose cable, weighs it while suspended and lowers it onto a rising platform. Run the same task with one, two and four cable updates per 1 ms robot step, plus an open-jaw trial. Use a fresh output directory. The separate three-particle benchmark compares sag, stretch and supported load against an elastic force balance. [Measured transfer and loads](measurements/local-manipulation/moving-cable.md) · [Elastic benchmark](measurements/local-manipulation/cable-support-reference.md) · [Recordings in gz-web-rs](measurements/local-manipulation/moving-cable-view.md)

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-cli --example serial_cable -- --moving-support moving-cable
RUSTC_WRAPPER= cargo run --release --locked --no-default-features -p gz-sim-scene --example cable_support_reference
```

## What this build covers

The CPU solver has physical regression tests for fixed, revolute, prismatic, ball, universal and screw joints. The independently authored model qualifies a free-base revolute joint, sustained effort, loaded inertia, plane contact, friction and reset. The full gripper task qualifies multiple joints, contact impulses and automatic tier changes against an always-dynamic run. The motor was checked against analytical acceleration and a native Gazebo DART run at eight matched times. The gripper's reference uses the same dynamic solver. [Motor measurements and source](measurements/local-manipulation/mvp-independent-robot.md) · [Gripper accuracy, p95 and real-time factor](measurements/local-manipulation/mvp-local-performance.md)

Ordinary SDF support is still selective. On the earlier rotor candidate three unmodified Gazebo test worlds failed at load time. The differential-drive world requests joint-state axes for a ball caster, the double pendulum specifies an offset mass center in an unsupported inertial form, and the position-controller world requests a world plugin outside the admitted set. All three now run. The position-controller qualification covers the stock free-base hinge and the three measured angle commands. [Native Gazebo comparison](measurements/local-manipulation/upstream-joint-position.md)

Release candidate 7 was an earlier Linux package. On Ubuntu 24.04 and 26.04, its installed motor reproduced its reset and its gripper placed the parcel within 0.089 mm of continuous fine physics. [Download and run RC7](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0-rc.7) · [Read the release worklog](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/MULTIFIDELITY_WORKLOG.md)

An opt-in contact schedule refines threatened weight transfers during the walk. It recovers from the 60 N shove that brings down the ordinary run. [Measured limits and cost](measurements/local-manipulation/humanoid-recovery.md) · [Watch both walks](measurements/local-manipulation/humanoid-recovery-view.md)

The preview also includes cloth handling, warehouse sensors, and adaptive humanoid landings, plus a recording from the optional GPU batch. [Run the twenty checkpoints and open the recordings](measurements/local-manipulation/local-physics-checkpoints.md)

The next fifty phases add gripper slip, a two-topology GPU batch, a bulk warehouse motion reader and mixed-traction driving. [Fifty phases and gz-web-rs recordings](measurements/local-manipulation/local-fifty.md) · [Optional GPU executables](LOCAL_GPU_PACKAGE.md)

## Build the installable preview

Run the following commands from a clean source checkout on Linux x86-64 with Bash, GNU tar, xz, the locked Rust toolchain, `protoc` 3.21.12 and its matching protobuf development includes. The build verifies `google/protobuf/any.proto` from those includes. The archive is created in a fresh staging directory and includes 25 Rust command binaries, a checksum manifest, runnable worlds and input journals, measured robot and contact-course recordings, and standalone instructions.

```bash
set -eu
test -z "$(git status --porcelain --untracked-files=normal)"
mkdir -p target
stage=$(mktemp -d "$PWD/target/local-physics-preview.XXXXXXXX")
package="$stage/package"
mkdir -p "$package/share/gz-sim" "$stage/recordings"
RUSTC_WRAPPER= cargo install --message-format=json --locked --path crates/gz-sim-cli --no-default-features \
  --bin gz-sim-rs --bin gz-sim-control --bin gz-sim-local-replay --example serial_transfer --example serial_switch_soak --example humanoid_terrain --example traction_course --example loaded_arm_grip --example moving_grip_catch --example parcel_first_touch --example serial_cable --example local_robot_foundations --example kinematic_gates --example walking_robot --example rocking_sequence --example terrain_walk --example soft_touchdown_probe --example verify_footholds --root "$stage/install" >"$stage/cli-build.jsonl"
RUSTC_WRAPPER= cargo install --message-format=json --locked --path crates/gz-sim-server --no-default-features \
  --example drive_command --root "$stage/install" >>"$stage/cli-build.jsonl"
RUSTC_WRAPPER= cargo install --message-format=json --locked --path crates/gz-sim-scene --no-default-features \
  --example loaded_joint_chain --example cable_support_reference --root "$stage/install" >"$stage/scene-build.jsonl"
audit=tools/physics-audit/numerics
RUSTC_WRAPPER= cargo install --locked --message-format=json --path "$audit" \
  --bin local_cpu_smoke --bin turn_stop_trace --bin loaded_grip_force --bin humanoid_foot_pressure --root "$stage/install" >"$stage/smoke-build.jsonl"
cp -a "$stage/install/bin" "$package/bin"
cp LICENSE NOTICE "$package/"
# Reuse the immutable port notice bundle for identical Cargo package identities.
port=gz-preview-m70-linux-x86_64.tar.gz
curl --fail --location --silent --show-error \
  "https://github.com/gazebosim-rs/gz-sim-rs/releases/download/m70-preview/$port" -o "$stage/$port"
(cd "$stage" && echo "f3d6e9eb9d735c181357cade6883005ee8e4ee7a48b5b53c8fba7ae185f8ead3  $port" | sha256sum -c -)
tar -xzf "$stage/$port" -C "$package" --wildcards --strip-components=1 '*/notices.json' '*/notices/*'
toolchain_doc="$(rustc --print sysroot)/share/doc/rust"
cp "$toolchain_doc/COPYRIGHT-library.html" "$package/notices/Rust-stdlib-COPYRIGHT.html"
cargo metadata --locked --format-version 1 --filter-platform x86_64-unknown-linux-gnu >"$stage/sim-metadata.json"
cargo metadata --locked --manifest-path "$audit/Cargo.toml" --format-version 1 \
  --filter-platform x86_64-unknown-linux-gnu >"$stage/audit-metadata.json"
RUSTC_WRAPPER= cargo run --locked --release --manifest-path "$audit/Cargo.toml" --bin local_cpu_notices -- \
  "$package" "$stage/sim-metadata.json" "$stage/audit-metadata.json" \
  "$stage/cli-build.jsonl" "$stage/scene-build.jsonl" "$stage/smoke-build.jsonl"
cp docs/measurements/local-manipulation/parcel-first-touch.json "$package/share/gz-sim/"
cp docs/LOCAL_CPU_PACKAGE.md "$package/README.md"
cp examples/worlds/upstream_{joint_force,double_pendulum,diff_drive,joint_position}.sdf examples/replay/upstream_{joint_force,double_pendulum,diff_drive,joint_position}.json "$package/share/gz-sim/"
cp examples/multifidelity_{rocking_foot,two_support_foot}.sdf examples/worlds/local_fast_obstacle.sdf \
  examples/replay/{course_foot_edge,course_paused_support,local_fast_obstacle}.json "$package/share/gz-sim/"
cp examples/worlds/{local_robot_serial_obstacle,local_robot_serial_shared_shelf,loaded_joint_chain}.sdf "$package/share/gz-sim/"
cp examples/worlds/local_wheel_turn_stop.sdf examples/m8_diff_drive.sdf "$package/share/gz-sim/"
cp examples/worlds/{local_moving_cable,cable_support_reference}.sdf "$package/share/gz-sim/"
tar -xJf docs/measurements/local-manipulation/return-load-reference.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/earlier-support-fixtures.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/rocking-sequence-replays.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/cloth-course-replays.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/humanoid-landing.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/humanoid-recovery-view.tar.xz -C "$package/share/gz-sim"
for course in traction-course gripper-slip-course gpu-mixed-course-view braking-course finite-pad-calibration moving-grip-catch missed-impact missed-catch-view parcel-mirror-impact; do
  tar -xJf "docs/measurements/local-manipulation/$course.tar.xz" -C "$package/share/gz-sim"
done
mkdir -p "$package/share/gz-sim/warehouse-publish-course"
tar -xJf docs/measurements/local-manipulation/warehouse-publish-course.tar.xz -C "$package/share/gz-sim/warehouse-publish-course"
mkdir -p "$package/share/gz-sim/warehouse-fleet" "$package/share/gz-sim/gpu-control"
tar -xJf docs/measurements/local-manipulation/warehouse-fleet-view.tar.xz -C "$package/share/gz-sim/warehouse-fleet"
tar -xJf docs/measurements/local-manipulation/gpu-gripper-live-replay.tar.xz -C "$package/share/gz-sim/gpu-control"
tar -xJf docs/measurements/local-manipulation/moving-cable-view.tar.xz -C "$package/share/gz-sim"
cp examples/worlds/local_humanoid_terrain.sdf "$package/share/gz-sim/"
tar -xJf docs/measurements/local-manipulation/humanoid-terrain-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/adaptive-arm-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/controlled-arm-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/contact-course-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/drive-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/pendulum-view.tar.xz -C "$package/share/gz-sim"
tar -xJf docs/measurements/local-manipulation/mvp-robot-replays.tar.xz -C "$stage/recordings"
(cd "$stage/recordings" && sha256sum --quiet -c SHA256SUMS)
cp -a "$stage/recordings/switched" "$package/share/gz-sim/gripper-replay"
git rev-parse HEAD > "$package/BUILD-INFO"
rustc -vV >> "$package/BUILD-INFO"
cli_version=$("$package/bin/gz-sim-rs" --version)
printf 'Gazebo Rust %s\n' "${cli_version#gz-sim-rs }" >> "$package/BUILD-INFO"
(cd "$package" && find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS)
source_time=$(git show -s --format=%ct HEAD)
tar --sort=name --mtime="@$source_time" --owner=0 --group=0 --numeric-owner \
  -cJf "$stage/gz-sim-local-cpu-preview.tar.xz" -C "$package" .
sha256sum "$stage/gz-sim-local-cpu-preview.tar.xz"
```

After extracting, run the commands in the package README. To repeat the lost-request and lost-reply checks against those exact binaries, point the regression test at the extracted directory.

```sh
GZ_TEST_LOCAL_CPU_INSTALL=/absolute/path/to/extracted/package RUSTC_WRAPPER= \
  cargo test --release --locked --no-default-features -p gz-sim-cli --test native installed_rotor_reconciles
```

For the cloth, humanoid and warehouse preview checks, pass the extracted package and a fresh output directory to the Rust verifier. It repeats the two grasps, two walks and 100,000-deck lifecycle test and compares each recorded frame with the package.

```sh
RUSTC_WRAPPER= cargo run --release --locked --manifest-path tools/physics-audit/numerics/Cargo.toml \
  --bin local_preview_check -- /absolute/path/to/extracted/package target/installed-local-courses
```

## Local release verification

The historical integrated physics inventory has 1,087 named cases, including two distributed-only cases. Its local selection contains 1,085 historical occurrences. The current wire-only overlay retains 1,080 registered occurrences, renames three wire cases and cancels five C++-specific occurrences (three physical test bodies). Cancellation receives no passing credit; the original inventory and results remain unchanged. Ordinary Cargo runs execute every discovered test in the selected package graphs. Coverage retains meaningful Rust wire regressions, all 92 required Vulkan cases and the registered local courses; no native C++ client build is required. The maintained accounting is in `scripts/local_release_scope.py`.

Two cases exercise the separately maintained distributed adapter. One checks that the worker rejects a request for local-only per-particle plane impulses. The other checks that the worker selects the material, hinge or tree solver using only the requested SDF world. Both passed in the full integration at `6a08b9c630bb39d379a288cc7b7191020714af09`. The verifier checks the original definitions and execution receipts, verifies that the names were absent from the pinned upstream main commit, and rejects a returned distributed crate or test definition. The original inventory, retained results and two distributed cases can be audited separately. [Case ownership and full integration receipts](../planning/local-port-baseline/ownership.json)
