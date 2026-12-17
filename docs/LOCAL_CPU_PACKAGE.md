<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Run local CPU robot physics on Linux x86-64

Extract the archive in an empty directory. The package contains 25 Rust command binaries and runs simulation locally on the CPU. The source revision and build toolchain are recorded in BUILD-INFO. The gzweb-rs frontend is a separate installation; it is not bundled in this CPU archive.

This guide describes the 25-command local CPU package. The separately selected
[next-major R8 CPU/viewer candidate](R8_CPU_VIEWER_INSTALL.md) has a closed
twenty-tool catalogue, six pinned frontend files and its own launcher and
qualification requirements. Its explicit profile does not replace the 1.2
walking, rocking or terrain commands or silently include them in the twenty-tool payload.

```sh
sha256sum --quiet -c SHA256SUMS
./bin/gz-sim-rs share/gz-sim/upstream_joint_force.sdf --physics-engine multifidelity --iterations 250
./bin/gz-sim-local-replay share/gz-sim/upstream_joint_force.sdf share/gz-sim/upstream_joint_force.json --threads 1 --trace motor.jsonl
./bin/gz-sim-local-replay share/gz-sim/upstream_joint_force.sdf share/gz-sim/upstream_joint_force.json --threads 8 --verify motor.jsonl
```

To check the complete installed robot, copy the full source commit from the release or build record and replace `COMMIT` below. Use a new output directory. The check compares the motor across one and eight Bevy threads, runs the moving gripper, and compares both recordings with the packaged references. It writes the measured placement error and source commit to `receipt.json`.

```sh
./bin/local_cpu_smoke COMMIT "$PWD/robot-check"
```

`physics-dependencies.json` maps Cargo packages compiled for each set of tools to the shipped license texts. The archive also includes the port’s source-backed notices and the copyright record for the Rust standard library used in this build.

To operate the rotor, start the server and leave it running. In a second terminal, check its current state and step once.

```sh
./bin/gz-sim-rs share/gz-sim/upstream_joint_force.sdf --physics-engine multifidelity --server --web-viewer 9003
```

```sh
./bin/gz-sim-control --port 9003 status
./bin/gz-sim-control --port 9003 step 0 0
```

If the connection drops before a reply, reconnect with `status`. A status at epoch 0 and 0 ms is the last observed state. An earlier request may still be in flight. If you want one step from that state, retry exactly `step 0 0`. The server refuses that same request once the clock advances. If it refuses, check status again. In this paused, single-operator, 1 ms world, epoch 0 at 1 ms confirms the interval happened. With other operators, the clock tells you the current state and cannot identify who advanced it. A reset changes the epoch. Inspect the robot before choosing a new command.

## Drive the live robot in gzweb-rs

This course uses the packaged `m8_diff_drive.sdf` default-world robot and
`drive_command` wire helper. Obtain a separately built, compatible gzweb-rs
frontend with its `index.html`, JavaScript and Wasm assets; copy its complete
prepared web root into a fresh directory outside the CPU installation. Serve
that copy on loopback HTTP port 8081, for example:

```sh
cp -a /absolute/path/to/prepared-gzweb-webroot ./frontend
python3 -m http.server 8081 --bind 127.0.0.1 --directory ./frontend
```

Use free HTTP 8081, WebSocket 19014 and Zenoh 17449 ports. If one is occupied,
choose another unused port rather than stopping its owner; HTTP must remain on
an admitted loopback origin, 8080 or 8081. Update the corresponding configuration,
commands and viewer URL together. From the extracted CPU package in another
terminal, create your own configuration and start a paused server:

```sh
cat > live-m8-zenoh.json5 <<'JSON'
{
  "listen": {"endpoints": ["tcp/127.0.0.1:17449"]},
  "scouting": {"multicast": {"enabled": false}, "gossip": {"enabled": false}}
}
JSON
GZ_PARTITION=gazebo-rust-v1 ZENOH_CONFIG="$PWD/live-m8-zenoh.json5" \
  ./bin/gz-sim-rs share/gz-sim/m8_diff_drive.sdf \
  --physics-engine rapier --server --web-viewer 19014
```

[Open the live robot](http://127.0.0.1:8081/?backend=primitive&ui=full&quality=low&url=ws%3A%2F%2F127.0.0.1%3A19014%2F).
Confirm the ground, chassis and two wheels are visible, then press **Play**.
From a third terminal in the CPU package, send forward and turning commands
using the server's partition:

```sh
GZ_PARTITION=gazebo-rust-v1 ./bin/drive_command tcp/127.0.0.1:17449 0.4 0 3
GZ_PARTITION=gazebo-rust-v1 ./bin/drive_command tcp/127.0.0.1:17449 0 0.8 3
```

Arguments are endpoint, forward metres/second, yaw radians/second and duration
seconds. Each successful helper invocation ends with a zero command for braking;
this is not an instantaneous physical velocity clamp. Confirm actual forward
motion and a change in heading. Press **Pause** and verify time and poses stay
fixed. Press **Reset** and verify time zero, the initial robot pose and a new
epoch; reset leaves the world paused. Keep both servers running for the manual
interactive demo until the owner confirms stop. No automatic session timer or
restart of an existing live demo is part of this course.

## Replay the recorded robots

To watch the 200 g gripper lift, serve the packaged recording and open it in a running gz-web-rs frontend. Press Play and use Reset to rewind. [Open the recording on port 9002](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

```sh
./bin/gz-sim-rs share/gz-sim/gripper-replay --server --replay --web-viewer 9002
```

To run the stock double pendulum, use the qualified 120 Hz fixed-body contact setting. To watch it in gz-web-rs, run the second command and open the same port-9002 viewer link above. Stop any other replay server on that port first.

```sh
./bin/gz-sim-rs share/gz-sim/upstream_double_pendulum.sdf --physics-engine multifidelity --stiff-static-contacts --iterations 6000
./bin/gz-sim-rs share/gz-sim/pendulum-view --server --replay --web-viewer 9002
```

The pendulum is Gazebo’s Apache-2.0 `test/worlds/double_pendulum.sdf` at the same revision as the rotor. The bundled recording uses viewer lighting. [Angle, period and energy measurements](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/measurements/local-manipulation/double-pendulum.md)

The rotor is Gazebo’s Apache-2.0 `test/worlds/apply_joint_force.sdf` from commit `9e3b78f5de297def8fe47fd189500fb5cd6538ef`. The packaged gripper recording comes from the measured switched run on the simulator review branch. [Source, viewer setup and qualification](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/LOCAL_CPU_MVP.md)

Run the stock differential-drive robot through a straight line, a left turn and a stop. Compare the recorded trajectory with an eight-thread replay using the same friction setting.

```sh
./bin/gz-sim-local-replay share/gz-sim/upstream_diff_drive.sdf share/gz-sim/upstream_diff_drive.json --sdf-default-friction --threads 1 --trace drive.jsonl
./bin/gz-sim-local-replay share/gz-sim/upstream_diff_drive.sdf share/gz-sim/upstream_diff_drive.json --sdf-default-friction --threads 8 --verify drive.jsonl
./bin/gz-sim-rs share/gz-sim/drive-view --server --replay --web-viewer 11559
```

The browser needs support for named worlds. The viewer instructions include the tested source revision, its small compatibility patch and framing controls for the vehicle. [Open the drive replay and reproduce the viewer](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/measurements/local-manipulation/drive-view.md)

## Watch the foot take weight in 1.4.0

Start the replay server in the extracted installation directory. The
orange walker is 1.3.0. The teal walker is 1.4.0. They reach the same
landing on the same millisecond. The smaller dots show the landing foot's
load. The green flag rises when the foot begins carrying at least 10% of
body weight for 30 consecutive milliseconds.

```sh
./bin/gz-sim-rs share/gz-sim/earlier-support-replay --server --replay --web-viewer 9002
```

With the separate gz-web-rs frontend on port 8082, seek to 20.011 s.
Only the teal flag is raised at this frame. The orange flag rises at
20.013 s. The new foot slid 19.166 mm, down from 20.980 mm, and the
maximum one-millisecond impact was 2.819 N·s in both runs.
[Open the replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

To regenerate the paired recording, run the installed probe and replay
builder. The reference includes the 1.3.0 release archive and executable
hashes in `share/gz-sim/earlier-support-1061/PROVENANCE.txt`.

```sh
ref=share/gz-sim/earlier-support-1061
./bin/soft_touchdown_probe support-new --return-peak=1061 --ground-reactions --reference "$ref/result.json"
./bin/terrain_walk support-pair --compare-return-peak "$ref" support-new --show-support
cmp share/gz-sim/earlier-support-replay/frames.jsonl support-pair/frames.jsonl
```

To compare the whole walk over a previously unseen tread, run both
installed versions with seed 1821719. See the commands for obtaining
the verified 1.3.0 companion, running the verifier and opening both
recordings. [Compare the unseen steps](https://github.com/gazebosim-rs/gz-sim-rs/blob/v1.4.0/docs/measurements/local-manipulation/earlier-support-replay.md#watch-an-unseen-full-walk)

## Compare a humanoid foot landing

Watch the right foot return to a tread on the seventh step of course 1061.
The package contains the native reference recording from commit `fc80bd59`.
The probe checks that the robot, motors and cached contacts match before
comparing their subsequent motion. Use fresh output directories.

```sh
reference=share/gz-sim/return-load-1061
./bin/soft_touchdown_probe landing --return-peak=1061 --reference "$reference/result.json"
./bin/terrain_walk landing-comparison --compare-return-peak "$reference" landing
./bin/gz-sim-rs landing-comparison --server --replay --web-viewer 9002
```

Open the paired replay and move the time slider through the sharp impact.
The orange walker uses the previous controller and the teal walker uses
the installed one. The colored dots show the last millisecond's upward
normal force on both feet. The blue marks average the last 20 ms and the
white line marks the robot's standing weight.
[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

## Walk over uneven ground in 1.2.0

Run one course in a fresh directory. Omit `--course ridge` for all six.
The other choices are `level`, `steps`, `traction`, `push` and `drop`.
Each 20-second walk runs twice, checking every millisecond after reset.
Wall times go to standard error when you request `--benchmark`.

```sh
./bin/terrain_walk courses --course ridge --benchmark
cat courses/ridge/result.json
./bin/gz-sim-rs courses/ridge/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
and press Play. Stop the server before switching courses on this port.
The example sets the contact stiffness and landing policy and lowers the
platform during the drop. Use the executable to reproduce these actions.
The exported SDF captures the initial scene. The replay contains the motion.

## Walk and inspect repeated landings in 1.1.0

Run the six-step walk with a fresh output directory. The robot balances under
motor torques. A second run checks that reset reproduces all 44,001 samples.
The result file records the first ground impulse at each landing and the
number of native solves used. The trace is sampled at the replay cadence.

```sh
./bin/walking_robot level-walk
cat level-walk/result.json
./bin/rocking_sequence > rocking.json
./bin/gz-sim-rs level-walk/replay --server --replay --web-viewer 9002
```

[Open gz-web-rs on port 8082](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
and press Play. To watch the isolated ankle instead, stop that replay server
and run the following command. Substitute `mirrored` for `long_grip` to reverse
the sideways motion.

```sh
./bin/gz-sim-rs share/gz-sim/rocking-sequence-view/long_grip/replay --server --replay --web-viewer 9002
```

The isolated comparison records five impacts per 200 ms command under
`trials[].single_step`. Its analytical solution assumes two rigid links,
a frictional level plane, no motor effort and no bounce. The walking robot
uses the coupled solver for the complete powered mechanism.

## Turn and brake on changing traction

From the installation directory, run the wheeled robot across a dry-to-ice boundary and brake while turning. The controller receives the same commands every millisecond in both simulations. The reference uses four physics steps per command. The packaged default scene is `share/gz-sim/local_wheel_turn_stop.sdf`.

```sh
./bin/traction_course wheel-check turn-stop
./bin/turn_stop_trace wheel-check
cat wheel-check/result.json
./bin/gz-sim-rs wheel-check/replay --server --replay --web-viewer 9002
```

Use a fresh output directory for each run. The report compares stopping distance, heading, wheel slip and p95 step cost. To see the fine run, serve `wheel-check/fine-replay` on the same port after stopping the first server. To run the same maneuver on dry ground, use `./bin/traction_course wheel-dry --surface dry turn-stop`. [Open the wheel replay in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

## Contact and collision course

Running each journal writes the measured link poses and contact impulses to a fresh file. The first run takes a foot past a finite edge, the second removes the right pad while paused, and the third sends three fast links past thin obstacles.

```sh
data=share/gz-sim
./bin/gz-sim-local-replay "$data/multifidelity_rocking_foot.sdf" "$data/course_foot_edge.json" --trace edge.jsonl
./bin/gz-sim-local-replay "$data/multifidelity_two_support_foot.sdf" "$data/course_paused_support.json" --trace paused.jsonl
./bin/gz-sim-local-replay "$data/local_fast_obstacle.sdf" "$data/local_fast_obstacle.json" --trace fast.jsonl
./bin/gz-sim-rs "$data/contact-course-view/paused" --server --replay --web-viewer 11561
```

Select `edge`, `paused` or `fast` under `share/gz-sim/contact-course-view` to serve that recording. [Watch the course in gz-web-rs](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/measurements/local-manipulation/contact-course-view.md)

## Wake the arm after a shelf is removed

Place a 200 g parcel on the shelf, park the empty arm, then remove the shelf while the simulator is paused. Compare with continuous dynamics and repeat each run after resetting the workcell. Use new paths for the two recordings and the reference journal.

```sh
./bin/serial_transfer clear-obstacle dynamic --fidelity dynamic --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --remove-receiver-during-standby --handoff-trace dynamic.jsonl --verify-reset
./bin/serial_transfer clear-obstacle adaptive --fidelity adaptive --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --remove-receiver-during-standby --handoff-reference dynamic.jsonl --verify-reset
./bin/gz-sim-rs adaptive --server --replay --web-viewer 9002
```

Use 0.1 kg for the lighter parcel. Omit `--remove-receiver-during-standby` from both commands for the control that keeps the shelf in place and wakes on the next pickup command.

## Place a light parcel on the shelf

Run the 200 g placement and then repeat in the workcell with two adjacent supports. Each command writes a native gz-web-rs recording and prints contact and release measurements. Use a fresh output directory for each trial.

```sh
./bin/serial_transfer clear-obstacle placed-light --parcel-kg 0.2 --grip-friction 0.5 --threads 1
./bin/serial_transfer clear-obstacle shared-light --parcel-kg 0.2 --grip-friction 0.5 --threads 1 --world share/gz-sim/local_robot_serial_shared_shelf.sdf
./bin/gz-sim-rs placed-light --server --replay --web-viewer 9002
```

## Measure loaded grip during a lift

Run the moving arm across several payloads and clamp settings. The independent checker reads the resulting trace files and evaluates the friction force available at the fingers against the force needed to carry the payload.

```sh
./bin/loaded_arm_grip arm-check --verify-reset
./bin/loaded_grip_force arm-check
```

## Controlled arm, gripper and joint checks

Run the Gazebo position-controller world through three angle targets. Run the gripper with a 1 kg parcel and repeat with a slippery 200 g parcel. Use fresh recording directories. Each gripper run writes a JSON outcome and records the motion for gz-web-rs.

```sh
data=share/gz-sim
./bin/gz-sim-local-replay "$data/upstream_joint_position.sdf" "$data/upstream_joint_position.json" --trace position.jsonl
./bin/serial_transfer clear-obstacle placed --parcel-kg 1 --grip-friction 0.85 > placed.json
./bin/serial_transfer clear-obstacle rejected --parcel-kg 0.2 --grip-friction 0 > rejected.json
./bin/loaded_joint_chain > joint-checks.json
./bin/gz-sim-rs "$data/controlled-arm-view/placed" --server --replay --web-viewer 11563
```

The joint check reports anchor drift and motion with a half-kilogram tool on a chain containing all six joint types. Each gripper recording can also be served directly by passing its output directory to the replay server. [Open the placement in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11563%2F)

## Automatic tier switching after placement

These two commands run the same 1 kg pick-and-place task. After delivery the empty pickup tray is removed and the arm returns to the cleared station. Once the unloaded arm settles, the adaptive run can park it until the next command. Each recording directory and output file should be fresh.

```sh
./bin/serial_transfer clear-obstacle dynamic --fidelity dynamic --parcel-kg 1 --grip-friction 0.85 \
  --threads 1 --handoff-trace dynamic.jsonl --timings dynamic-cost.json > dynamic-outcome.json
./bin/serial_transfer clear-obstacle adaptive --fidelity adaptive --parcel-kg 1 --grip-friction 0.85 \
  --threads 1 --handoff-reference dynamic.jsonl --timings adaptive-cost.json > adaptive-outcome.json
./bin/gz-sim-rs share/gz-sim/adaptive-arm-view/adaptive --server --replay --web-viewer 11566
```

To test loss of support, repeat both commands with `--remove-receiver-during-standby` and separate output paths for the recordings, logs and reference trace. This removes the shelf supporting the delivered parcel while the simulation clock is paused. To repeat the handoff stress test, run `./bin/serial_switch_soak soak.json --threads 1`. [Watch the adaptive run in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11566%2F)

## Walk the humanoid over a 5 mm rise

The platform is fixed and each foot lands through contact. Try two pushes with the same start time and duration. The controller stays on its 1 ms clock if you halve the contact step. Use fresh output directories for each command.

```sh
./bin/humanoid_terrain recovered --push-n=-120
./bin/humanoid_terrain adverse --push-n=-60
./bin/humanoid_terrain fine --push-n=-60 --continuous --reference-substeps 2
./bin/humanoid_terrain transfer --push-n=-60 --continuous --auto-transfer --reference-substeps 4
./bin/gz-sim-rs recovered/replay --server --replay --web-viewer 11572
```

The unpushed course SDF is in `share/gz-sim/local_humanoid_terrain.sdf`. Each new trial also saves its exact world, result, trace and browser recording. [Open the recovery in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&url=ws%3A%2F%2F127.0.0.1%3A11572%2F)

## Weigh a cable and place it on a moving shelf

Run four transfers into a fresh directory and serve the two-substep recording. The open-jaw trial is in `cable-trials/open/replay`. For an independent check of sag, stretch and weight on a stationary deck, run the reference executable.

```sh
./bin/serial_cable --moving-support cable-trials
./bin/cable_support_reference > cable-equilibrium.json
./bin/gz-sim-rs cable-trials/soft2/replay --server --replay --web-viewer 11576
```

The package also contains the two scenes in `share/gz-sim/` and ready-to-play recordings under `share/gz-sim/moving-cable-view/`. [Watch the transfer in gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11576%2F)

## Transfer cloth, run a warehouse and inspect humanoid landings

These commands use the installed CPU executables. The cloth command writes the nominal transfer. Add `--case open-jaws` with a fresh directory for the missed pickup. The warehouse runs its sensors while the decks move and checks a paused removal and restoration. The humanoid selects the extra contact steps from each foot’s measured clearance during the run. Give each new recording a fresh output directory.

```sh
./bin/local_robot_foundations cloth-course cloth-trials
./bin/kinematic_gates --decks 100000 --ticks 120 --reader sparse --swept --check-lifecycle
./bin/humanoid_terrain walk --push-n=-120 --continuous --auto-landing --reference-substeps 4 --timings
./bin/gz-sim-rs walk/replay --server --replay --web-viewer 11582
```

On Linux, the warehouse can start its Bevy workers on distinct physical cores sharing an L3 cache. This opt-in run respects the CPU mask inherited from your shell or container and prints its selection. Compare it with the ordinary command on your own machine.

```sh
./bin/kinematic_gates --prefer-shared-cache --swept --decks 100000 --ticks 240 --reader full --check-lifecycle
```

The package includes these gz-web-rs recordings. Pass one of these directories to the replay server and use the matching port.

| Recording | Directory under `share/gz-sim/` | Port |
| --- | --- | --- |
| Cloth transfer or missed grasp | `cloth-course/nominal/replay` or `cloth-course/open-jaws/replay` | 11578 or 11579 |
| Three sample decks from the warehouse | `warehouse-fleet/replay` | 11580 |
| Four sampled GPU grippers | `gpu-control/four` | 11581 |
| Humanoid after a 60 N push, ordinary fall and automatic recovery | `humanoid-recovery/ordinary` or `humanoid-recovery/recovery` | 11585 or 11586 |
| Humanoid after a 120 N or 60 N push | `humanoid-landing/push-120` or `humanoid-landing/push-60` | 11582 or 11583 |

All recordings play on the CPU preview. Generating the GPU population uses the optional `gpu-batch` feature and a supported adapter. [Run and view the twenty checkpoints](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/measurements/local-manipulation/local-physics-checkpoints.md)

## Drive on mixed surfaces and read the warehouse in bulk

Start with a fresh output directory. The traction course includes the world, timestep trace, final outcome and replay. The bulk reader visits all published warehouse poses and velocities.

```sh
./bin/traction_course wheels --surface left-ice --governor --verify-reset --threads 8
./bin/kinematic_gates --decks 100000 --ticks 160 --reader bulk --swept --check-lifecycle --replay warehouse
./bin/gz-sim-rs --server --replay --web-viewer 11591 wheels/replay
```

| New recording under `share/gz-sim/` | Viewer port |
|---|---:|
| `gripper-slip-course/release/replay` | 11588 |
| `warehouse-fleet/replay` | 11589 |
| `gpu-mixed-course/replay` | 11590 |
| `traction-course/left-ice-forward-limited/replay` | 11591 |
| `traction-course/left-ice-forward-baseline/replay` | 11592 |

The CPU package can play every recording. Regenerating GPU trials uses the separate optional GPU tools. [Numbered phases, commands, results and viewer links](https://github.com/gazebosim-rs/gz-sim-rs/blob/review/local-cpu-mvp-20261124/docs/measurements/local-manipulation/local-fifty.md)

## Catch a falling parcel and stop on ice

Run the moving catch and the surveyed braking course from the extracted preview. The shipped forward braking profiles were measured from three independent stops on each surface. Use a fresh directory for each output.

```sh
bin/moving_grip_catch delayed moving-catch
profiles=share/gz-sim/braking-course
bin/traction_course surveyed-stop --surface dry-to-ice --verify-reset stop-at --marker-x 1.55 --survey-edge --dry "$profiles/dry-forward/profile.json" --ice "$profiles/ice-forward/profile.json"
bin/gz-sim-rs --server --replay --web-viewer 9002 surveyed-stop/replay
```

Use `moving-catch/adaptive/replay` or `moving-catch/fine/replay` to watch the moving jaws. For the warehouse, the following command verifies the complete state after a paused removal/reset, publishes the moving decks in a single pass for eligible rigid hierarchies, and saves an inspectable recording.

```sh
bin/kinematic_gates --swept --fused-publication --decks 1000 --ticks 160 --reader bulk --check-lifecycle --replay warehouse
```

## Diagnose a missed catch

The package includes the measured world and pre-impact state, so the independent geometric calculation takes only a moment. To repeat the original robot trajectory with selective landing steps, or produce fresh matched contact evidence, use a fresh output directory for each run.

```sh
p=share/gz-sim/missed-impact
bin/parcel_first_touch "$p/world.sdf" "$p/incoming.json"
bin/moving_grip_catch miss selective --refine-landing
bin/moving_grip_catch miss matched --impact-study
bin/gz-sim-rs --server --replay --web-viewer 9002 selective/adaptive/landing-replay
```

Use `--threads 8` to repeat a course with eight Bevy workers. Use `--receiver-shift-um 25` or `--receiver-shift-um -25` to change the position of the narrow stand along X by 25 µm. A run which exceeds its requested trajectory tolerance returns an error after writing the numerical result and recordings.

## Watch the mirrored landing

Both recordings start from the same gripper run at 525 ms. The second reflects the parcel across the center of the stand. Each server serves one recording. Press Play in both viewers to compare the first stand contact with the departure and tray landing. The packaged `parcel-mirror-impact.json` inside the recording directory includes the native measurements across three time steps. [Original](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Mirror](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9003%2F)

```sh
./bin/gz-sim-rs share/gz-sim/parcel-mirror-impact/s400-p1/measured/replay --server --replay --web-viewer 9002
# In another terminal
./bin/gz-sim-rs share/gz-sim/parcel-mirror-impact/s400-p1/mirror/replay --server --replay --web-viewer 9003
```

## Measure the load under each humanoid foot

Use fresh output directories. The pressure trace contains the measured support contact points during each native step. Each replay can be viewed in gz-web-rs.

```sh
./bin/humanoid_terrain adaptive --continuous --reference-substeps 4 --push-n=-60 --auto-transfer --foot-pressure
./bin/humanoid_terrain fine --continuous --reference-substeps 4 --push-n=-60 --foot-pressure
./bin/humanoid_foot_pressure adaptive fine > comparison.json
./bin/gz-sim-rs adaptive/replay --server --replay --web-viewer 9002
```

To let the measured pressure guide contact resolution, run a third walk at the same height and pass all three recordings to the installed audit. Repeat with `--height-mm 10` on each walk to check the higher platform.

```sh
./bin/humanoid_terrain pressure --continuous --reference-substeps 4 --push-n=-60 --pressure-transfer --foot-pressure
./bin/humanoid_foot_pressure adaptive pressure fine > three-policies.json
```

## Run all 45 trials

From the extracted Linux release, choose a new output directory with about 25 GiB free. The terrain example accepts decimal millimeters with up to three digits after the decimal point. Each run retains the world, 1 ms observations, contact-point journal, outcome and native replay.

```bash
set -e
mkdir crossing
for h in 5 5.25 5.5 5.75 6 7 8 9 10; do
  walk=(./bin/humanoid_terrain --height-mm "$h" --continuous --push-n=-60 --foot-pressure)
  "${walk[@]}" --reference-substeps 4 --auto-transfer "crossing/$h-baseline"
  "${walk[@]}" --reference-substeps 4 --pressure-transfer "crossing/$h-pressure"
  "${walk[@]}" --reference-substeps 4 "crossing/$h-fine"
  "${walk[@]}" --reference-substeps 8 "crossing/$h-finer"
  "${walk[@]}" --reference-substeps 16 "crossing/$h-finest"
done
./bin/humanoid_foot_pressure --sweep crossing > crossing.json
```
