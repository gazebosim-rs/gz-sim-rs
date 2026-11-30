# Run the six-joint robot from release candidate 5

A half-kilogram tool loads six joints under gravity. The shoulder, slide, universal wrist and screw are driven forward for one second and reversed for one second. The ball swings freely and the bracket stays welded to the shoulder. With the four extra solver passes specified in the supplied SDF, the largest joint drift was 0.414 mm at the weld, and its largest constrained rotation error was 0.00469 rad. The default solver reached 0.01082 rad at the weld, above the 0.01 rad criterion for this fixture. [Joint-by-joint measurements](loaded-joint-chain.md) · [RC 5 checks and file hashes](physics-mvp-rc5-robot-checks.json)

![The six-link chain at its first reversal in gz-web-rs](physics-mvp-rc5-joints.jpg)

Install the Linux release in an empty directory. Download and extract the measured replay below in the same directory. The archive contains the input journal and a gz-web-rs recording. The first command measures both joint solver settings over 8,000 steps each. The next two reproduce the recorded run from the installed SDF and verify the physics trace with eight Bevy threads. [Install RC 5](https://github.com/gazebosim-rs/gz-sim-rs/releases/tag/physics-mvp-v0.1.0-rc.5) · [Download the journal and recording](physics-mvp-rc5-joints.tar.xz)

```sh
gh release download physics-mvp-v0.1.0-rc.5 --repo gazebosim-rs/gz-sim-rs -p physics-mvp-rc5-joints.tar.xz
mkdir six-joints
echo '2980e21c7fca780d24bdf3ebe4ebf9ba13de1d0d9a7a7c3583a6bb8e01f6c9ff  physics-mvp-rc5-joints.tar.xz' | sha256sum -c -
tar -xJf physics-mvp-rc5-joints.tar.xz -C six-joints
./bin/loaded_joint_chain > six-joints/constraints.json
./bin/gz-sim-local-replay share/gz-sim/loaded_joint_chain.sdf six-joints/journal.json \
  --threads 1 --trace six-joints/physics.jsonl --record six-joints/measured --viewer-lighting --record-every 40
./bin/gz-sim-local-replay share/gz-sim/loaded_joint_chain.sdf six-joints/journal.json \
  --threads 8 --verify six-joints/physics.jsonl
./bin/gz-sim-rs six-joints/measured/epoch-0 --server --replay --web-viewer 9002
```

With the gz-web-rs frontend on port 8082, open the local viewer and press Play. To watch the supplied recording directly, use `six-joints/view/epoch-0` as the replay directory. Chromium checked all six body poses and shapes in each of 201 frames, including reset. Both reversals exactly matched the readbacks from the separate Rust joint measurement. [Open the viewer](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)

The downloaded package reproduced 15,454 physics records byte for byte on a Ryzen 9 5950X and a Ryzen 9 9950X3D across driving, position control, a rocking foot, paused support removal and a fast obstacle. Each host independently verified the complete journal with one and eight threads. The journal headers identify the CPU and differed across hosts. The six-joint measurements and the final positions of both stock pendulums also matched on both machines. Exact RC 5 binaries passed 1,086 Gazebo port checks and 92 hardware tests on each of the RTX 2070 and RTX 5090. [Results](physics-mvp-rc5-robot-checks.json)
