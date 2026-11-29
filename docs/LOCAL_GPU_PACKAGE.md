# Optional Linux GPU courses

The supplement installs two Rust examples. One compares an RTX gripper with an independent CPU contact solve. The other advances paired populations of articulated arms and lifting grippers. Generating a trial requires a Vulkan compute adapter supporting shader f64. The shipped recordings also play with the ordinary CPU preview. [Gripper slip measurements](measurements/local-manipulation/gripper-slip-course.md) · [Mixed robot measurements](measurements/local-manipulation/gpu-mixed-course.md)

## Build and package

Run this from a clean physics review checkout on Linux x86-64 with the repository Rust toolchain, `protoc` and matching protobuf development headers. The commands use the locked dependencies and stage binaries in a fresh directory.

```bash
set -eu
mkdir -p target
stage=$(mktemp -d "$PWD/target/gpu-courses.XXXXXXXX")
package="$stage/package"
mkdir -p "$package/bin" "$package/share/gz-sim"
RUSTC_WRAPPER= cargo install --locked --path crates/gz-sim-cli --no-default-features \
  --features gpu-batch --example gripper_slip_course --root "$stage/install"
RUSTC_WRAPPER= cargo install --locked --path crates/gz-physics-gpu --no-default-features \
  --example mixed_robot_course --root "$stage/install"
cp "$stage/install/bin/gripper_slip_course" "$stage/install/bin/mixed_robot_course" "$package/bin/"
for course in gripper-slip-course gpu-mixed-course-view finite-pad-calibration; do
  tar -xJf "docs/measurements/local-manipulation/$course.tar.xz" -C "$package/share/gz-sim"
done
cp LICENSE NOTICE "$package/"
cp docs/LOCAL_GPU_PACKAGE.md "$package/README.md"
git rev-parse HEAD > "$package/BUILD-INFO"
rustc -vV >> "$package/BUILD-INFO"
(cd "$package" && find . -type f ! -path ./SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS)
tar -cJf "$stage/gz-sim-gpu-courses.tar.xz" -C "$package" .
sha256sum "$stage/gz-sim-gpu-courses.tar.xz"
```

## Run the installed courses

Extract the archive into a fresh directory and change into it. Select the adapter by a unique case-insensitive part of its name. Each trial takes a fresh output directory. The release comparison uses sixteen CPU substeps and the 1,200 Hz reference contact setting. Four pairs run the smallest mixed course. For the 2,048-robot benchmark, use 1,024 pairs.

```sh
sha256sum --quiet -c SHA256SUMS
./bin/gripper_slip_course 'NVIDIA GeForce RTX 5090' release-run --case release --cpu-contact-hz 1200
./bin/gripper_slip_course 'NVIDIA GeForce RTX 5090' finite-run --case release --pad-stiffness 4000 --pad-damping 10
./bin/mixed_robot_course 'NVIDIA GeForce RTX 5090' 4 mixed-run
```

The gripper saves the world, physical trace, summary and separate GPU and CPU-reference recordings under `release-run/release/`. The mixed course saves the per-tick timings, sampled robot states, full-population digests and replay in `mixed-run/`. Serve a checked-in recording through the CPU preview’s replay server or substitute the equivalent directory from a fresh run.

```sh
/path/to/cpu-preview/bin/gz-sim-rs --server --replay --web-viewer 11588 share/gz-sim/gripper-slip-course/release/replay
# In a second shell for the mixed robots
/path/to/cpu-preview/bin/gz-sim-rs --server --replay --web-viewer 11590 share/gz-sim/gpu-mixed-course/replay
```

With gz-web-rs on port 8082, open the corresponding course and press Play. [View the GPU gripper](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11588%2F) · [View the two robot types](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11590%2F) · [Local frontend setup](LOCAL_CPU_MVP.md#watch-the-recordings)

## Verified hardware preview

The optional package from review revision `6fa8bd25759d4d6e889e558386f317e12aa03006` was built on Ubuntu 24.04 x86-64 with Rust 1.97.1. Both installed programs ran in a separate unprivileged, read-only Ubuntu 24.04 container with networking disabled, the host’s Vulkan loader and NVIDIA graphics driver, and a physical RTX 5090 running driver 595.99.02. The gripper reproduced the recorded CPU and GPU frames, world and physical trace. Four mixed pairs reproduced the shipped samples and frames, including the same full state after reset and in separately scheduled worlds. The archive SHA-256 is `170282468a0328f1644787e072c68db1113501e914a9b2defc1142534444f03b`. Building on Ubuntu 24.04 avoids a newer glibc requirement encountered when linking on the development host. [Installed package and recording checksums](measurements/local-manipulation/local-fifty-gpu-install.json)

The optional supplement from `88b3e07` also reproduces the finite-pad course. On the RTX 5090, its installed release matched the recorded 1,400-step trace and both CPU and GPU replays byte for byte. The independently installed rigid gripper and mixed-robot courses also reproduced. [Package checksum, device and installed results](measurements/local-manipulation/contact-fifty-gpu-install.json)
