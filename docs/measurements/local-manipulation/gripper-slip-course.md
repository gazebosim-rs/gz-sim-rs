# Measure the onset of slip in a suspended gripper

The f64 GPU gripper and an independent stiff-contact Rapier reference both first measured slipping at 962 ms in the release case. Pad support was 1.580 N on the GPU and 1.579 N on the CPU, and the sphere landed at 1.142 s in both runs. A softer CPU contact response changes the force at which the grasp releases. [Portable GPU and CPU recordings for all twelve cases](gripper-slip-course.tar.xz)

Run the complete course from the source checkout with a fresh output directory and the name of the tested Vulkan adapter.

```sh
RUSTC_WRAPPER= cargo run --release --locked --no-default-features --features gpu-batch -p gz-sim-cli --example gripper_slip_course -- 'NVIDIA GeForce RTX 5090' target/gripper-slip --cpu-contact-hz 1200
```
