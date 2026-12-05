# Two loaded grippers resume from a saved simulation

Two grippers each hold a 720 g sphere between hinged fingertips. At 300 ms the local solver reconstructs both grippers and their four contacts from saved state. Their first resumed normal impulses are 0.00149405, 0.00141087, 0.00131260 and 0.00131201 N·s. All four contacts have released by 474 ms. The resumed robot and uninterrupted robot had identical motion, motor settings and contact impulses through the 200 release steps. The browser checked 504 frames and 4,032 body poses and shapes against the solver trace, including two views of the saved instant. [Live gz-web-rs replay](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A11722%2F)

![The two grippers at the first resumed physics step in gz-web-rs](two-loaded-grippers.jpg)

The archive contains the native replay, event times and original solver trace. A second execution reproduced all four files byte for byte. The recording was generated on commit `fb05b29fb15de51f347c06df4c20ba0b6f8e036c`. [Download the recording](two-loaded-grippers.tar.xz)

Run these commands from the repository root, start the gz-web-rs frontend on port 8082 and press Play in the viewer. [Frontend and viewer instructions](../../LOCAL_CPU_MVP.md#start-the-gz-web-rs-frontend)

```sh
mkdir -p target/two-grippers
tar -xJf docs/measurements/local-manipulation/two-loaded-grippers.tar.xz -C target/two-grippers
RUSTC_WRAPPER= cargo run --locked -p gz-sim-cli --bin gz-sim-rs -- target/two-grippers/replay --server --replay --web-viewer 9002
```

Run the physical comparisons with the released Rust API.

```sh
RUSTC_WRAPPER= cargo test --locked -p gz-physics-multifidelity --features partition-checkpoint --test grasp_checkpoint
```
