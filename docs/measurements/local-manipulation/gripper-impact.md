# Restart a glancing collision between two gripper payloads

One gripper holds the red 720 g sphere as a second, loose sphere approaches it. At 398 ms the local rigid-body solver reports a 2.164794 N·s normal impulse and a 0.000045623 N·s tangential impulse between the spheres. The simulation restarts at that instant. Its first readback retains the measured impulse and its next 1 ms step adds zero normal impulse. The actual gap between the spherical surfaces becomes positive at 487 ms. The solver removes the cached pair at 536 ms. Through the end of the recording the restarted robot follows the same trajectory as its uninterrupted reference.

![The orange and red spheres during the saved collision in gz-web-rs](gripper-impact.jpg)

The WebGPU visualizer checked all eight bodies in each of the 702 frames and rewound to the initial pose. A normal Cargo release build and two instrumented executions generated identical replay files and solver traces. The portable archive includes the measurements, the original Rust observer, and instructions to reproduce it. [Download the replay](gripper-impact-replay.tar.zst) · [Read the measured results](physics-mvp-d44ed24-local-robots.json)

Run these commands from the extracted physics package with gz-web-rs running on port 8082. The archive may be supplied as a release asset or downloaded above.

```sh
tar --zstd -xf gripper-impact-replay.tar.zst
./bin/gz-sim-rs gripper-impact/capture/replay --server --replay --web-viewer 9002
```

[Open the replay on port 9002](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F)
