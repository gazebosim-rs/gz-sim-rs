# Two spheres striking a driven hinge

Both spheres struck the driven hinge at 226 ms. The bodies began separating at 466 ms and became independent at 564 ms. The spheres later struck each other at 1,292 ms. The run compared every one of its 1,801 states against an uninterrupted native world while the workers changed ownership and recovered. The browser checked 4,880 body poses and shapes across 244 replay frames. [Measured events, package and browser results](physics-mvp-513c1bb-hinge.json)

![Both spheres load the hinge at 226 ms in gz-web-rs](physics-mvp-513c1bb-hinge.jpg)

To reproduce from the gz-sim-rs checkout with the local Rust build dependencies installed, use a fresh output directory.

```sh
RUSTC_WRAPPER= cargo build --locked -p gz-physics-distributed \
  --bin physics_worker --example two_sphere_hinge --example two_sphere_replay
target/debug/examples/two_sphere_hinge --worker "$PWD/target/debug/physics_worker" \
  --workers 4 hinge-run
target/debug/examples/two_sphere_replay examples/distributed_hinge_two_spheres.sdf \
  hinge-run/states.jsonl hinge-run/view --workers 4
RUSTC_WRAPPER= cargo run --locked -p gz-sim-cli --bin gz-sim-rs -- \
  hinge-run/view/replay --server --replay --web-viewer 9002
```

With gz-web-rs running on port 8082, open the recording and press Play. The blue and orange shapes show the hinge links and the pink and green spheres are the colliding bodies. The top bars show the measured contact impulses. [Open gz-web-rs](http://127.0.0.1:8082/?backend=primitive&ui=full&quality=low&replay=1&lifecycle=1&url=ws%3A%2F%2F127.0.0.1%3A9002%2F) · [Start the local viewer](../../LOCAL_CPU_MVP.md)
