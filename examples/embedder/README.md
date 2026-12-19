# Embedding gz-sim-rs

A crate outside the gz-sim-rs workspace that uses the simulator as a library
(D36). It:

1. loads an SDF world with `load_world_configured` and `WorldLoadOptions::default()`;
2. adds an application resource, a `Phase::PostStep` system that reads scene
   components and a `Phase::Reset` system;
3. steps, resets with `reset_loaded_world` and checks that the application
   state was cleared by its own reset system;
4. serves the same `Simulation` over Zenoh with `gz_sim_server::Server`.

Add systems, components and resources before handing the `Simulation` to
`Server::new`. Scene reset restores what the SDF defined; application state
needs a `Phase::Reset` system.

Building needs `protoc` and the protobuf includes on PATH (Ubuntu:
`protobuf-compiler libprotobuf-dev`), for gz-sim-proto's schema generation.

```sh
CARGO_TARGET_DIR=target/embedder cargo run --locked --manifest-path examples/embedder/Cargo.toml
```

The `[patch.crates-io]` entries and the copied `Cargo.lock` are temporary:
a consumer cannot inherit the workspace's patched Rapier and prost-derive, and
`serde =1.0.229` is yanked, so a fresh resolve fails. FW18 removes both needs.
