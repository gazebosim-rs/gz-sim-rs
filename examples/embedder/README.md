# Embedding gz-sim-rs

A crate outside the gz-sim-rs workspace that uses the simulator as a library
(D36); `src/main.rs` is the walkthrough. Add systems, components and resources
before handing the `Simulation` to `Server::new`. Scene reset restores what the
SDF defined; application state needs a `Phase::Reset` system.

Building needs `protoc` and the protobuf includes on PATH (Ubuntu:
`protobuf-compiler libprotobuf-dev`), for gz-sim-proto's schema generation.

```sh
CARGO_TARGET_DIR=target/embedder cargo run --locked --manifest-path examples/embedder/Cargo.toml
```

The `[patch.crates-io]` entries and the copied `Cargo.lock` are temporary:
a consumer cannot inherit the workspace's patched Rapier and prost-derive, and
`serde =1.0.229` is yanked, so a fresh resolve fails. FW18 removes both needs.
