# Embedding gz-sim-rs

A crate outside the gz-sim-rs workspace that uses the simulator as a library
(D36); `src/main.rs` is the walkthrough. Add systems, components and resources
before handing the `Simulation` to `Server::new`. Scene reset restores what the
SDF defined; application state needs a `Phase::Reset` system. A loaded world
starts paused.

A consumer needs:

- rustc 1.97.1 or newer;
- `protoc` and the protobuf includes installed (Ubuntu: `protobuf-compiler
  libprotobuf-dev`), for gz-sim-proto's schema generation;
- `TCP_LINGER_TIMEOUT=0` in the environment when zenoh-link-tcp compiles, as
  this repository's `.cargo/config.toml` sets, or a stopped peer can delay
  shutdown by up to 10 s.

```sh
CARGO_TARGET_DIR=target/embedder cargo run --manifest-path examples/embedder/Cargo.toml
```

Keep `CARGO_TARGET_DIR` outside `examples/`: release qualification hashes every
file under it.
