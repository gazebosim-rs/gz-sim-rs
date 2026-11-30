# Original four-worker hinge and sphere contacts

These fixtures come from the forward four-worker run of the Rust `two_sphere_hinge` example recorded on November 19, 2026. The controller drove the hinge at +0.010 N·m. A separate, uninterrupted Bevy simulation supplied the `direct` observation at each millisecond from tick 0 through 1800.

The source directory was `artifacts/multifidelity-two-sphere-hinge/four`. Its `states.jsonl` SHA-256 was `b9a501233e6a997377f364ca68db48aeeb59561cd70580d7432e9be492e276ff`. Its `summary.json` SHA-256 was `a661a827a1a07d6d93126d675b728655ff8a07140aba38eb614c54c326baba61`.

| Tick | Native checkpoint | SHA-256 of archived bytes |
| --- | --- | --- |
| 226 | Both spheres load the hinge | `9d835393a286cd1f7d7422bfff89e32bd3aa2f841364419f6cd972b98be0dc06` |
| 466 | First sphere released | `224f7ad035bc17f3a1b5993672f3126bc80e89ec02b823d606a3eb7c54d5c5ef` |
| 564 | Both spheres released | `2fb84038791e2599943d02c14a04207e9581862db4e6a3cf8ea004dd80360298` |
| 1292 | Spheres collide | `7bdbbe2133701d371b99008a012924a4dd5605b3dde04edaae34f4095ba25017` |

The three checkpoint files here are exact copies of the original archives. The tick-1292 archive is shared with the other compatibility tests in `../pair-warm-v1-tick-1292.gzmultisphere`.

To reproduce `direct.bin.lz4`, read the original JSON lines in order. For each row, deserialize `direct` as `MultiSphereObservation` using the locked serde_json float-roundtrip feature. Encode that observation with `bincode::serialize`, the same operation the original regression applied to its reference. Collect `(tick: u64, owners: [u8; 3], queued_effort_nm: f64, encoded_observation: Vec<u8>)` tuples in a vector. Apply `bincode::serialize` to the complete vector and then `lz4_flex::compress_prepend_size`. The compressed fixture SHA-256 is `92571a63fdcb46fe7e6e2173a47a9291744ef5303a5a6e4e1fef0e6056b5c7cd`.

Run the four continuations with `cargo test --locked -p gz-physics-distributed --test sphere_pair_legacy`. The test compares each restored pose, velocity, joint state and contact impulse through tick 1800.
