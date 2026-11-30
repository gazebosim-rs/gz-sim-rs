# Local physics worklog

## 2026-11-30 — Building the local release candidate

The local source retains all upstream port crates, the XPBD solver and the GPU backend. The standalone walking tests retain their ground-contact and native-state comparisons. All five humanoid regressions passed and every Cargo target compiled with all features. The tests’ checkpoint feature also affects the two installed scene examples. Their dependency report includes `bincode` and `serde_arrays`. The Rust packager now copies bincode’s original `LICENSE.md` and verifies the accompanying texts against the actual Cargo inputs. The main simulator and control tools retain their runtime dependencies. [Notice file hashes](measurements/local-manipulation/local-split-notices.json)

## 2026-11-30 — Preserving the runnable local package

The package sources include the Rust installer checks, the upstream motor and pendulum worlds, controller journals and the recorded robot courses. Using the installation recipe from the full candidate reproduced all 997 static package files byte for byte, including the readme, worlds and gz-web-rs recordings. A fresh binary build and all release checks are still required on the proposed local source. [Run the candidate](LOCAL_CPU_MVP.md) · [Packaging measurement](measurements/local-manipulation/local-split-package-data.json) · [Full development history and previous measurements](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/MULTIFIDELITY_WORKLOG.md)
