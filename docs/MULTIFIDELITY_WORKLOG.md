# Local physics worklog

## 2026-11-30 — Preserving the runnable local package

The package sources include the Rust installer checks, the upstream motor and pendulum worlds, controller journals and the recorded robot courses. Using the installation recipe from the full candidate reproduced all 997 static package files byte for byte, including the readme, worlds and gz-web-rs recordings. A fresh binary build and all release checks are still required on the proposed local source. [Run the candidate](LOCAL_CPU_MVP.md) · [Packaging measurement](measurements/local-manipulation/local-split-package-data.json) · [Full development history and previous measurements](https://github.com/gazebosim-rs/gz-sim-rs/blob/3d8c0fe2/docs/MULTIFIDELITY_WORKLOG.md)
