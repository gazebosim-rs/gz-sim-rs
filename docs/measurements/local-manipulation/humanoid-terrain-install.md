<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Installed humanoid course and local verification

The ordinary 1 ms and fine 0.5 ms examples both run from the Linux x86-64 preview. Use a fresh directory per invocation to retain the SDF, trace, outcome and recording for that trial. [Run from source](../../LOCAL_CPU_MVP.md#walk-a-humanoid-over-a-raised-platform) · [Run the installed preview](../../LOCAL_CPU_PACKAGE.md#walk-the-humanoid-over-a-5-mm-rise) · [Watch the six trials](humanoid-terrain-view.md)

## What the tests exercise

The 16 humanoid example tests cover both feet acquiring the deck, losing contact on a swing, rejecting unrelated floor loads, and repeating contacts across reset. A whole-robot test integrates the two measured foot impulses over 200 ms and checks them against the weight impulse plus the observed change in vertical momentum, with a 0.5% tolerance on the weight impulse. That check runs at 1, 0.5 and 0.25 ms. A second test reads the strongest native contact on one foot and brackets its force at each resolution. Both reset entry points clear the prior load. The local scene library passed 382 tests, including rejection of loaded walls, ceilings and a loose support. The Rapier library passed 126 tests and the core schedule retirement target passed 11.

The table uses LLVM source-based coverage from Rust 1.97.1. Counts are changed executable lines and changed source regions in simulator crates relative to `0a7a1d4`. They include the installed humanoid example and exclude regression-only modules. The instrumented runs include an adverse 30-second walk, its 0.5 ms reference, and native, scene, schedule and humanoid test binaries. The separate whole-repository release gate remains open.

| Crate | Changed lines exercised | Changed regions exercised |
| --- | ---: | ---: |
| gz-physics-multifidelity | 9/9 (100.00%) | 7/7 (100.00%) |
| gz-physics-rapier | 43/44 (97.73%) | 65/66 (98.48%) |
| gz-sim-cli | 388/392 (98.98%) | 661/691 (95.66%) |
| gz-sim-core | 13/13 (100.00%) | 17/17 (100.00%) |
| gz-sim-scene | 2/2 (100.00%) | 4/4 (100.00%) |

The separate Rust push-trace checker exercised 99.77% of its lines and 95.45% of regions across the 41 pairwise comparisons and invalid inputs. The replay-frame checker exercised 100% of its lines and 98.84% of its regions. The 500 ms immediately preceding each credited landing was independently checked in all 59 canonical push trials. [Physical outcomes and checked inputs](humanoid-push-envelope.md) · [Replay and browser measurements](humanoid-terrain-view.md)

## Clean installation and elapsed time

A fresh fetch of `acede48e41ec5e9b83a5dc5183753d1c4649642f` produced the x86-64 Linux preview with Rust 1.97.1. Its archive SHA-256 is `69b12e8137a06f9e589ee13e66a4e885cafa1e9cd45ab1c8b114dc307beb16ac`. An unprivileged Ubuntu 24.04 container ran with a read-only root and networking disabled, verified the package checksum manifest and executed five 30-second simulations. Every generated physical trace, outcome and native recording matched the source-run reference byte for byte. The installed level and 5 mm unpushed runs also reproduced their exact authored SDFs. Four installed runs used eight Bevy threads, compared with one for the source trials. The finer installed trial used one.

These are single end-to-end wall-clock observations on an AMD Ryzen 9 9950X3D, including the trace and replay writes. The unpushed 5 mm and level runs took 17.50 and 16.86 seconds. The 5 mm recover and fall trials took 17.20 and 17.36 seconds. Repeating the latter at 0.5 ms took 34.27 seconds. The machine also ran verification work during this measurement. [Build the preview](../../LOCAL_CPU_MVP.md#build-the-installable-preview) · [Hosted checks for the packaged source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46269151547)
