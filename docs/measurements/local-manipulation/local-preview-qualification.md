# Local course preview qualification

The Linux x86-64 preview was built from a detached checkout fetched from the upstream physics review branch at `5ebf12442de623214320b7fb0e477e36fc37ff8e`. The build used Rust 1.97.1, LLVM 22.1.6 and the locked workspace dependencies. The archive SHA-256 is `bd9a32db9d2234bd01b5900bb4bc662fafcf13758a32b7d4785066a4ee406c4f`. The GPU benchmark was run separately with real hardware. The CPU package includes its measured four-gripper recording. [Build and verify the package](../../LOCAL_CPU_MVP.md#build-the-installable-preview) · [Run the courses](../../LOCAL_CPU_PACKAGE.md#transfer-cloth-run-a-warehouse-and-inspect-humanoid-landings)

## Installed replay verification

An unprivileged user extracted the package inside a read-only Ubuntu 24.04 container with networking disabled. Every file matched the package checksum manifest. The installed executables regenerated both cloth recordings, both thirty-second humanoid recordings and the 100,000-deck warehouse recording byte for byte. The cloth particle histories, humanoid schedules and outcomes, and warehouse sensor trace also matched their archived results. After the paused deck removal, reset reproduced the fleet’s first state digest. The verifier can be run from a fresh checkout using the documented command. [Installed regression command](../../LOCAL_CPU_MVP.md#build-the-installable-preview)

## Tests and coverage

1,261 distinct CPU regression tests passed across the five local backend packages, selected scene integrations and the CLI. This count includes four opt-in tests. Running the 100,000-deck reset in two layouts brought the total to 1,262 passing executions. All five existing Rust implementations of the dynamic-backend interface compiled. A separate feature-on compile covered GPU and distributed consumers of that interface. Twenty humanoid example tests, the independent landing analysis test, the cloth and warehouse fixture tests, and five GPU hardware/scene regressions exercised the new paths. [Cloth cases](cloth-course.md) · [Fleet cases](warehouse-fleet.md) · [GPU cases](gpu-gripper-live-actions.md) · [Humanoid cases](humanoid-landing.md)

Each affected product crate exceeded 95% on both changed executable lines and changed mapped regions. Counts compare with the preceding cable preview at `696be5d` and combine disjoint source files from native CPU and hardware GPU runs. The counts include the installed examples. Regression-only modules and standalone audit tools are outside these product-crate totals. The previous repository-wide coverage deficit and hosted checks remain separate release gates. [Repository gate](../../PHYSICS_RELEASE_ROADMAP.md#starting-point-and-first-release) · [CI for the package source](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/46273520200)

| Crate | Changed lines | Changed mapped regions |
| --- | ---: | ---: |
| gz-physics | 11/11 (100.00%) | 3/3 (100.00%) |
| gz-physics-gpu | 7/7 (100.00%) | 12/12 (100.00%) |
| gz-physics-multifidelity | 10/10 (100.00%) | 8/8 (100.00%) |
| gz-physics-rapier | 51/51 (100.00%) | 93/94 (98.94%) |
| gz-sim-cli | 541/546 (99.08%) | 1,094/1,138 (96.13%) |
| gz-sim-scene | 55/57 (96.49%) | 113/115 (98.26%) |

The six native recordings were played and rewound in gz-web-rs. Cloth included independent particle positions, the warehouse included four sensor indicators, the GPU sample matched the dense run and the two walks included millisecond frames at touchdown. The source guides link the captures and raw receipts. [Recordings and comparison table](local-physics-checkpoints.md)
