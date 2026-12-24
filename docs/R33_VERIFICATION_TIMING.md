<!-- Copyright (C) 2026 Open Source Robotics Foundation; SPDX-License-Identifier: Apache-2.0 -->
# v2.5 verification scheduling

The scheduling change refreshes the existing static longest-first cost table.
It preserves all four producers, complete discovered rosters, deterministic
assignment, the auxiliary reserve, resource limits, RAW inputs, coverage thresholds
and independent audits. It does not reuse a test result for changed source.

## Retained baseline

The accepted v2.4.0 commit is `5a096583acc043b3018d27e8258c1e20a4dcb618`.
[Simulator run 51477157577, attempt 1](https://github.com/gazebosim-rs/gz-sim-rs/actions/runs/51477157577)
completed in 43m24s. The renderer companion producer zero took 34m59s:
31m20s in verification and 1m58s uploading its retained evidence. The other
companion producer jobs took 25m43s, 21m26s and 21m55s. These are observed job
wall times, including their individual provisioning and retention work.

The original core artifact is `17725869406`; the companion artifact is
`17725103666`. Their original ZIPs, job timestamps and collection record remain
in the v2.4 qualification evidence. For each exact unit in the authenticated
headless, core-renderer and companion execution plans, take its stdout libtest
`finished in ...s` durations, convert the sum to centiseconds, and retain the
maximum across the three profiles. Keep the 31 units whose maximum is at least
120 seconds. Unit keys distinguish source path, logical module and exact case;
whole-root costs are not charged to each new split case.

The prior cost table came from R16. Examples of changed measured estimates:

| Unit | Prior estimate | v2.4 maximum |
| --- | ---: | ---: |
| Walking robot three-stride reset case | 268.31s | 435.06s |
| Parked spindle root | 158.03s | 266.48s |
| Serial impact inertia root | 127.46s | 243.45s |
| Four remaining terrain placements case | 1s fallback | 158.06s |

These are execution-cost estimates, not additive end-to-end wall times. Jobs
also build, run auxiliary qualifications and retain evidence; their execution
lanes overlap. The refresh does not establish an actual speedup. Report the
next hosted critical path and total release duration, including failures and
waits, against this baseline without attributing all changes to scheduling.

## Warm compiler storage

The v2.5 version bump changes only the 21 owned package versions in Cargo.lock
and the workspace version in Cargo.toml. Exact hash projections retain the
accepted compiler-storage namespace. Unlisted bytes, dependencies and modified
manifests retain their own identities; actual Source evidence and Cargo
fingerprints still contain the new version. Package-specific optimization
selectors and policy fixtures follow the owned version. Existing hooks,
coverage, audits and release admission remain required.
