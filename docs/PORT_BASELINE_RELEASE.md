<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# v2.7.0 support-baseline release scope

[Halyard child 1 / milestone 2](https://halyard-ai.com/natekoenig/GazeboRS/milestones/2)
selects a maintenance support/documentation release from current Main. It adds
no new simulator capability; it includes the qualification-discovered correction below. Main has already accumulated capabilities
since v2.6.0; this release documents their bounded source domains without claiming
that pending renderer/sensor work is integrated or that full parity is complete.

Owned changes: the metric-depth correction described below, version metadata and matching existing optimization-policy keys;
[the source support matrix](PORT_BASELINE.md),
[current dataflow and measurement limits](PORT_DATAFLOW.md), the machine-readable
78-system/45-packet ledger, and regression checks for complete, unique traceability.
Existing optimization levels, coverage thresholds and required qualification workloads
are preserved, with a regression added for the depth correction. Historical test/release evidence and inventories remain intact.

Acceptance: every retained system and stable packet has inspected source evidence,
explicit limitations and a follow-up issue/milestone or owner retirement; current
support text no longer contradicts bounded contact publication; historical status
headings cannot select obsolete implementation. Independent source review precedes
one consolidated required check cycle. Then complete normal hooks, strict coverage,
exact hosted CI, local/official audits and applicable installed application proof.
No old browser waiver transfers. Use the maintained release admission, freshly
verify exact tag containment in authoritative Main, and publish only after gates pass.

[Issue 26](https://halyard-ai.com/natekoenig/GazeboRS/issue/26) owns implementation
and review; [issue 27](https://halyard-ai.com/natekoenig/GazeboRS/issue/27) records
actual qualification, timing, publication and failures. This document is a release
contract, not a passing receipt. The 45-minute cycle target remains a performance
goal. Reuse legitimate evidence and compatible warm compiler storage; report cache
misses, queueing, retries and actual total duration honestly.

Preserve newer walking and merged renderer work, Fuel ownership, the persistent
manual demo, pending/frozen worktrees and original evidence. Leave later Halyard
children in draft until their precise contracts are admitted. Closing this child
does not close imported umbrella requests or the retained-port primary milestone.

## Qualification-discovered depth correction

[Issue 312](https://halyard-ai.com/natekoenig/GazeboRS/issue/312) is a blocking
correction within this child. Two retained organized XYZ cloud checks exposed
oblique-face raster depth outside the existing `1e-4` metre bound. The correction
must retain actual GPU depth attachment/readback and the same acquisition cut,
cover plain and lit materials, and preserve the existing precision assertions.
It adds no sensor family or backend. CPU scene-ray substitution and a relaxed
tolerance are excluded. Original failed attempts remain failed; all applicable
checks and independent review are required for the corrected source.

The same regression exposed a late color-texture usage change during RGB-to-RGBD
transition. Owned initial and resized targets must admit copying from allocation
time; adding copy usage after GPU allocation cannot safely preserve the old image.

## Owner closeout exception (2026-12-31)

The owner approved the browser exception for this first Halyard child only.
Record browser qualification as **WAIVED BY OWNER / UNVERIFIED**; retain the
blocked attempt unchanged. All other checks, Main containment and release
admission remain required. The owner selected both children 001 and 002 for
v2.7.0, followed by the next child. This is not acceptance or permission to
stop the persistent demo, and no waiver transfers to later browser changes.
