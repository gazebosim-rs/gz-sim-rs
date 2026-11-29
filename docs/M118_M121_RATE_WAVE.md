<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# D31 combined qualification: native dependency closure and M118–M121 rates

One bounded candidate combines the completed scalar RGB/depth and original-pair
RGB/depth rate APIs with the concrete native package correction blocking hosted
qualification. Each phase retains its five-working-day budget including review
and gates. No additional runtime, service, solver, transport or backend is added.

## Correction after the first combined check

The frozen `3aa4c836` attempt exposed three related finding classes. Its shared
`is_due` change bypassed IMU's collective raw-deadline gate, causing three retained
IMU cases to fail. Restore `is_due` and use `is_direct_update_due` only for direct
camera admission; the two new schedule controls explicitly distinguish both gates.
Two new pair-rate error-ordering controls failed before their assertions because
five constructors used empty default partitions; give them valid isolated UUID
partitions without changing production admission. Four new real-worker controls
captured a PID before asynchronous supervisor startup assigned it. Wait boundedly
for both original PIDs at the unchanged 1 ms simulation time, without pumping;
then retain every strict same-PID, lifetime, protocol and frame assertion.

These are corrections to the unqualified rate candidate. Every pre-parent test
and fixture remains unchanged. The amended new controls keep their identities,
assertions and native timing/depth oracles. Preserve the failed candidate and its
original logs. Inspect all remaining original-run findings before releasing one
consolidated retry; no per-edit trials or weakened checks.

The native27 build and retained review passed for builder tree `3aa4c836` and all
eight native inputs remain exact. Reuse that native result through its unchanged
input/payload closure, keeping the builder tree distinct from this new candidate.
Reuse only retired owned ordinary compiler objects when their custody is proven;
all product tests, coverage profiles, RAW data and packets must be newly produced.

## Authority, actual parent and preserved failures

D31 permits independent bounded source work to be frozen in one cohesive candidate
before one unchanged full normal and exact hosted CI. The independently reviewed
2026-11-29 amendment replaces only prospective serial intermediate M117 hosted/
official qualification and M118→M119→M120→M121 check/adoption ordering. Logical
source dependencies and every phase's actual feature evidence remain required.

The REAL Git parent is 04b31ed536f43f8ba4b26024b0dea4c48b349b5a, tree79f128dd.
Its full normal passed in 4471.325917735 seconds and independent local DATA passed.
Its exact hosted run46296852604 attempt1 failed before product verification: signed
snapshot update succeeded, then locked libsqlite3-dev2.8 required runtime2.8 while
APT selected2.11. Preserve the failed run, original ZIP, earlier normal failures
and reader-method failure. No failed or prior result qualifies the new candidate.
The parent is locally qualified, not fully qualified or accepted.

## Complete source composition

The initial 1910-file copy is byte/blob/numeric-mode exact reviewed rate-wave tree
b677f574, retaining final M121 rate Rust and all48 new control bodies. It also
retains the exact04b triggered-depth CLI correction and all68 M116/M117 identities.
The source-preparation clones and their old contracts remain frozen history.

The native correction preserves all15 original package versions and adds12 exact
runtime/tool-data pins forced by17 hard dependency equalities. All27 packages and
40 suite occurrences are present in the retained signed snapshot metadata. The
unchanged archive3023bc35 has22630400 bytes and nine original members. Bind full
Depends and Pre-Depends fields to the signed records, preserve folded/final Debian
records, and reject missing, mismatched, conflicting or ambiguous exact endpoints.
This validates strict equality closure, not general APT/provider/recommendation
resolution or installation success. Keep signatures, SHA/size checks and Ruby
rejection. No alternate snapshot, mirror, signature or workflow bypass is selected.

The native author leases only planning/zenoh-native-lock.json,
planning/zenoh-native-packages.json, scripts/bootstrap-zenoh-native.py,
tests/test_bootstrap_zenoh_native.py and docs/ZENOH_NATIVE_REFERENCE.md. Root owns
shared integration/docs/catalog, Git/index/provenance and serial execution. Four
meaningful Python cases are append-only; all510 old bodies/assertions remain.
The declaration target becomes514 only after the actual authored census.

## One consolidated qualification cycle

Finish the implementation, regression source, docs/catalog and whole independent
Source review. Batch findings before any affected formatter or check. The lock,
package pins and bootstrap change three of the eight native inputs: no old SDK
admission transfers. Separately review actual host27 package/tool/library admission,
then one fresh native reference build/probe and independent retained consistency.
This contract authorizes no host package installation or downgrade.

Root then releases ONE unchanged mandatory full normal on the final exact source.
Retain strict >95% production line AND region coverage per crate/workspace and all
changed-line thresholds against ALL22 retained actual commit bases plus actual04b
as the23rd. Never substitute a source tree or nonexistent future phase commit.
Observe every116 distinct Rust identity:115primary plus one feature-disabled
auxiliary, H32/R98/shared15/public51/private65. The48 new rate controls comprise
M11814(H2/R14/shared2), M11910R, M12012R and M12112R. Required broader observations
are472headless/448renderer and the actual final Python census, projected514.
Each phase retains its own actual package/harness/path/profile/case observations
on this SAME new commit. These counts are obligations, never declared passes.

A genuine normal pass requires independently reviewed retained local DATA and four
once-only final RAW comparisons with fresh closures. Follow it with ordinary
nonforced exact review-ref publication, actual automatic exact-head hosted success
and independent original-artifact official audit. Success collectors stay held on
any failure. No coverage union, pass transfer, weakened threshold, dropped control
or per-package trial is allowed. Inspect all available real failures and batch
corrections before affected reruns. Keep all host floors, allocation reserves,
actual exits, bounded transcripts, final guards and Root-only serial watching.

## Feature and acceptance boundaries

Preserve scalar/pair mode refusals, pure validation/error ordering, original IDs,
peer cadence, pending deadlines, in-flight sequence ownership, surviving subsets,
worker retirement and reset reconstruction. Retain actual software-worker RGB and
depth Image/CameraInfo oracles, calibration and canonical stamps. M69's4096 depth
pixels remain finite with1e-4 tolerance and1.8m/2.8m centers.

One qualified shared commit may provide all six phases' own evidence; qualification
is separate from acceptance. Keep every formal M77 browser and owner-confirmed
shutdown, Main promotion, release/install and Latest proof. Accepted76phases/
202slices, Fuel and the persistent demo remain unchanged. No demo stop/restart,
cleanup, Ruby, DART/MuJoCo or unrelated work is authorized.
