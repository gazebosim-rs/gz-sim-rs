# Current selected delivery: R11 synchronized RGBD

R11 now integrates on Main `4f9ecae4bb6eb5f1cf939ffaacb75055cb251eea`,
including its unchanged soft-touchdown work. R10 remains accepted at
`c5ad39b34bf2dc64acf945a114071724c361f53f`; that was R11's original selection base.
Root adopted the independently Source-cleared contract and released implementation.
The third normal retired failed at strict coverage, with no failed test rows
in the twelve retained runtime channels. Its 32 controls and actual GPU/wire
oracles passed only as components; the full normal did not pass. Meaningful
camera and worker boundary regression Source is complete and independently
reviewed: 36 declarations retain all original assertions and strict gates, with
R11 production unchanged. Final documentation review precedes Root's next
consolidated required cycle. All three failed roots remain frozen; no successor result or
qualification is claimed. R11 remains unaccepted. Follow the docs/R11_SYNCHRONIZED_RGBD.md for
implementation. It selects programmatic-only co-located 64 by 64 RGB + metric
depth from one completed GPU render, one worker/schedule/capture cohort, strict
both-image demand and truthful zero-skew, coincident K/P/frame calibration.
Preserve M71 independent pairs, scalar 320 by 240 and all one-slot/lifecycle guards.
Dependencies are accepted R7 and R10/current Main. No CLI, distribution, browser,
point-cloud, stereo, ROS 2 or larger-pair expansion. Existing exact-source gates
and applicable real software-Vulkan camera proofs remain mandatory; no inherited
browser waiver or passing result. Root owns integration and operations.
The contract-adoption prerequisite is fulfilled. Finish the correction's whole
Source/documentation review before Root formats, freezes and binds the successor
for one consolidated required cycle. Do not run per-edit tests/lint/builds or
infer a passing result from Source review. Preserve the failed original tree and
evidence, Fuel, targets, pending trees and the persistent manual demo.

## Historical source checkpoint before R11 selection

# Current delivery: R10 bounded compound contact attribution

The owner directed R10 implementation through completion on 2026-12-12.
Read docs/R10_COMPOUND_CONTACTS.md, docs/DELIVERY_PLAN.md and docs/HANDOFF.md.
Integration base: Main 9b0c0878b14b0c427efb580da921fc5935dd943d.
Preserve its Touchdown, sensed-terrain and restored-sensor regressions alongside R10.
The checked R10 candidate 115f5558 on Main 574f78e2 retains its own normal, local
DATA and exact hosted CI passes; those do not qualify this combined Source.
Implementation is complete, but finish whole independent Source review before
one consolidated normal/strict, exact hosted CI and local/official DATA cycle.
Accepted R2–R9 remains at a2f7c607; its exception does not extend to R10.

Scope is Rapier f64 geometry attribution for one or two finite primitive collision
shapes per link, at most two contact sensors and 128 total collision identities.
Preserve the 64-point bound, canonical Contacts, independent demand/schedules,
immutable collision identity, reset/removal and effect-free unsupported rejection.
Use existing native compound construction and upstream Zenoh; add no solver,
transport, plugin or packaging framework. Do not expand meshes, joints, materials,
TPE or force/torque scope. Contact-free admission and legacy primitive behavior
remain intact. Complete implementation, regression source, docs and independent
review before one consolidated normal/strict/hosted/local/official check cycle.
Root alone releases and watches jobs. Do not run per-edit tests, lint or builds.

R2–R9 was accepted under the explicit owner browser-proof exception; that closed
phase remains waived/unverified, with all four failed attempts preserved. It does
not waive R10's gates. Preserve frozen trees, targets, Fuel and the persistent
manual demo. Current parent AGENTS.md owner guidance remains applicable.

## Historical source guidance for the accepted R2–R9 wave

# Current delivery: next-major release, R2–R9

Gazebo Rust 1.0.0 is accepted and published at commit
`13d674dde599afb8f93580b9e2168053c55e05bb`. Keep its source, assets and evidence
frozen. The owner authorized parallel next-major implementation on 2026-12-09
and selected the independent R9 wire client on 2026-12-10.
Read docs/NEXT_MAJOR_RELEASE.md, docs/DELIVERY_PLAN.md and docs/HANDOFF.md.

The first wave covers contact sensing, explicit URDF loading, exact-step
automation and truthful installed shutdown. The second integrates qualified URDF
trees, scalar 320x240 cameras and the unified twenty-tool CPU/viewer installation.
The parser producer is qualified at `9d9c8bb1efedc13d0676bf3a078be3374218d1d5`;
simulator consumers and packages require their own exact-source qualification.
Keep all phase guides' limits; in particular, scalar cameras admit 64x64 and
320x240, every pair stays 64x64, and the CPU package ships no camera worker.

R9 depends only on accepted R1. Read docs/R9_PYTHON_WIRE_CLIENT.md: one thin
external Python example uses upstream Zenoh and eleven canonical generated
schemas for finite Twist/zero braking, paired root/world Clock, physical M8 pose,
pause/reset and three sequential one-step controls with observed cuts. Explicit
endpoint/partition are mandatory; the client never owns server startup/shutdown.
No R8, browser, HTTP or in-process SDK prerequisite is introduced. Its prepared
venv and retained runtime evidence are separate from the R8 package.

Root integrates shared contracts and owns heavy verification releases. Finish
code, meaningful regression source, documentation and whole independent review.
After the active Core run retires and its complete available failure batch is
reviewed, integrate corrected R2–R8 and reviewed R9 for one consolidated required
normal cycle. No intermediate Core acceptance or gate reduction is required.
Preserve mandatory staged hooks, strict coverage, exact hosted CI and local/
official audits. The normal gate requires actual client proof on its retained
source-bound server; a separate fresh-client run against immutable 13d is
mandatory before claiming minimum 1.0 support. R8 package, clean installation,
installed controls and browser/lifecycle proofs remain separate obligations.
No source review or old evidence grants new acceptance. No per-edit checks,
inherited qualification, new reporting framework or weakened admission.
Continue to the next useful bounded phase after acceptance.

Preserve Fuel, frozen/pending trees, original evidence and the persistent manual
demo. Never stop/restart that demo without owner confirmation. DART, MuJoCo, Ruby
and owned C++ interoperability/infrastructure remain retired under current owner
guidance; historical statements below do not revive them.

## Architecture

For M12 integration, package ordinary copied files and explicit source/build
identities. Installed execution must not require the development checkout, RAM
symlinks, a compiler, native physics SDK or remote asset service. Serve the
existing viewer only on its admitted loopback origins and fail occupied ports
without touching their owners. Keep physics authoritative, canonical commands
and all accepted live/replay protocols unchanged. Document the actual binary
profile, system-library closure, browser requirements and limitations. Include
project and applicable dependency/asset license notices in the distribution.

- D28/D29 supersede earlier transport/Messages scope: keep sdformat-rs,
  gz-fuel-tools-rs and schema-only gz-msgs-rs independent. Use upstream Zenoh
  directly; no gz-transport-rs target, ZeroMQ compatibility, successor transport
  facade, custom Messages runtime, reflection framework, message CLI or codec work.
  Consumers generate bindings from pinned proto sources with maintained tools.
  Preserve historical work; migrate consumers before removing old runtime trees.
  Do not edit the active Fuel rewrite without an explicit handoff from its owner.
- Put simulator, sensors, physics integration, and residual math in this Cargo
  workspace. Do not copy the old repository layout into four isolated ports.
- Use Bevy ECS for entities, queries, change tracking, resources, and scheduling.
  Do not recreate EntityComponentManager or build a second general-purpose ECS.
- Use Bevy rendering. Do not port gz-rendering, Ogre, or gz-gui. Keep the server
  usable without a GPU, window, or renderer dependency enabled.
- D33 retires DART and MuJoCo product backends and all their pending work. Keep
  Rapier f64 and TPE. Preserve historical reference evidence and Fuel work. Do not
  implement Bullet or Bullet Featherstone. Backend limitations must be explicit.
- Do not introduce gz-cmake, gz-utils, gz-tools, gz-plugin, or gz-common successor
  repositories without an approved architecture decision. Preserve required
  behavior through standard libraries, dependencies, and focused workspace code.
- Reuse mature Rust libraries before writing general-purpose algorithms. Record
  the exact missing semantics and tests before adding residual math or utilities.
- Keep independent repositories free of Bevy and simulator dependencies. Shared
  value types must not create a dependency cycle through this monorepo.
- Build simulation systems into this workspace. Do not implement a dynamic system
  plugin loader, native system C ABI, extension host or replacement gz-plugin.
  Recognized legacy SDF plugin records are configuration for built-in systems.
- Activate systems only for loaded world/model requirements. An absent system has
  no scheduled callbacks, per-tick polling, owned heap state, workers or endpoints.
  Maintain demand through load/spawn/remove/reset transitions; release resources
  after the last consumer and reconstruct them outside stepping when needed.
  An empty query or a per-tick run condition alone does not meet absence criteria.
- Use f64 for authoritative physical state, SI units, explicit frame conventions,
  and integer simulation timestamps. Rendering transforms are derived data.
- Keep network, filesystem, and GPU waits outside the simulation's critical step.
  Bound queues and buffers; make overload behavior observable and tested.

## Correctness and evidence

- Preserve behavior, file formats, transport protocols, and existing test intent.
  New Rust APIs are allowed. Do not recreate the C++ API by default.
- Trace each upstream test to an unchanged harness, faithful Rust port, or an
  explicitly reviewed disposition. Keep fixtures and assertion strength. Missing
  hardware, skipped tests, and unimplemented features are not passing results.
- Production Rust line and region coverage must each be strictly greater than
  95%, for the workspace and every production crate. Follow `docs/TESTING.md` for
  feature coverage, exclusions, native code, shaders, and local/CI enforcement.
- Never weaken tests, inflate coverage with meaningless execution, delete hard
  code from the denominator, or alter numerical tolerances just to get a pass.
- Add meaningful negative, boundary, lifecycle, and regression cases. Fuzz parsers
  and ABI inputs. Test real backends as well as fakes.
- Measure performance against the pinned C++ implementation with equal settings.
  A backend change, reduced fidelity, or fewer sensors is not a rewrite speedup.
- Keep unsafe code in small audited boundaries. Document each unsafe invariant.
  Do not use unchecked Send/Sync to make a native engine fit Bevy scheduling.
- Do not allow Rust panics or C++ exceptions to cross an FFI boundary. Follow the
  chosen library's failure contract; unrecoverable native faults are not caught
  by catch_unwind. Test ownership, destruction, and concurrent shutdown.
- Run the required hooks and CI checks. Do not use `--no-verify`, skip failing
  jobs, or call an unavailable check successful. Report the exact limitation.

## Code and comments

- License original project code and documentation under Apache-2.0. New crates
  inherit the workspace license. Preserve imported license and attribution notices.
- New source files use `Copyright (C) YEAR Open Source Robotics Foundation` and
  `SPDX-License-Identifier: Apache-2.0`, after any shebang. Use the creation year;
  preserve original notices and years on imported material. Include LICENSE and
  NOTICE in distributions.
- Write ordinary, idiomatic Rust. Use concrete types and small cohesive modules.
  Add traits and indirection only for a real boundary or multiple implementations.
- Use names that express units, frames, and ownership where ambiguity matters.
  Avoid cryptic abbreviations, gratuitous one-liners, and repetitive wrappers.
- Keep code and comments concise, direct, and human. Comments explain a reason,
  invariant, unit convention, or non-obvious tradeoff; do not narrate the code.
- Document public contracts, failure modes, and safety requirements. Avoid filler,
  promotional language, generated essays, and speculative future abstractions.
- Use typed library errors. Reserve unwrap/expect for tests or a locally proven
  invariant with a clear explanation. Do not hide partial failure with defaults.
- A TODO needs a task ID, owner, and completion condition. No success-returning
  stubs or placeholder features in accepted milestones.

## Work protocol

1. Claim a bounded task from `docs/IMPLEMENTATION_TASKS.md`. Record owned files,
   dependencies, test IDs, and expected evidence before editing.
2. Read the relevant upstream code and tests at the pinned SHA. Documentation can
   be stale; confirm behavior in code and a reference run.
3. Inspect existing dependencies and modules before adding another implementation.
4. Implement one reviewable vertical slice. Update its test mappings, capability
   records, documentation, and benchmarks in the same change.
5. Run applicable checks and attach exact commands, versions, and results. State
   what remains unrun. Do not claim end-to-end success from a unit-only result.
6. Have a different reviewer examine semantics, test integrity, unsafe code, and
   performance evidence. The task author cannot approve their own test retirement
   or coverage exclusion. The reviewer need not be another AI agent.
7. Commit only owned changes. Do not reset another contributor's work. Changes to
   shared contracts need coordinated review before consumers are updated.

Completion means the task's acceptance evidence exists and required checks pass;
it does not mean only that the code compiles.

## Live progress

Update [the public tracker](https://gazebosim-rs.github.io/rewrite-progress/)
when a bounded task starts, a reviewed slice is accepted, a blocker changes, or
verification evidence changes. Follow the tracker repository's `status-contract.md`
and use its `scripts/update-status.py` to publish only `gz-sim-rs` status. Keep
local reports in ignored `artifacts/`. Repository agents own their own reports.
Reviewed increments do not complete broad plan packets; coverage is not progress.
The coordinator alone updates phase acceptance and individual system status.

## Continuation after explicit resume

The owner paused work on 2026-11-02. Do not resume implementation, agents,
checks or publication of pending feature candidates without explicit resume.
After resume, prioritize the current weekly delivery in DELIVERY_PLAN.md;
standing reviewed/checked publication authorization still applies. The
coordinator owns simulator/browser integration and phase acceptance. Choose
bounded work that advances the runnable milestone, not unrelated broad parity.
Keep required gates and accepted behavior intact; notify the owner about a
shipped milestone, a meaningful failure or a genuine product decision.

## Owner guidance (2026-10-27)

These answers from the owner apply to every agent, Claude or ChatGPT.

- Keep the real gates: tests, coverage above 95% per crate, the staged
  pre-commit hook, hosted CI, real C++ interoperability and preserved upstream
  test intent. Do not add process on top of them: no frozen proposal files,
  hash-bound review receipts, CPU/disk slot reservations, versioned reruns of
  the same check, or archiving every failed build. Keep `artifacts/` small.
- The coordinator may commit and push reviewed work to main, publish dashboard
  status, and edit sdformat-rs, gz-msgs-rs and gz-transport-rs. Never edit
  gz-fuel-tools-rs. List non-regenerable files for the owner before deleting.
- Ask the owner only for real product or dependency decisions, such as which
  native library build to depend on or what to reject; record each answer in
  DECISIONS.md. Make routine engineering choices yourself.
- Write status and reports in plain sentences. Earlier compressed shorthand
  could not be read by the next agent or the owner.

## Lessons from the P2 and P3 work

- Review catches real defects. Every adapter needed several fix rounds before an
  independent reviewer approved it. Give the reviewer the code and the author's
  claims to verify, not your conclusion, and have it re-check each fix commit.
- Native libraries differ by build. A test that passes against one library on
  `LD_LIBRARY_PATH` may abort against the pinned one (DART assertions). Pin the
  runtime library (DT_RPATH, run-time `dladdr` check) and test which file loaded.
- Treat a process abort from admitted input as a blocking bug, including inside
  third-party code. Search for them with child-process fuzz tests at the
  admission bounds, not only with hand-picked cases.
- Compare against the native engine before calling a behaviour a bug: the DART
  divergence reproduced exactly in the native plugin.
- Parity fixtures need the generating program, exact command and library
  hashes checked in, and must regenerate byte for byte.
- Lazy or batched work must not move a failure from the call that caused it to
  a later step; admitted edits must always compile and step.
- Changed-line coverage counts build scripts. Keep `main` in build.rs to one
  line over a tested function, and test it the way Cargo runs it.
- Measure performance claims against the native plugin with equal settings, and
  include the scene's real access pattern (queries after each edit), not only
  the easy case.
- Parallel agents each work in their own git worktree on separate crates. The
  coordinator owns shared files (workspace members, Cargo.lock, scene, CLI, CI)
  and lands each piece as one squashed commit through the hook.

