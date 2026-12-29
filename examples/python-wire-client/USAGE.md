<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Independent Python wire example

This finite example controls the exact M8 `default` world through upstream Zenoh
and canonical generated Gazebo protobufs. It requires an explicitly selected,
privately owned server endpoint and partition. It never launches, stops or
restarts a server. Do not point it at the persistent manual demo.

The selected minimum server is accepted Gazebo Rust 1.0.0, commit
`13d674dde599afb8f93580b9e2168053c55e05bb`, running the unchanged
`examples/m8_diff_drive.sdf` with Rapier f64 and its authored 1 ms step. R8,
a browser and an in-process Python SDK are not prerequisites. Python Zenoh
1.10.2 versus server Rust Zenoh 1.8.0 remains a new wire-qualification boundary;
the prior server release does not establish that the new client passes.

## Prepare and invoke

The maintained preparation helper selects CPython 3.12, exact hash-pinned
`eclipse-zenoh==1.10.2` and `protobuf==6.33.5` wheels, and build-only protoc 33.5.
It generates the selected eleven canonical modules. The compiler, downloaded
originals and command logs remain in the separate work directory. Preparation
must pass before use; missing dependencies are errors, not skipped tests.

```sh
python3.12 -B scripts/prepare-python-wire-client.py \
  --prefix /absolute/new/r9-runtime --work /absolute/new/r9-prepare-work
```

Use `--offline-inputs /absolute/preserved/originals` when the exact maintained
input catalog has already been acquired. The resulting ordinary layout is
`PREFIX/client.py`, `PREFIX/generated/gz/msgs/*_pb2.py` and
`PREFIX/venv/bin/python`. This venv retains its normal absolute interpreter
paths; it is not advertised as relocatable or as a clean operating-system proof.

The server owner must independently supply the exact M8 fixture/server and a
new loopback port and unique partition containing no other publisher/server.
Accepted 1.0 takes its private Zenoh configuration through `ZENOH_CONFIG` and
the partition through `GZ_PARTITION`; it has no `--zenoh-config` option. Use
ordinary configuration with the owned TCP listener and multicast/gossip
disabled. Never alter an existing demo's configuration or lifetime.

Once that private server is ready, for example on an independently selected
free port 17459 with partition `r9-example`:

```sh
/absolute/new/r9-runtime/venv/bin/python -s -B /absolute/new/r9-runtime/client.py \
  --endpoint tcp/127.0.0.1:17459 --partition r9-example \
  --output /absolute/new/r9-course --timeout 60
```

The output directory must not already exist; its parent must exist. Endpoint
and partition have no defaults. Only explicit `tcp/127.0.0.1:1..65535` and
1..128 ASCII letters/digits/underscore/hyphen in the partition are admitted.
The client opens no listener and disables multicast/gossip discovery. A matched
publisher/queryable is readiness information, not an executed-command receipt.

## Course and observed semantics

The course resets to an observed time-zero paused cut, binds unique `robot`
and `base_link` IDs, and allows 0.5 simulation seconds to settle. It then runs:

1. Forward Twist 0.4 m/s while measuring at least 5 simulation seconds between
   fresh cuts, starting after the first submission returns. Composed physical
   displacement along the initial horizontal heading must exceed 0.1 m, with
   vertical drift below 0.05 m.
2. Zero Twist for at least 1 simulation second. Over a retained interval of at
   least 0.25 simulation seconds, 3D displacement must be below 0.03 m and
   absolute wrapped yaw change below 0.05 rad.
3. Turn Twist 0.8 rad/s for at least 3 simulation seconds. Positive wrapped
   physical yaw change must exceed 0.25 rad and remain below pi, followed by
   the same zero/braking observation.
4. Pause and observe exactly unchanged physical poses and simulation time for
   at least 2 wall seconds after draining in-flight publications. Require a
   fresh paired Clock/Pose end cut after the entire window; disconnection and
   an unchanged cache cannot satisfy it. Both endpoint events and their actual
   arrival interval are retained. Unsupported
   nonzero seed, a negative run-to-time and malformed WorldControl must each
   return an actual false Boolean. Empty reply bytes are a valid false Boolean.
5. Three sequential `pause=true, multi_step=1` queries. Each true admission
   must be followed by the independently observed exact next +1 ms root/world
   Clock cut before the next query. A short post-cut observation rejects an
   observed overshoot. Reset must restore time zero and exact initial pose rows.

These are newly selected client application criteria; they do not change any
existing numerical reference test or promise a real-time rate or instantaneous
M8 target tracking. The first current-server course failed the earlier two-second
forward window; that failed proof remains failed. The selected five-second
forward and three-second turn windows retain every physical bound and require
actual qualification; no successful longer course is inferred. Forward/turn
measurements are recorded before their predicates, including both raw pose/clock
cut references, actual simulation stamps and monotonic arrival intervals. Pose
publication is wall-throttled to about 60 Hz; the example does not require one Pose_V per advancing physics
step. While paused, the server continues publishing unchanged simulation cuts.

Both `@/PARTITION@/clock` and `@/PARTITION@/world/default/clock` must supply
identical full Clock bytes at a selected cut. Pose_V uses the aggregate Header
simulation stamp. Its entries are parent-relative LocalPose, leaf names and IDs,
without parent IDs. The known authored world→robot→base_link hierarchy is
explicitly composed; the client does not recover arbitrary-world hierarchy or
measure the `chassis` visual's local coordinates. Wheel encoder odometry is not
the physical-motion oracle. The external qualification owner binds the actual
server/fixture identities; leaf names alone cannot authenticate a scene.

Twist carries `gz.msgs.Twist` as the attachment. Clock and Pose_V attachments
are checked against their canonical full names. The control query sends raw
WorldControl and expects Boolean on the same key; it does not invent a reply
type attachment or encoding label. Boolean true means admission, not completed
motion/step/reset. There is no epoch field inferred from these messages and no
dependency on R4's separate JSON receipts.

A lost, duplicate, malformed or error reply leaves an unknown mutation outcome;
the client fails without replaying it. If a nonzero Twist was attempted, failure
cleanup attempts one compensating zero on the still-available transport, even
if journal capacity is exhausted. A returned put remains submission evidence;
failure cleanup never claims braking was confirmed. Connection loss is not a
braking guarantee. Callback admission/retirement shares one lock through bounded
conversion, enqueue and error storage. Retirement waits for every locally
admitted callback and bars later callbacks from mutating finalized state; their
already queued samples/errors are drained before success. This does not claim
that upstream joined its callbacks or runtime threads. The session is closed;
only the external process owner can
establish the actual OS exit and server/process cleanup.

## Evidence and limits

`events.jsonl` has contiguous stable indexes, raw payload/attachment bytes in
base64, actual keys/encodings, arrival monotonic timestamps, wall timestamps,
phase links, command attempts/returns and unique query outcome links. Physical
and step observations reference their original pose/clock event indexes so an
independent reader can recompute them. `result.json` separates course completion,
success/error/unknown and actual session/compensating-zero outcomes. It explicitly
leaves OS exit status to the external owner.

The callback queue is limited to 8192 samples and 8 MiB of charged retained
bytes; overflow fails visibly. Clock payloads are capped at 256 bytes, Pose_V
at 64 KiB/128 poses, attachments at 64 bytes; each clock/pose history retains
512 entries. This covers the selected 1 kHz M8 clock producer plus 60 Hz poses
across ordinary short query intervals; overload is not silently hidden. Query
reply channels hold four entries, queries have at most 3 seconds, and an observed
cut has at most 5 seconds within the course's default 60 seconds (CLI range
15..120). The journal has at most 100,000 events and 64 MiB less 64 KiB; the
result is at most 64 KiB, with explicitly flagged bounded error text.

Upstream session open/close and native API calls do not expose a universal hard
deadline. The qualification owner supplies a separate 120-second owned-process
watchdog and records actual termination/reaping; the script does not advertise
an internally guaranteed finite library shutdown or stop a server on timeout.

## Maintained regression entry points

After whole Source review, the coordinator runs the consolidated required gates.
The following commands describe the interfaces, not results already obtained:

For a reviewed recovery, `scripts/verify.py --python-wire-inputs /absolute/originals`
selects retained originals; `--staged` forwards that same selection to the
exported verifier. `GZ_PYTHON_WIRE_INPUTS` is the task-specific default when no
explicit option is supplied. The directory must be absolute, ordinary, canonical
and existing; invalid selections fail without falling back to acquisition.
The preparation helper still checks the original wheel/compiler hashes and
provenance. Unset selection keeps the pinned acquisition route used by CI.
Native proof, client runtime and coverage remain mandatory in either route.

```sh
PYTHONPATH=/absolute/new/r9-runtime \
  /absolute/new/r9-runtime/venv/bin/python -s -B -m unittest discover \
  -s examples/python-wire-client/tests -p test_client.py -v

R9_ENDPOINT=tcp/127.0.0.1:17459 R9_PARTITION=r9-example \
R9_EVIDENCE_ROOT=/absolute/new/owned-existing-r9-live-output \
R9_COURSE_EVIDENCE=/absolute/retained/standalone-course \
R9_COURSE_RECEIPT=/absolute/retained/standalone-course-receipt.json \
PYTHONPATH=/absolute/new/r9-runtime \
  /absolute/new/r9-runtime/venv/bin/python -s -B -m unittest discover \
  -s examples/python-wire-client/tests -p test_live.py -v
```

Root first runs the actual standalone CLI exactly once and retains its actual
process exit/source-bound receipt and course directory. The required retained
course consistency test consumes those originals and preserves all success
assertions; it does not run the course again in the unittest process. Root owns
the raw physical evidence reader and authoritative OS cleanup. Controlled
PYTHONPATH selects the installed client, with `-s -B`, sanitized environment and
no user-site/CWD shadow; `-I` would incorrectly ignore the explicit PYTHONPATH.

Unit controls use the real pinned generated modules and retained golden Clock
bytes, with test doubles only for deterministic failure/cleanup paths. Live
controls require a separately owned private server; absent environment inputs
fail instead of skipping. They retain real malformed/wrong-type/missing-type,
nonfinite/nonplanar and valid 16 MiB+1 Twist submissions plus actual subsequent
braked state. Submission/matching does not prove an individual callback rejected
the sample: private rejection/drop counter proof remains in the existing Rust
tests. Wrong partition/key and oversized WorldControl have no application reply
and remain unknown/isolation observations, never fabricated false admissions.
Those postconditions require fresh paired Clock/Pose cuts after the operations,
not cached pre-submission state.
The large generated messages exist only in qualification code, with a separate
bounded evidence directory per test. All sessions are closed; the test never
owns or stops the server. Root's driver retains authoritative process exits and
actual owned server/listener retirement.
