<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R4: bounded checked-step automation

R4 adds counted execution to the existing loopback `gz-sim-control` operator.
It uses the maintained viewer WebSocket and existing version-1 `operator_step`
requests and acknowledgments. It introduces no server protocol, transport layer
or dependency. This source candidate does not change the frozen 1.0 release or
claim that its new interface is already qualified or shipped.

## Interface

For a running server whose viewer socket uses an available loopback port:

```sh
gz-sim-control --port 19014 status
gz-sim-control --port 19014 step 0 0 --count 3
gz-sim-control --port 19014 status
```

The arguments are `step EPOCH TICK [--count N]`. Read the current epoch, paused
state and integer simulation time from `status` first. `TICK` is elapsed
milliseconds, not a scene sequence number; convert seconds and nanoseconds
exactly. The server must be paused, use exactly one-millisecond physics intervals
and have no pending steps. A stale epoch/tick, a running world, another interval
or a parked worker fence does not authorize a step.

`N` defaults to 1 and must be an integer from 1 through 10,000. The complete
`TICK + N` range must fit in `u64`; range errors fail before opening a socket.
The existing `step EPOCH TICK` syntax and its single JSON acknowledgment remain
unchanged. Counts describe simulation intervals, not a real-time rate promise.

One invocation holds one operator connection. It sends request IDs 1 through N,
one at a time, and advances the requested tick only after a matching version-1
acknowledgment confirms the same epoch, exactly the next millisecond and paused
state. It prints and flushes that acknowledgment before sending the next step.
The original five-second connection budget and one shared 60-second socket
operation deadline apply; the budget is not restarted for each step. The output
consumer must drain stdout. There is no automatic reconnect or replay after a
command has been sent. The existing pre-command handshake retry remains.

## Receipts and partial outcomes

Successful counted execution writes N newline-delimited JSON acknowledgments,
using the same fields as single-step output, and exits successfully. For example,
the final successful receipt above identifies request 3, epoch 0, seconds 0,
nanoseconds 3,000,000 and `paused: true`. Capture stdout as JSON Lines when
automating more than one step; it is not one JSON array or summary document.

This is a sequential operation, not an atomic transaction. A prefix may already
have executed when the invocation fails:

- A matching refusal is printed with `ok: false`; the process exits unsuccessfully
  and sends no further step. Earlier successful receipts remain valid.
- A lost, malformed or inconsistent receipt stops the invocation with an unknown
  command outcome. The server may have committed that interval even though no
  receipt for it was printed. Unrelated request IDs do not acknowledge a step.
- A stdout failure stops the invocation even if the server accepted the current
  interval. Its error distinguishes accepted/refused from an unknown outcome;
  no later step is issued.
- Reset, resume or another controller can invalidate the next checked cut. A
  counted command reserves no world transaction or exclusive control over Zenoh
  commands. The operator socket retains its existing single-peer ownership.

After an error, reconnect with `gz-sim-control --port 19014 status` and reconcile
the actual epoch/time/paused state and any retained receipt prefix before choosing
a new command. Never replay the original count blindly. To resume deliberately,
use the observed current cut and the remaining intended intervals. Reset creates
a new epoch and invalidates all old cuts.

## Owned batch and regression mapping

The isolated base is accepted 1.0 commit
`13d674dde599afb8f93580b9e2168053c55e05bb`. Root selected this independent bounded
automation slice alongside the separate ContactSensor work; it does not add
ContactSensor, wrench, GPU, viewer or broader Gazebo parity claims.

Owned files are `crates/gz-sim-cli/src/bin/gz-sim-control.rs`, the focused tests
below and this guide. Root owns global planning/support/Cargo/CI integration.
There are no new dependencies or test exclusions.

| Regression | Contract |
| --- | --- |
| `control_args.rs` | Legacy/default and min/max count parsing; zero, excess and malformed counts; complete tick overflow; expired deadline sends no further request. |
| `local_robot_operator/automation.rs` | Actual CLI/server counted receipts, Rapier M8 path and independently stepped multi-fidelity loaded-robot poses; stale cuts and reset epoch/pose lifecycle; second-receipt refusal, loss before delivery/after commit, invalid epoch/time/run mode/version/outcome and stale-ID filtering; explicit status reconciliation without replay. |
| `local_robot_operator/interrupted_step.rs` | Existing single-step interruption/output cases retained; counted output-sink failure commits only its first interval. |
| Existing `web_operator_step.rs` | Real maintained Bridge/Server admission, interval/negotiation/fence/replay refusal and concurrent run-mode change remain required. |

Complete this implementation, regression source, documentation and independent
source review before one consolidated required verification cycle. No tests,
builds or lint were run during source preparation. Acceptance still requires the
maintained hook, strict coverage, exact hosted checks and independent retained
and official evidence; unchanged frozen 1.0 evidence does not qualify R4.
