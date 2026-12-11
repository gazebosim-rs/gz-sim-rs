<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# R5: installed application shutdown outcomes

The installed `gz-preview run` owns its simulator process group and HTTP server.
An owner stop request triggers the existing SIGINT/finite cleanup watchdog path;
it no longer makes the launcher return success before the child has exited.
After reaping and HTTP cleanup, the launcher returns the actual simulator exit
status. A negative POSIX signal status maps to `128 + signal` (SIGINT 130,
SIGKILL 137). A clean simulator exit remains zero; an unknown exit or failed
cleanup raises an error instead of claiming success.

This distinguishes an application failure racing with an owner stop from clean
application shutdown. Camera runtime retirement still requires a reaped owned
child; cleanup errors preserve the primary exception and retained runtime rules.
No process outside the launcher's own group is signaled. Occupied ports still
fail without disturbing their owners, and the fresh viewer asset URL is unchanged.

Manual sessions retain no automatic expiry. Finite cleanup watchdogs and test
fault watchdogs are not session timers. This change does not authorize stopping
or restarting the owner's existing live demo.

Regression source covers clean/nonzero/signal/unconfirmed exits after an owner
stop, actual owned subprocesses with clean and failed SIGINT handlers, and the
retained escalation, HTTP cleanup, signal restoration and camera-failure controls.
Implementation is not qualification: complete independent Source review before
the integrated staged hook, strict coverage, exact hosted CI and required audits.
The released 1.0 launcher and assets remain unchanged.
