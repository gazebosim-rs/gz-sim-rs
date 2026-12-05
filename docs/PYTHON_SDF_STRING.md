<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Python SDF-string workflow

This Source candidate adds `gz.sim.ServerConfig` and `gz.sim.Server` for one
bounded retained workflow: an SDF UTF-8 string of at most 16,384 bytes containing
exactly one empty named world, followed by a blocking unpaused single step.
It does not complete the retained Python family or qualify an installed module.

```python
from gz.sim import Server, ServerConfig

config = ServerConfig()
config.set_sdf_string('<sdf version="1.6"><world name="empty_world"/></sdf>')
with Server(config) as server:
    server.run(True, 1, False)
    assert server.has_entity("empty_world", 0)
```

The raw gate rejects explicit additional configuration, models, includes,
resources, plugins, lights, frames, joints and namespaces. It then uses the
maintained sdformat parser and Scene loader with `NoResources`. Comments and
whitespace are retained in the exact `sdf_string()` roundtrip; `sdf_file()` is
empty. Each Server owns its configuration snapshot. Changing ServerConfig later
cannot rename or replace an existing Server's world. Names are checked by the
actual SDF parser and endpoint admission rather than an invented ASCII rule.

Only `run(True, 1, False)` and runner 0 are admitted. Unsupported modes and invalid
configuration raise ValueError before mutation. Busy, wrong-thread, closed and
actual Server failures raise RuntimeError. The real prepare-run, prepare-IO and
tick paths must commit exactly one advancing iteration. `has_entity` reads the
live Scene world kind, Name and registered EntityId; there is no entity cache or
Python counter simulation. A real step error may describe partial work; no
transactional rollback guarantee is invented.

`has_entity(name, 0)` requires its explicit runner argument in this initial slice.
Iterations and runner IDs must be exact built-in integers within the u64 range;
negative, oversized and subclass/coercion inputs raise ValueError. Ownership is
checked first, so a foreign thread cannot replace that error with numeric
extraction failure. Admission does not invoke a user-defined `__index__` callback.

Objects belong to their creator thread. Frozen PyO3 classes hold Rust mutexes;
the creator ThreadId is checked before a nonblocking lock attempt. Construction,
run and close release the interpreter with `Python::detach`, capturing only Rust
arguments and the mutex owner. Guards are acquired and released within the
detached closure; Python objects, tokens and references never cross that boundary.
There are no Python callbacks or background simulation runner. The actual
Simulation and Server must satisfy Rust Send admission without unsafe adapters.

Import and configuration create no Server or transport. Each actual Server uses
an explicit Zenoh peer configuration with empty listen/connect endpoints and
multicast/gossip disabled, ignoring inherited endpoint configuration. Its UUID
partition isolates existing demos. Context exit closes the actual Server and
propagates the original Python exception. Explicit close is idempotent and shuts
down/drops real IO ownership while detached. RAII remains the fallback when a
caller omits close; it does not leak or orphan a worker to meet a deadline.
Existing Server IO shutdown joins have no established finite wall-time guarantee.
Future qualification must observe owned process/resource retirement with its
external watchdog; no such observation is claimed by this Source change.

## Build and import boundary

The supported environment is Ubuntu 24.04 x86_64, GIL-enabled CPython 3.12.
Module initialization rejects other interpreter versions, implementations,
free-threaded configuration or operating-system versions. `abi3-py312` is a
minimum ABI, not evidence for additional runtimes. The PEP 420 `gz` namespace has
no parent `__init__.py`; `python/gz/sim/__init__.py` exposes only these two classes.
The extension basename must be `_gz_sim_rs` in that package.

The crate pins upstream PyO3 0.30.1 with default features disabled and only
`macros` and `abi3-py312`. Ordinary Rust/embedded checks require explicit
`PYO3_PYTHON=/usr/bin/python3.12` and **unset**
`PYO3_BUILD_EXTENSION_MODULE`, linking the interpreter. Product code does not
initialize Python; the embedded regression harness explicitly does. Only a
separate optional distribution cdylib build may set
`PYO3_BUILD_EXTENSION_MODULE=1`. There is no obsolete `extension-module` Cargo
feature, auto-initialize feature, wheel tool or new packaging framework.
These policies follow the upstream [PyO3 build guide](https://pyo3.rs/v0.30.1/building-and-distribution.html)
and [detach API](https://docs.rs/pyo3/0.30.1/pyo3/marker/struct.Python.html#method.detach).

This integration ports the bounded binding onto current Main
`a6f6d20766748e0b9b46e2fc395841a2941b1a83`. Main's simulation, physics,
server, dependency patches, profile gates and matrix CI remain authoritative.
The binding is included in the workspace and its explicit `default-members`.
The coordinator owns the manifest/lock, verifier, CI and optional-package joins. The exact `.18` Python profile and its separate
build-input admission are retained.

The earlier `12523bcf` review branch completed its own normal, local retained
coverage, hosted CI and provisional package/install evidence. Its parent line
diverged from current Main. Those results remain historical evidence for that
branch; they do not qualify this integration, its profile graphs, metadata,
binaries or installed module. Fresh current-Source admission, mandatory local
and hosted gates, independent retained DATA, module ELF closure and installed
external consumers are still required. No Cargo resolution, build, test, import,
formatter, metadata or acceptance is claimed for this port. See
PYTHON_INDEPENDENT_DELIVERY.md for the coordinator's integrated scope.

## Retained regression scope

`crates/gz-sim-python/tests/fixtures/server_TEST.py` is the complete unchanged
4,563-byte native original at gz-sim commit
`71c60db31fddd5c98d2aa689e9a2cccb3548a0a3`, SHA-256
`8a4b7d179b82888983bae11dba3ff5b662125955108516df7000f2c5844a1356`.
The focused external consumer copies the complete original
`ServerConfigTest.test_set_sdf_string` body and imports only real supported
classes. It does not execute the original module's unsupported cases or provide
fake ECM/UpdateInfo classes to satisfy its imports. Rust and embedded-Python
controls additionally cover Send, strict admission, exact snapshots, committed
clock/identity, error purity, busy/thread precedence and actual close/context
ownership. Other file-loader, system-loader, callbacks, ECM, UpdateInfo, async and
broader scripting workflows remain open. All checks wait for complete Source
review and the consolidated final cycle.
