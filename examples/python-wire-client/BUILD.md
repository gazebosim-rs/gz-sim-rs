<!-- Copyright (C) 2026 Open Source Robotics Foundation -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Prepare the independent Python example

The implementation and regression source require independent review before the
first preparation or qualification run. No wheel/compiler download, installation,
generation or import has run during Source preparation. Root owns actual release
of those operations and the mandatory client/server proof.

Use CPython 3.12 on Ubuntu 24.04 x86-64 with its standard `venv`/ensurepip support,
ordinary CA certificates. Choose two **new absolute paths**
under existing directories you own. Neither path may contain the other. For
example, after authorization:

```sh
python3.12 -B scripts/prepare-python-wire-client.py \
  --prefix /absolute/path/to/new-client \
  --work /absolute/path/to/new-preparation
```

The helper copies this product's `client.py`, all eleven canonical generated
`gz/msgs/*_pb2.py` modules and the schema/license sources into the runtime prefix.
Its standard `venv/bin/python` installs precisely the two pinned binary wheels
from `requirements.txt`, using local files, `--no-index`, `--no-deps`,
`--require-hashes`, binary-only selection and no pip cache. Standard venv bootstrap
pip is supplied by the selected Python installation; no third dependency is
downloaded. The wheel installer preserves wheel metadata and distributed license
files; retained original wheels preserve the complete publisher inputs.

`inputs.json` pins the official artifact URLs, hashes and wheel byte counts. The
compiler ZIP's exact size is not known at selection: its published hash and
16 MiB cap are mandatory, and its actual size is recorded when acquired. All
original wheels/ZIPs, build-only `protoc` executable and raw command channels stay
in the separate work directory. The compiler does not enter the runtime prefix.
The existing Rust generator and server dependencies are unchanged.

Already acquired exact originals may be supplied without network access:

```sh
python3.12 -B scripts/prepare-python-wire-client.py \
  --prefix /absolute/path/to/another-new-client \
  --work /absolute/path/to/another-new-preparation \
  --offline-inputs /absolute/path/to/preserved-originals
```

The input directory must contain the three exact filenames from `inputs.json`;
every body is independently checked against the same pin. It is read only.
Global environments, caches and old prefixes are never modified. Failed attempts
retain their partial originals, prefix, separate stdout/stderr and actual returned
integer exits. A process-owner exception records the exit as `UNKNOWN`, fails the
attempt and retains partial channels rather than guessing the child's exit.
Keep both directories when investigating a failure; use new paths for a retry.

Child environments do not set `HOME`. Preparation uses its new work directory's
`TMPDIR` and `XDG_CACHE_HOME`, `/dev/null` for pip configuration, and pip's explicit
isolation/no-index/no-cache options.

The helper uses standard-library HTTPS streaming with a strict actual-byte cap,
HTTPS-only redirects and no inherited proxy settings. Each acquisition runs
under the maintained process owner's 120-second bound. It bounds command channels at 1 MiB each
and the whole preparation at 15 minutes. Generated output must be exactly eleven
bounded Python modules. It checks the consumer's fixed 216-file manifest identity,
all eleven original hashes and the exact reachable import closure before invoking
the compiler. It rechecks Source and original inputs before reporting completion.

`provenance.json` in both new directories records Source/input/output hashes,
the selected Python version, original artifact locations, compiler identity and
every actual command/channel/outcome. `PREPARED_NOT_QUALIFIED` is preparation only;
the caller must also retain the actual successful helper process exit. It is not
a clean-OS installation, a relocatable venv, an accepted package or proof that
Python Zenoh 1.10.2 interoperates with Rust Zenoh 1.8.0. Actual imports, native DSO
closure, byte-level and physical wire proof, cleanup and all selected gates are
still required. Runtime invocation uses the prepared interpreter:

```sh
/absolute/path/to/new-client/venv/bin/python -I \
  /absolute/path/to/new-client/client.py --help
```

See [USAGE.md](USAGE.md) for the finite course and explicit private endpoint and
partition. The client never starts or stops a server; preserve existing demos.
