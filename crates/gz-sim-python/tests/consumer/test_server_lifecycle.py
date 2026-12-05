# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""External installed-package consumer; run only under an owned watchdog.

This does not supervise or terminate itself. The external supervisor must bind
the real package/consumer bytes, constrain time/output, and retain/reap the actual
child. Server.close has no invented finite-time or global thread-exit guarantee.
"""
import argparse
import hashlib
import importlib
import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import re
import socket
import stat
import sys


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def identity(info):
    return (info.st_dev, info.st_ino, info.st_mode, info.st_size,
            info.st_mtime_ns, info.st_ctime_ns)


def ordinary(path, maximum, *, expected_sha=None, expected_mode=None, contents=False):
    require(path.is_absolute() and path.resolve(strict=True) == path,
            "installed path is not absolute/canonical or traverses a link")
    before = path.lstat()
    require(stat.S_ISREG(before.st_mode) and before.st_size <= maximum,
            "installed file type/size exceeds its closed bound")
    if expected_mode is not None:
        require(stat.S_IMODE(before.st_mode) == expected_mode, "installed file mode differs")
    digest = hashlib.sha256()
    data = bytearray() if contents else None
    total = 0
    with path.open("rb") as stream:
        require(identity(os.fstat(stream.fileno())) == identity(before), "file changed before open")
        while block := stream.read(64 * 1024):
            total += len(block)
            require(total <= maximum, "installed file grew beyond its bound")
            digest.update(block)
            if data is not None:
                data.extend(block)
        require(identity(os.fstat(stream.fileno())) == identity(before), "open file changed")
    require(identity(path.lstat()) == identity(before) and total == before.st_size,
            "installed file custody changed")
    sha = digest.hexdigest()
    if expected_sha is not None:
        require(sha == expected_sha, "installed file hash differs")
    result = dict(path=str(path), sha256=sha, bytes=total, mode=stat.S_IMODE(before.st_mode))
    return (result, bytes(data)) if contents else result


def process_identity():
    with Path("/proc/self/stat").open("rb") as stream:
        raw = stream.read(8193)
    require(len(raw) <= 8192, "process stat exceeds bound")
    # comm may contain spaces or ')'; Linux's remaining scalar fields follow
    # its final closing parenthesis. starttime is field22, index19 after comm.
    end = raw.rfind(b")")
    require(end > 0 and raw[:raw.index(b" ")].isdigit(), "invalid process stat")
    fields = raw[end + 1:].split()
    require(len(fields) >= 20 and fields[19].isdigit(), "missing process starttime")
    pid = int(raw[:raw.index(b" ")])
    require(pid == os.getpid(), "process PID differs")
    return dict(pid=pid, start_ticks=int(fields[19]))


def owned_socket_inodes():
    result = set()
    with os.scandir("/proc/self/fd") as entries:
        for count, entry in enumerate(entries):
            require(count < 4096, "owned fd inventory exceeds4096")
            try:
                target = os.readlink(entry.path)
            except FileNotFoundError:
                continue  # A fd may retire; the repeated socket set must still agree.
            match = re.fullmatch(r"socket:\[(\d{1,20})\]", target)
            if match:
                result.add(int(match[1]))
    return result


def owned_tcp_listeners():
    before = owned_socket_inodes()
    rows = []
    for family in ("tcp", "tcp6"):
        with Path("/proc/self/net", family).open("rb") as stream:
            raw = stream.read(1024 * 1024 + 1)
        require(len(raw) <= 1024 * 1024, "TCP table exceeds1MiB")
        lines = raw.splitlines()
        require(1 <= len(lines) <= 4097, "TCP table row bound differs")
        for line in lines[1:]:
            fields = line.split()
            require(len(fields) >= 10 and fields[9].isdigit(), "invalid TCP table row")
            inode = int(fields[9])
            if fields[3] == b"0A" and inode in before:
                rows.append(dict(family=family, inode=inode, local=fields[1].decode("ascii")))
    require(before == owned_socket_inodes(), "owned socket inventory changed during observation")
    return sorted(rows, key=lambda row: (row["family"], row["inode"], row["local"]))


def closed_refusals(server):
    observed = []
    for name, call in (("run", lambda: server.run(True, 1, False)),
                       ("has_entity", lambda: server.has_entity("installed_lifecycle", 0)),
                       ("__enter__", server.__enter__)):
        try:
            call()
        except RuntimeError as error:
            require(str(error) == "server is closed", "wrong closed-object refusal: " + str(error))
            observed.append(name)
        else:
            raise RuntimeError("closed object accepted " + name)
    return observed


def consume(prefix, expected_manifest, report):
    require(sys.implementation.name == "cpython" and sys.version_info[:2] == (3, 12)
            and sys.platform == "linux" and os.uname().machine == "x86_64",
            "selected system CPython3.12/Linux/x86-64 consumer required")
    require(Path(sys.executable).resolve(strict=True) == Path("/usr/bin/python3.12").resolve(strict=True)
            and sys.flags.isolated and sys.dont_write_bytecode,
            "invoke the system interpreter with -I -B")
    require(prefix.is_absolute() and prefix.resolve(strict=True) == prefix and prefix.is_dir(),
            "ordinary canonical installed prefix required")
    manifest_card, manifest_bytes = ordinary(prefix / "manifest.json", 16 * 1024 * 1024,
                                               expected_sha=expected_manifest, contents=True)
    manifest = json.loads(manifest_bytes)
    require(type(manifest.get("schema_version")) is int and manifest["schema_version"] == 1
            and isinstance(manifest.get("files"), dict), "installed manifest schema differs")
    verifier_entry = manifest["files"]["bin/gz-preview"]
    verifier_path = prefix / "bin/gz-preview"
    verifier_card, verifier_bytes = ordinary(verifier_path, 1024 * 1024,
                                             expected_sha=verifier_entry["sha256"], expected_mode=0o755,
                                             contents=True)
    require(verifier_card["bytes"] == verifier_entry["bytes"], "installed verifier size differs")
    # This is the actual installed, hash-bound maintained verifier, not an
    # imported source checkout or a second manifest/notice implementation.
    loader = importlib.machinery.SourceFileLoader("installed_preview_verifier", str(verifier_path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    require(spec is not None, "installed verifier has no module specification")
    verifier = importlib.util.module_from_spec(spec)
    # -B prevents cache writes, not reads. Execute only the exact bounded bytes
    # admitted above, before the complete verifier can reject stray cache files.
    exec(compile(verifier_bytes, str(verifier_path), "exec", dont_inherit=True), verifier.__dict__)
    require(verifier.verify_prefix(prefix) == manifest, "complete installed verification differs")
    binding = manifest["python_binding"]
    module_path = prefix / "python/gz/sim/_gz_sim_rs.abi3.so"
    namespace_path = prefix / "python/gz/sim/__init__.py"
    admitted = {}
    for role, path, maximum in (("module", module_path, 256 * 1024 * 1024),
                                ("namespace", namespace_path, 1024 * 1024)):
        require(binding[role] == path.relative_to(prefix).as_posix(), "Python role path differs")
        admitted[role] = ordinary(path, maximum, expected_sha=binding[role + "_sha256"], expected_mode=0o644)
    require(not any(name == "gz" or name.startswith("gz.") for name in sys.modules),
            "Gazebo namespace was already imported")
    sys.path.insert(0, str(prefix / "python"))
    sim = importlib.import_module("gz.sim")
    gz = sys.modules["gz"]
    extension = sys.modules["gz.sim._gz_sim_rs"]
    require(gz.__file__ is None and gz.__spec__.origin is None
            and list(gz.__path__) == [str(prefix / "python/gz")], "parent namespace origin differs")
    for value, path, loader_type in ((sim, namespace_path, importlib.machinery.SourceFileLoader),
                                     (extension, module_path, importlib.machinery.ExtensionFileLoader)):
        require(value.__file__ == str(path) and value.__spec__.origin == str(path)
                and isinstance(value.__spec__.loader, loader_type), "Python module origin/loader differs")
    require(sim.Server is extension.Server and sim.ServerConfig is extension.ServerConfig,
            "namespace does not export the actual extension classes")
    report.update(manifest=manifest_card, installed_verifier=verifier_card, installed_python=admitted,
                  namespace_paths=list(gz.__path__), wrapper_origin=sim.__spec__.origin,
                  extension_origin=extension.__spec__.origin)
    require(owned_tcp_listeners() == [], "pre-existing owned TCP listener")
    config = sim.ServerConfig()
    xml = '<sdf version="1.6"><world name="installed_lifecycle"/></sdf>'
    config.set_sdf_string(xml)
    require(config.sdf_string() == xml and config.sdf_file() == "", "configuration differs")
    observations = []
    report["observations"] = observations
    # Genuine method control: the observer must see THIS consumer-owned socket
    # and its retirement. It is never attributed to the Gazebo binding.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sentinel:
        sentinel.bind(("127.0.0.1", 0))
        sentinel.listen(1)
        inode_match = re.fullmatch(r"socket:\[(\d{1,20})\]", os.readlink(f"/proc/self/fd/{sentinel.fileno()}"))
        require(inode_match is not None, "sentinel socket inode unavailable")
        sentinel_inode = int(inode_match[1])
        listeners = owned_tcp_listeners()
        require(len(listeners) == 1 and listeners[0]["inode"] == sentinel_inode
                and listeners[0]["family"] == "tcp", "listener observer did not see its real control")
        report["method_control_listener"] = listeners[0]

        def no_binding_listeners(phase):
            rows = owned_tcp_listeners()
            require(rows == listeners, "unexpected owned TCP listener at " + phase)
            observations.append(dict(phase=phase, binding_listeners=[], consumer_control_retained=True))

        explicit = sim.Server(config)
        try:
            require(explicit.run(True, 1, False) is True and explicit.has_entity("installed_lifecycle", 0),
                    "explicit server did not perform its real single advancing run")
            no_binding_listeners("explicit_open")
        finally:
            require(explicit.close() is None, "explicit close did not return None")
        require(explicit.close() is None, "explicit close is not idempotent")
        observations.append(dict(phase="explicit_closed", refused=closed_refusals(explicit)))
        no_binding_listeners("explicit_closed")
        contextual = sim.Server(config)
        with contextual as entered:
            require(entered is contextual and entered.run(True, 1, False) is True
                    and entered.has_entity("installed_lifecycle", 0), "context server did not run")
            no_binding_listeners("context_open")
        observations.append(dict(phase="context_closed", refused=closed_refusals(contextual)))
        no_binding_listeners("context_closed")

        class ContextSentinel(Exception):
            pass

        exceptional = sim.Server(config)
        expected = ContextSentinel("consumer context exit must not suppress this exception")
        try:
            with exceptional as entered:
                require(entered is exceptional and entered.run(True, 1, False) is True,
                        "exception context server did not run")
                no_binding_listeners("exception_context_open")
                raise expected
        except ContextSentinel as actual:
            require(actual is expected, "context replaced the consumer exception")
        else:
            raise RuntimeError("context suppressed the consumer exception")
        observations.append(dict(phase="exception_context_closed", refused=closed_refusals(exceptional)))
        no_binding_listeners("exception_context_closed")
    require(owned_tcp_listeners() == [], "consumer control listener did not retire")
    require(config.sdf_string() == xml and config.sdf_file() == "", "close changed the source configuration")
    require(verifier.verify_prefix(prefix) == manifest, "installed files changed during consumption")
    for role, path, maximum in (("module", module_path, 256 * 1024 * 1024),
                                ("namespace", namespace_path, 1024 * 1024)):
        require(ordinary(path, maximum, expected_sha=admitted[role]["sha256"], expected_mode=0o644)
                == admitted[role], "Python payload changed")
    require(ordinary(prefix / "manifest.json", 16 * 1024 * 1024, expected_sha=expected_manifest)
            == manifest_card, "manifest changed")
    require(process_identity() == report["process"], "consumer process identity changed")
    report.update(observations=observations, consumer_control_listener_retired=True,
                  final_owned_tcp_listeners=[], method_completed=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    parser.add_argument("--manifest-sha256", required=True)
    args = parser.parse_args()
    require(re.fullmatch(r"[0-9a-f]{64}", args.manifest_sha256) is not None, "exact manifest SHA256 required")
    report = dict(kind="installed_python_lifecycle_consumer", method_completed=False,
                  process=process_identity(), product_qualified=False,
                  scope="Actual installed imports, close/refusals and sampled owned TCP listeners only. External supervisor owns process exit/watchdog/reap; no thread-exit or finite shutdown guarantee.")
    try:
        consume(args.prefix, args.manifest_sha256, report)
    except BaseException as error:
        report["error"] = type(error).__name__ + ": " + str(error)
        raise
    finally:
        encoded = json.dumps(report, sort_keys=True)
        require(len(encoded.encode()) <= 64 * 1024, "consumer report exceeds64KiB; no truncation")
        print(encoded, flush=True)


if __name__ == "__main__":
    main()
