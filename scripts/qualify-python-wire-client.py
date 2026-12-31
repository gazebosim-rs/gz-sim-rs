#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Qualify the one external Python/M8 example using an already-qualified server.

Import is stdlib-only and side-effect-free. No build or server ownership escapes
this finite qualifier; the caller must observe this process's actual OS exit.
Default mode requires the maintained source-bound rapier-runtime evidence.
Baseline mode requires explicit --accepted1-prefix/--accepted1-locator/SHA and
qualifies only new-client use of those immutable 1.0 bytes. New LLVM counters
always stay under this output, never in the closed server prerequisite proof.
The full venv/work archive and ordinary decoder/original/Source snapshots survive
normal export retirement. No portable-venv, clean-OS or standalone host-resource
admission claim is made; the enclosing local/hosted controller owns that policy.
"""
import argparse
import gzip
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import stat
import subprocess
import sys
import tarfile
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = Path("examples/python-wire-client")
MIB, GIB = 1024**2, 1024**3
PROTECTED = {7449, 8080, 8081, 8082, 9013, 9014, 17449, 19014}
BASELINE = "13d674dde599afb8f93580b9e2168053c55e05bb"
BASELINE_TREE = "a0ce955a13950485e571973c047623335d5a0fe6"


def need(condition, message):
    if not condition:
        raise ValueError(message)


def load_script(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def file_card(path, cap=512*MIB):
    path = Path(path)
    before = path.lstat()
    need(path.is_absolute() and path.resolve() == path and stat.S_ISREG(before.st_mode)
         and before.st_size <= cap, "ordinary bounded canonical input required: " + str(path))
    digest, count = hashlib.sha256(), 0
    identity = lambda s: (s.st_dev, s.st_ino, s.st_mode, s.st_size, s.st_mtime_ns, s.st_ctime_ns)
    with path.open("rb") as stream:
        need(identity(os.fstat(stream.fileno())) == identity(before), "input open identity differs")
        while chunk := stream.read(min(MIB, cap-count+1)):
            count += len(chunk)
            need(count <= cap, "actual input byte bound exceeded")
            digest.update(chunk)
        need(identity(os.fstat(stream.fileno())) == identity(before), "open input changed")
    need(identity(path.lstat()) == identity(before) and count == before.st_size, "input changed")
    return dict(path=str(path), sha256=digest.hexdigest(), bytes=count, mode=stat.S_IMODE(before.st_mode))


def checked_json(path, expected=None, cap=4*MIB):
    card = file_card(path, cap)
    if expected is not None:
        need(card["sha256"] == expected, "input SHA differs: " + str(path))
    with Path(path).open("rb") as stream:
        data = stream.read(cap+1)
    need(len(data) <= cap, "actual JSON byte cap exceeded")
    need(hashlib.sha256(data).hexdigest() == card["sha256"], "JSON changed after binding")
    return json.loads(data), card


def write_json(path, data):
    with path.open("x", encoding="utf-8") as output:
        json.dump(data, output, indent=2, allow_nan=False)
        output.write("\n")


def unittest_result(text, expected):
    """Verbose cases may contain docstrings, argparse diagnostics and JSON."""
    summaries = re.findall(r"^Ran (\d+) tests? in [0-9.]+s$", text, re.M)
    need(summaries == [str(expected)] and re.search(r"^OK$", text, re.M), "unittest aggregate is not complete/OK")
    need(not re.search(r"^FAILED\b|^OK \(|^ERROR:|^FAIL:", text, re.M), "failed/skipped unittest aggregate")
    starts = list(re.finditer(r"^(test_[A-Za-z0-9_]+) \(([^\n)]+)\)", text, re.M))
    need(len(starts) == expected, "unittest verbose case roster differs")
    names = []
    for index, match in enumerate(starts):
        block = text[match.start():starts[index+1].start() if index+1 < len(starts) else text.index("\nRan ")]
        need(re.search(r"(?:\.\.\.\s*|\n)ok\s*$", block.split("\n---", 1)[0].rstrip()), "unittest case did not finish ok: " + match[1])
        names.append(match[2])
    need(len(set(names)) == expected, "duplicate unittest case")
    return dict(count=expected, cases=names, skipped=0, failures=0, errors=0)


def proc_core(pid):
    base = Path("/proc") / str(pid)
    fields = (base / "stat").read_text().rsplit(") ", 1)[1].split()
    uid = next(line.split()[1:] for line in (base / "status").read_text().splitlines() if line.startswith("Uid:"))
    need([int(x) for x in uid] == [os.getuid()]*4, "child UID differs")
    return dict(pid=pid, starttime=int(fields[19]), uid=int(uid[0]), pgid=int(fields[2]), sid=int(fields[3]), state=fields[0])


def proc_identity(pid):
    value = proc_core(pid)
    base = Path("/proc") / str(pid)
    value.update(exe=os.readlink(base / "exe"),
                 cmdline=[s.decode() for s in (base / "cmdline").read_bytes().split(b"\0") if s],
                 environment=dict(s.decode().split("=", 1) for s in (base / "environ").read_bytes().split(b"\0") if s))
    return value


def retain_child_identity(row, value, expected, pid):
    """Keep bounded mismatch diagnostics without retaining unexpected values."""
    need(value["pgid"] == value["sid"] == pid, "owned child session differs")
    actual = value["environment"]
    if actual != expected:
        differing = sorted(key for key in actual.keys() | expected.keys()
                           if key not in actual or key not in expected or actual[key] != expected[key])
        entries = []
        for key in differing[:64]:
            entry = ({"key": key} if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]{0,127}", key)
                     else {"key_sha256": hashlib.sha256(key.encode()).hexdigest()})
            for name, environment in (("expected", expected), ("actual", actual)):
                entry[name + "_sha256"] = (hashlib.sha256(environment[key].encode()).hexdigest()
                                            if key in environment else None)
            entries.append(entry)
        row["environment_mismatch"] = dict(expected_keys=len(expected), actual_keys=len(actual),
            differing_keys=len(differing), truncated=len(differing) > 64, entries=entries)
        # Do not retain executable paths, argv or the untrusted environment here.
        row["observed_process_core"] = {key: value[key] for key in
            ("pid", "starttime", "uid", "pgid", "sid") if type(value.get(key)) is int}
        need(False, "actual child environment differs")
    row["process"] = value


def executable_binding(pid, expected):
    original = Path(expected["path"]).stat()
    with (Path("/proc") / str(pid) / "exe").open("rb") as stream:
        actual = os.fstat(stream.fileno())
        need((actual.st_dev, actual.st_ino) == (original.st_dev, original.st_ino), "actual executable inode differs")
        sha = hashlib.file_digest(stream, "sha256").hexdigest()
    need(sha == expected["sha256"], "actual executable bytes differ")
    return dict(sha256=sha, bytes=actual.st_size, device=actual.st_dev, inode=actual.st_ino)


def same_identity(value):
    try:
        current = proc_core(value["pid"])
    except FileNotFoundError:
        return False
    return all(current[key] == value[key] for key in ("pid", "starttime", "uid", "pgid", "sid"))


def listeners(ports):
    rows = []
    for family in ("tcp", "tcp6"):
        for line in (Path("/proc/net") / family).read_text().splitlines()[1:]:
            fields = line.split()
            address, port = fields[1].split(":")
            if fields[3] == "0A" and int(port, 16) in ports:
                rows.append(dict(family=family, address=address, port=int(port, 16), inode=fields[9]))
    return sorted(rows, key=lambda r: (r["port"], r["family"], r["address"], r["inode"]))


def owns_listener(pid, rows):
    sockets = set()
    for path in (Path("/proc") / str(pid) / "fd").iterdir():
        try:
            target = os.readlink(path)
        except FileNotFoundError:
            continue
        if target.startswith("socket:["):
            sockets.add(target[8:-1])
    return bool(rows) and all(row["address"] == "0100007F" and row["inode"] in sockets for row in rows)


def record_signal(result, output, stopped, number):
    if result.get("signal") is None:
        result["signal"] = number
    result.setdefault("observed_signals", []).append(number)
    result["state"] = "FAILED"
    stopped.set()
    try:
        with (output / "stopped.json").open("x") as marker:
            json.dump(dict(signal=number, clear=False), marker)
    except FileExistsError:
        pass
    except BaseException as error:
        result.setdefault("errors", []).append("stop marker: " + repr(error))


def handle_signal(result, output, stopped, phase, number, interruption):
    record_signal(result, output, stopped, number)
    if phase["finalizing"]:
        raise SystemExit(1)
    if not phase["launching"] and not phase["cleaning"]:
        raise interruption(number)


def retire_server(server, owner):
    """Reap an exited direct child without requiring its former /proc/exe."""
    process, errors = server["process"], []
    if process is None:
        return None, errors
    if process.returncode is None:
        try:
            exited = os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
            if exited is not None:
                process.wait(timeout=5)
            elif server["pidfd"] is not None and server["identity"] is not None and same_identity(server["identity"]):
                signal.pidfd_send_signal(server["pidfd"], signal.SIGINT, None, 0)
                process.wait(timeout=15)
            else:
                # Successful waitid above confirms the still-pinned direct child.
                owner._retire(process, 1)
        except BaseException as error:
            errors.append("server cleanup: " + repr(error))
            if process.returncode is None:
                try:
                    # Never signal a PID if another reaper already released it.
                    exited = os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
                    if exited is not None:
                        process.wait(timeout=5)
                    else:
                        owner._retire(process, 1)
                except BaseException as cleanup_error:
                    errors.append("server retirement: " + repr(cleanup_error))
    return dict(actual_exit_code=process.returncode if process.returncode is not None else "UNKNOWN",
                reaped=process.returncode is not None, pid_absent=not Path("/proc", str(process.pid)).exists()), errors


def select_server(root, directory, *, prefix=None, locator=None, locator_sha=None):
    """No compiler/workload: only the maintained retained-proof validator."""
    if prefix is None:
        qualifier = load_script("r9_rapier_prerequisite", root / "scripts/qualify-rapier-runtime.py")
        proof = qualifier.validate_evidence(root, directory)
        selected = [row for row in proof["objects_bound_after_execution"]
                    if row["cargo_artifact"]["target"]["name"] == "gz-sim-rs"
                    and row["cargo_artifact"]["profile"]["test"] is False]
        need(len(selected) == 1, "no unique retained non-test gz-sim-rs")
        binary = directory / selected[0]["retained_path"]
        card = file_card(binary)
        need(card["sha256"] == selected[0]["sha256"], "retained server SHA differs")
        return dict(mode="qualified-source", binary=card, fixture=file_card(root / "examples/m8_diff_drive.sdf"),
                    proof=file_card(directory / "result.json")), qualifier
    need(locator is not None and re.fullmatch(r"[0-9a-f]{64}", locator_sha or ""), "explicit baseline locator SHA required")
    location, location_card = checked_json(locator, locator_sha)
    identity = location["retained_runtime_identity"]
    need((identity["runtime_commit"], identity["runtime_tree"]) == (BASELINE, BASELINE_TREE), "baseline identity differs")
    package = location["package"]
    need(str(prefix) == package["preferred_existing_prefix"], "prefix differs from exact retained locator")
    acceptance_card = location["acceptance"]["candidate_receipt"]
    accepted, accepted_card = checked_json(Path(acceptance_card["path"]), acceptance_card["sha256"])
    need(accepted["state"] == "R1_GAZEBO_RUST_1_0_ACCEPTED" and accepted["runtime_commit"] == BASELINE
         and accepted["runtime_tree"] == BASELINE_TREE and accepted["all_six_anonymous_downloads_byte_exact"] is True,
         "actual baseline acceptance is not bound")
    pins = {}
    for name, key in (("SHA256SUMS", "SHA256SUMS"), ("BUILD-INFO", "BUILD_INFO")):
        expected = package[key]["current_small_file_card"]
        pins[name] = file_card(prefix / name)
        need(all(pins[name][k] == expected[k] for k in ("sha256", "bytes", "mode")), "baseline package metadata differs")
    need((prefix / "BUILD-INFO").read_text().splitlines()[0] == BASELINE, "baseline BUILD-INFO commit differs")
    manifest = {}
    for line in (prefix / "SHA256SUMS").read_text().splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  \./([^\n]+)", line)
        need(match is not None and match[2] not in manifest, "invalid/duplicate baseline manifest entry")
        manifest[match[2]] = match[1]
    binary, fixture = file_card(prefix / "bin/gz-sim-rs"), file_card(prefix / "share/gz-sim/m8_diff_drive.sdf")
    tool = package["selected_tools"]["bin/gz-sim-rs"]
    need(binary["sha256"] == manifest["bin/gz-sim-rs"] == tool["recorded_sha256"]
         and binary["bytes"] == tool["bytes_observed"] and binary["mode"] == tool["mode_observed"]
         and binary["mode"] & 0o111, "baseline ELF differs")
    expected = package["M8_fixture"]["installed_card"]
    need(fixture["sha256"] == manifest["share/gz-sim/m8_diff_drive.sdf"] == expected["sha256"], "baseline M8 differs")
    return dict(mode="accepted-1.0", binary=binary, fixture=fixture, locator=location_card,
                acceptance=accepted_card, metadata=pins), None


def environment_inventory(roots, *, partial=False):
    files, directories, links = {}, {}, {}
    total = 0
    for label, root in roots.items():
        need(root.is_dir() and not root.is_symlink(), "ordinary environment root required")
        directories[label] = stat.S_IMODE(root.stat().st_mode)
        for current, dirs, names in os.walk(root, followlinks=False):
            for name in sorted(dirs + names):
                path = Path(current) / name
                relative = label + "/" + path.relative_to(root).as_posix()
                mode = path.lstat().st_mode
                if stat.S_ISLNK(mode):
                    need(partial or path.resolve().is_relative_to(root), "environment symlink leaves owned root")
                    links[relative] = dict(target=os.readlink(path), mode=stat.S_IMODE(mode))
                elif stat.S_ISDIR(mode):
                    directories[relative] = stat.S_IMODE(mode)
                else:
                    card = file_card(path, 128*MIB)
                    files[relative] = {k: card[k] for k in ("sha256", "bytes", "mode")}
                    total += card["bytes"]
                need(len(files)+len(directories)+len(links) <= 20000 and total <= GIB, "environment inventory bound")
    return dict(schema_version=1, files=files, directories=directories, symlinks=links)


def archive_environment(output, roots, *, partial=False):
    inventory = environment_inventory(roots, partial=partial)
    name = "partial-runtime" if partial else "runtime"
    manifest_path = output / (name + "-archive-manifest.json")
    write_json(manifest_path, inventory)
    archive = output / (name + "-environment.tar.gz")
    with archive.open("xb") as raw, gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as zipped, tarfile.open(fileobj=zipped, mode="w|") as tar:
        for name in sorted(set(inventory["files"]) | set(inventory["directories"]) | set(inventory["symlinks"])):
            label, _, relative = name.partition("/")
            path = roots[label] / relative
            info = tar.gettarinfo(str(path), arcname=name)
            if name in inventory["files"]:
                # Preserve ordinary file bytes even if the source has hard links.
                info.type, info.linkname, info.size = tarfile.REGTYPE, "", inventory["files"][name]["bytes"]
                with path.open("rb") as source:
                    tar.addfile(info, source)
            else:
                tar.addfile(info)
    need(environment_inventory(roots, partial=partial) == inventory, "runtime inputs changed during archival")
    return file_card(archive, GIB), file_card(manifest_path)


def preserve_environment(output, prefix, work, preparation, aliases):
    """Full standard venv archive plus ordinary protobuf-only DATA import copy."""
    environment = output / "environment"
    environment.mkdir()
    need(not environment_inventory({"generated": prefix / "generated"})["symlinks"], "generated tree has links")
    shutil.copytree(prefix / "generated", environment / "generated")
    sites = list((prefix / "venv/lib").glob("python3.12/site-packages"))
    need(len(sites) == 1, "selected Python3.12 site-packages missing")
    site = sites[0]
    for name in ("google/protobuf", "google/_upb", "protobuf-6.33.5.dist-info"):
        source = site / name
        need(source.is_dir() and not source.is_symlink(), "ordinary selected protobuf runtime missing")
        need(not environment_inventory({"runtime": source})["symlinks"], "protobuf snapshot source has links")
        shutil.copytree(source, environment / "site-packages" / name)
    for path in sorted(environment.rglob("*")):
        if path.is_file():
            relative = path.relative_to(environment)
            old = prefix / relative if relative.parts[0] == "generated" else site / Path(*relative.parts[1:])
            aliases[str(old)] = path.relative_to(output).as_posix()
    for name in ("provenance.json", "protoc"):
        destination = output / ("preparation-provenance.json" if name == "provenance.json" else "input-originals/protoc")
        destination.parent.mkdir(exist_ok=True)
        shutil.copy2(work / name, destination)
        aliases[str(work / name)] = destination.relative_to(output).as_posix()
    aliases[str(prefix / "provenance.json")] = "preparation-provenance.json"
    for source_name, target_name in (("originals", "input-originals"), ("channels", "preparation-channels")):
        for path in sorted((work / source_name).iterdir()):
            need(path.is_file() and not path.is_symlink(), "ordinary original/channel required")
            destination = output / target_name / path.name
            destination.parent.mkdir(exist_ok=True)
            shutil.copy2(path, destination)
            aliases[str(path)] = destination.relative_to(output).as_posix()
    for relative, expected in preparation["copied_runtime_inputs"].items():
        path = prefix / relative
        need(file_card(path) == expected, "prepared runtime input changed")
        destination = output / "runtime-inputs" / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, destination)
        aliases[str(path)] = destination.relative_to(output).as_posix()
    for index, path in enumerate(sorted(p for p in prefix.rglob("*") if p.is_file() and not p.is_symlink())):
        with path.open("rb") as stream:
            is_elf = stream.read(4) == b"\x7fELF"
        if is_elf:
            destination = environment / "native" / (str(index) + "-" + path.name)
            destination.parent.mkdir(exist_ok=True)
            shutil.copy2(path, destination)
            aliases[str(path)] = destination.relative_to(output).as_posix()
    view = environment_inventory({"environment": environment})
    need(not view["symlinks"], "ordinary decoder snapshot must have no symlinks")
    manifest = dict(schema_version=1, original_prefix=str(prefix),
                    files={k.removeprefix("environment/"): v for k, v in view["files"].items()},
                    directories={k.removeprefix("environment").lstrip("/"): v for k, v in view["directories"].items()})
    write_json(output / "environment-manifest.json", manifest)
    archive, archive_manifest = archive_environment(output, {"prefix": prefix, "prepare-work": work})
    need(environment_inventory({"environment": environment}) == view, "decoder snapshot changed")
    return dict(preparation=file_card(output / "preparation-provenance.json"),
                environment_manifest=file_card(output / "environment-manifest.json"),
                environment_archive=archive, runtime_archive_manifest=archive_manifest)


def retained_artifacts(directory):
    excluded = {"prefix", "prepare-work", "cwd", "tmp", "cache"}
    files = {}
    for current, dirs, names in os.walk(directory, followlinks=False):
        if Path(current) == directory:
            dirs[:] = [name for name in dirs if name not in excluded]
        for name in dirs:
            need(not (Path(current) / name).is_symlink(), "retained directory has a symlink")
        for name in names:
            path = Path(current) / name
            relative = path.relative_to(directory).as_posix()
            if relative != "retention.json":
                files[relative] = file_card(path, GIB)["sha256"]
    return files


def validate_evidence(root, directory):
    """Pure retained-proof validation; no upstream/runtime/product import."""
    reader = load_script("r9_retained_reader", root / "scripts/python_wire_client_evidence.py")
    return reader.validate_evidence(root, directory)


def qualify(args):
    need(sys.version_info[:2] == (3, 12) and sys.platform == "linux", "Python3.12/Linux required")
    output = args.output
    need(output.is_absolute() and output.parent.resolve() == output.parent and not os.path.lexists(output), "fresh canonical output required")
    selection, validator = select_server(ROOT, ROOT / "artifacts/coverage/rapier-runtime",
        prefix=args.accepted1_prefix, locator=args.accepted1_locator, locator_sha=args.accepted1_locator_sha256)
    output.mkdir(mode=0o700)
    for name in ("channels", "cwd", "tmp", "cache", "server-profiles", "live", "source-snapshot"):
        (output / name).mkdir(mode=0o700)
    prefix, work = output / "prefix", output / "prepare-work"
    owner = load_script("r9_process_owner", ROOT / "scripts/profile_process.py")
    # Leave the separately owned server and partial archive their cleanup time.
    # An enclosing verifier may shorten this budget; never renew the outer deadline.
    deadline = owner.start_budget(os.environ.copy()) - 60
    result = dict(schema_version=1, state="FAILED", source_root=str(ROOT), original_output_root=str(output), prefix=str(prefix), work=str(work),
                  server_mode=selection["mode"], server_selection=selection, source_inputs={}, source_snapshot={},
                  stages=[], native_closure=[], errors=[], signal=None, process_exit_status="external_owner_must_observe")
    result["resource_scope"] = "Component minimum only; caller's local/hosted admission and all outer resource floors remain separate"
    stopped, finished = threading.Event(), threading.Event()
    faults, minimum, minimum_lock = [], {}, threading.Lock()
    protected = listeners(PROTECTED)
    result["protected_listeners_before"] = protected
    server = dict(process=None, pidfd=None, identity=None, streams={}, sizes={"stdout": 0, "stderr": 0})
    drain_lock = threading.Lock()
    handles = []
    active = []
    phase = dict(launching=False, cleaning=False, finalizing=False)

    def interrupted(number, _frame):
        handle_signal(result, output, stopped, phase, number, owner.CommandInterrupted)

    previous = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    for number in previous:
        signal.signal(number, interrupted)

    def guard():
        need(not stopped.is_set() and time.monotonic() < deadline, "qualification stopped/deadline")
        disk = os.statvfs(output)
        current = dict(SSD=disk.f_bavail*disk.f_frsize,
                       MemAvailable=int(next(line.split()[1] for line in Path("/proc/meminfo").read_text().splitlines() if line.startswith("MemAvailable:")))*1024)
        with minimum_lock:
            for key, value in current.items():
                minimum[key] = min(minimum.get(key, value), value)
        need(current["SSD"] >= 8*GIB and current["MemAvailable"] >= 2*GIB, "resource floor: " + str(current))
        need(listeners(PROTECTED) == protected, "protected listener identity changed")
        total, count = 0, 0
        for current_dir, dirs, names in os.walk(output, followlinks=False):
            for name in dirs+names:
                count += 1
                try:
                    total += (Path(current_dir)/name).lstat().st_blocks*512
                except FileNotFoundError:
                    pass
        need(count <= 50000 and total <= 2*GIB, "qualification output bound")
        for handle in handles:
            need(os.fstat(handle.fileno()).st_size <= MIB, "server partial channel overflow")

    def drain_server():
        with drain_lock:
            for index, name in enumerate(("stdout", "stderr")):
                stream = server["streams"].get(name)
                if stream is None:
                    continue
                while True:
                    try:
                        chunk = os.read(stream.fileno(), 65536)
                    except BlockingIOError:
                        break
                    if not chunk:
                        break
                    available = MIB-server["sizes"][name]
                    handles[index].write(chunk[:available])
                    handles[index].flush()
                    server["sizes"][name] += min(len(chunk), available)
                    need(len(chunk) <= available, "server partial channel overflow: " + name)

    def watch():
        next_guard = 0.0
        while not finished.wait(0.05):
            try:
                drain_server()
                if time.monotonic() >= next_guard:
                    guard()
                    next_guard = time.monotonic() + 1
            except Exception as error:
                if stopped.is_set():
                    return
                faults.append(str(error))
                os.kill(os.getpid(), signal.SIGTERM)
                return

    watcher = threading.Thread(target=watch, daemon=True)
    base_env = dict(PATH="/usr/bin:/bin",
                    LANG="C.UTF-8", LC_ALL="C.UTF-8", PYTHONNOUSERSITE="1", PYTHONDONTWRITEBYTECODE="1",
                    TMPDIR=str(output / "tmp"), XDG_CACHE_HOME=str(output / "cache"), PIP_CONFIG_FILE="/dev/null")
    base_env[owner.DEADLINE_ENV] = str(deadline)

    def retain(path):
        item = file_card(path)
        target = output / "source-snapshot" / str(len(result["source_inputs"])) / path.name
        target.parent.mkdir()
        shutil.copy2(path, target)
        need(file_card(target)["sha256"] == item["sha256"], "retained Source copy differs")
        result["source_inputs"][str(path)] = item
        result["source_snapshot"][str(path)] = target.relative_to(output).as_posix()

    def run(label, command, env, timeout, destination=None, observe=True):
        guard()
        row = dict(label=label, command=[str(v) for v in command], cwd=str(output / "cwd"), environment=env,
                   actual_exit_code="UNKNOWN", invocation_returned=False, reaped=False)
        (result["stages"] if destination is None else destination).append(row)
        child = []

        def started(process):
            child.append(process)
            active.append(process)
            value = proc_identity(process.pid)
            retain_child_identity(row, value, env, process.pid)

        try:
            done = owner.run(row["command"], cwd=output / "cwd", env=env, directory=output / "channels",
                             label=label, timeout=timeout, output_limit=8*MIB, termination_grace=1,
                             on_start=started if observe else None)
            row.update(actual_exit_code=done.returncode, invocation_returned=True, reaped=True)
            if "process" in row:
                row["process"]["same_identity_present_after_wait"] = same_identity(row["process"])
                need(row["process"]["same_identity_present_after_wait"] is False, "reaped child identity remains")
            need(type(done.returncode) is int and done.returncode == 0, label + " failed")
        except BaseException as error:
            row["owner_error"] = repr(error)
            if child and child[0].returncode is not None:
                row.update(actual_exit_code=child[0].returncode, reaped=True)
            raise
        finally:
            for channel in ("stdout", "stderr"):
                path = output / "channels" / (label + "." + channel)
                try:
                    row[channel] = file_card(path, 8*MIB)
                except Exception as error:
                    row[channel] = dict(path=str(path), capture_error=repr(error))
        need(not any("capture_error" in row[channel] for channel in ("stdout", "stderr")), "partial channel capture failed")
        return done, row

    try:
        guard()
        watcher.start()
        sources = [Path(__file__).resolve(), ROOT / "scripts/profile_process.py", ROOT / "scripts/prepare-python-wire-client.py",
                   ROOT / "scripts/python_wire_client_evidence.py", ROOT / "crates/gz-sim-proto/schema-source.json",
                   ROOT / "crates/gz-sim-proto/schemas/manifest.json", ROOT / "examples/m8_diff_drive.sdf",
                   ROOT / "LICENSE", ROOT / "NOTICE", ROOT / "scripts/verify.py",
                   ROOT / "tests/test_python_wire_client_qualification.py", ROOT / "tests/test_python_wire_client_evidence.py",
                   ROOT / "tests/test_python_wire_client_prepare.py", ROOT / "tests/test_profile_process.py", ROOT / "tests/test_staged_evidence.py", ROOT / "tests/test_selected_native_gate.py", ROOT / "tests/test_staged_environment.py",
                   ROOT / "docs/R9_PYTHON_WIRE_CLIENT.md", ROOT / ".github/workflows/ci.yml"]
        sources += sorted((ROOT / EXAMPLE).rglob("*.py"))
        sources += [ROOT / EXAMPLE / name for name in ("inputs.json", "requirements.txt", "USAGE.md", "BUILD.md")]
        for name in ("boolean", "clock", "header", "pose", "pose_v", "quaternion", "time", "twist", "vector3d", "world_control", "world_reset"):
            sources.append(ROOT / "crates/gz-sim-proto/schemas/gz/msgs" / (name + ".proto"))
        for item in selection.values():
            if isinstance(item, dict) and "path" in item:
                sources.append(Path(item["path"]))
        if "metadata" in selection:
            sources += [Path(c["path"]) for c in selection["metadata"].values()]
        for path in dict.fromkeys(sources):
            retain(path)
        command = [sys.executable, "-s", "-B", ROOT / "scripts/prepare-python-wire-client.py", "--prefix", prefix, "--work", work]
        if args.offline_inputs is not None:
            command += ["--offline-inputs", args.offline_inputs]
        run("prepare", command, base_env, 960)
        preparation, preparation_card = checked_json(work / "provenance.json")
        need(preparation["state"] == "PREPARED_NOT_QUALIFIED" and preparation["qualified"] is False, "preparation did not complete")
        result["preparation"] = preparation_card
        environment = dict(base_env, PYTHONPATH=str(prefix))
        python = prefix / "venv/bin/python"
        unit_command = [python, "-s", "-B", "-m", "unittest", "discover", "-s", ROOT / EXAMPLE / "tests", "-p", "test_client.py", "-v"]
        unit, row = run("unit", unit_command, environment, 120)
        row["unittest"] = unittest_result(unit.stderr, 23)
        for index, path in enumerate(sorted(p for p in prefix.rglob("*") if p.is_file() and not p.is_symlink())):
            with path.open("rb") as stream:
                is_elf = stream.read(4) == b"\x7fELF"
            if is_elf:
                done, closure = run("ldd-" + str(index), ["/usr/bin/ldd", path], base_env, 20,
                                    destination=result["native_closure"], observe=False)
                need("not found" not in done.stdout and not done.stderr, "runtime ELF dependency closure failed")
                closure["binary"] = file_card(path)
        need(result["native_closure"], "no actual Python/native dependency closure")
        reservation = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
            need(port not in PROTECTED and port >= 1024 and listeners({port}) == [], "private port unavailable")
        finally:
            reservation.close()  # Not a listening readiness oracle; release before spawn.
        partition = "r9_" + uuid.uuid4().hex
        endpoint = "tcp/127.0.0.1:" + str(port)
        result.update(endpoint=endpoint, partition=partition)
        config = output / "zenoh.json"
        write_json(config, dict(listen=dict(endpoints=[endpoint]), scouting=dict(multicast=dict(enabled=False), gossip=dict(enabled=False))))
        server_env = dict(base_env, GZ_PARTITION=partition, ZENOH_CONFIG=str(config),
                          LLVM_PROFILE_FILE=str(output / "server-profiles/server-%p-%m.profraw"))
        server_command = [selection["binary"]["path"], selection["fixture"]["path"], "--physics-engine", "rapier", "--server"]
        result["server"] = dict(command=server_command, environment=server_env, port=port,
                                actual_exit_code="UNKNOWN", reaped=False)
        for channel in ("stdout", "stderr"):
            handles.append((output / ("server." + channel)).open("xb"))
        phase["launching"] = True
        server["process"] = subprocess.Popen(server_command, cwd=output / "cwd", env=server_env,
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
        phase["launching"] = False
        process = server["process"]
        with drain_lock:
            for name in ("stdout", "stderr"):
                stream = getattr(process, name)
                os.set_blocking(stream.fileno(), False)
                server["streams"][name] = stream
        server["pidfd"] = os.pidfd_open(process.pid)
        server["identity"] = proc_identity(process.pid)
        need(server["identity"]["pgid"] == server["identity"]["sid"] == process.pid
             and server["identity"]["cmdline"] == server_command
             and server["identity"]["exe"] == selection["binary"]["path"]
             and server["identity"]["environment"] == server_env, "owned server identity differs")
        result["server"]["executable"] = executable_binding(process.pid, selection["binary"])
        ready_deadline = time.monotonic() + 15
        while True:
            guard()
            need(time.monotonic() < ready_deadline, "owned server listener missing")
            need(os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is None, "server exited before readiness")
            owned = listeners({port})
            if owns_listener(process.pid, owned):
                break
            time.sleep(0.01)
        result["server"].update(process=server["identity"], listeners_before=owned)
        course_dir = output / "course"
        course_command = [python, "-s", "-B", prefix / "client.py", "--endpoint", endpoint,
                          "--partition", partition, "--output", course_dir, "--timeout", "60"]
        _, course = run("course", course_command, environment, 120)
        receipt = dict(schema_version=1, role="R9_ACTUAL_STANDALONE_CLI_COURSE", actual_exit_code=course["actual_exit_code"],
                       reaped=course["reaped"], source_client=file_card(ROOT / EXAMPLE / "client.py"),
                       installed_client=file_card(prefix / "client.py"), evidence_root=str(course_dir),
                       result=file_card(course_dir / "result.json"), events=file_card(course_dir / "events.jsonl", 64*MIB),
                       stdout=course["stdout"], stderr=course["stderr"], process=course["process"])
        write_json(output / "course-receipt.json", receipt)
        result["course_receipt"] = file_card(output / "course-receipt.json")
        result["live_root"] = str(output / "live")
        live_env = dict(environment, R9_ENDPOINT=endpoint, R9_PARTITION=partition,
                        R9_EVIDENCE_ROOT=str(output / "live"), R9_COURSE_EVIDENCE=str(course_dir),
                        R9_COURSE_RECEIPT=str(output / "course-receipt.json"))
        live_command = [python, "-s", "-B", "-m", "unittest", "discover", "-s", ROOT / EXAMPLE / "tests", "-p", "test_live.py", "-v"]
        live, row = run("live", live_command, live_env, 300)
        row["unittest"] = unittest_result(live.stderr, 5)
        guard()
        need(same_identity(server["identity"]) and owns_listener(process.pid, listeners({port})), "server ownership drifted")
        signal.pidfd_send_signal(server["pidfd"], signal.SIGINT, None, 0)
        code = process.wait(timeout=15)
        result["server"].update(actual_exit_code=code, reaped=True, pid_absent=not Path("/proc", str(process.pid)).exists(), listeners_after=listeners({port}))
        need(code == 0 and result["server"]["pid_absent"] and not result["server"]["listeners_after"], "server did not retire cleanly")
        drain_server()
        for handle in handles:
            handle.flush()
        result["server"].update(stdout=file_card(output / "server.stdout", MIB), stderr=file_card(output / "server.stderr", MIB),
                                new_profiles={p.name: file_card(p) for p in sorted((output / "server-profiles").iterdir())})
        if validator is not None:
            validator.validate_evidence(ROOT, ROOT / "artifacts/coverage/rapier-runtime")
        result.update(preserve_environment(output, prefix, work, preparation, result["source_snapshot"]))
        for path, expected in result["source_inputs"].items():
            need(file_card(Path(path)) == expected, "closing Source/proof input changed")
        result["protected_listeners_after"] = listeners(PROTECTED)
        need(result["protected_listeners_after"] == protected, "protected listeners changed")
        result["state"] = "R9_WORKLOADS_AND_OWNED_LIFECYCLE_COMPLETE_READER_PENDING"
        write_json(output / "qualification-inputs.json", result)
        snapshot = file_card(output / "qualification-inputs.json")
        result["qualification_inputs"] = snapshot
        reader_command = [python, "-s", "-B", ROOT / "scripts/python_wire_client_evidence.py", "--qualification-inputs",
                          output / "qualification-inputs.json", "--qualification-inputs-sha256", snapshot["sha256"], "--output", output / "data-review.json"]
        _, reader = run("reader", reader_command, environment, 120, destination=result.setdefault("reader_attempts", []))
        review, review_card = checked_json(output / "data-review.json", cap=16*MIB)
        need(review["state"] == "R9_PURE_WIRE_DATA_CLEAR" and review["errors"] == [] and review["signal"] is None
             and review["application_or_network_replayed"] is False and review["product_client_imported"] is False
             and review["qualification_inputs_sha256"] == snapshot["sha256"], "pure reader did not clear exact inputs")
        for path, expected in review["input_cards"].items():
            actual = file_card(Path(path), GIB)
            need({k: actual[k] for k in ("sha256", "bytes", "mode")} == expected, "reader input changed after review")
        result.update(qualification_inputs=snapshot, reader=reader, data_review=review_card, state="R9_PYTHON_WIRE_CLIENT_QUALIFICATION_CLEAR")
        for path, expected in result["source_inputs"].items():
            need(file_card(Path(path)) == expected, "post-reader Source/proof input changed")
        guard()
    except BaseException as error:
        result["errors"].append(repr(error))
        if getattr(error, "signal", None) is not None and not stopped.is_set():
            record_signal(result, output, stopped, error.signal)
        result["state"] = "FAILED"
    finally:
        # All further controller/watchdog signals are retained but deferred until
        # the separate-session server and every pinned actor have been retired.
        phase["cleaning"] = True
        finished.set()
        if watcher.ident is not None:
            watcher.join(timeout=3)
            if watcher.is_alive():
                result["errors"].append("resource/channel observer did not retire")
        for child in active:
            if child.returncode is None:
                try:
                    owner._retire(child, 1)
                except BaseException as error:
                    result["errors"].append("finite child cleanup: " + repr(error))
        cleanup, cleanup_errors = retire_server(server, owner)
        result["errors"].extend(cleanup_errors)
        if cleanup is not None:
            result["server_cleanup"] = cleanup
        if server["pidfd"] is not None:
            os.close(server["pidfd"])
        try:
            drain_server()
        except Exception as error:
            result["errors"].append("server partial drain: " + repr(error))
        for stream in server["streams"].values():
            stream.close()
        for handle in handles:
            handle.close()
        if handles:
            for channel in ("stdout", "stderr"):
                try:
                    result.setdefault("server", {})[channel] = file_card(output / ("server." + channel), MIB)
                except Exception as error:
                    result.setdefault("server", {})[channel] = dict(path=str(output / ("server." + channel)), capture_error=repr(error))
                    result["errors"].append("server partial capture: " + repr(error))
        if "server" in result:
            result["server"]["listeners_after"] = listeners({result["server"]["port"]})
            result["server"].update(result.get("server_cleanup", {}))
        if "environment_archive" not in result:
            roots = {name: path for name, path in (("prefix", prefix), ("prepare-work", work))
                     if path.is_dir() and not path.is_symlink()}
            if roots:
                try:
                    archive, manifest = archive_environment(output, roots, partial=True)
                    result.update(partial_environment_archive=archive, partial_runtime_archive_manifest=manifest)
                except BaseException as error:
                    result["errors"].append("partial environment preservation: " + repr(error))
        result["source_inputs_unchanged"] = True
        for path, expected in result["source_inputs"].items():
            try:
                need(file_card(Path(path)) == expected, "Source/proof input changed: " + path)
            except Exception as error:
                result["source_inputs_unchanged"] = False
                result["errors"].append("final Source custody: " + repr(error))
        result["protected_listeners_after"] = listeners(PROTECTED)
        if result["protected_listeners_after"] != protected:
            result["errors"].append("protected listener identity changed at finalization")
        result["faults"] = faults
        result["minimum_resources"] = minimum
        if result["errors"] or faults or stopped.is_set() or os.path.lexists(output / "stopped.json"):
            result["state"] = "FAILED"
        phase["finalizing"] = True
        write_json(output / "result.json", result)
        write_json(output / "retention.json", dict(schema_version=1, state="passed" if result["state"] == "R9_PYTHON_WIRE_CLIENT_QUALIFICATION_CLEAR" else "failed",
                                                   artifacts_sha256=retained_artifacts(output)))
        for number, handler in previous.items():
            signal.signal(number, handler)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "artifacts/coverage/python-wire-client")
    parser.add_argument("--offline-inputs", type=Path)
    parser.add_argument("--accepted1-prefix", type=Path)
    parser.add_argument("--accepted1-locator", type=Path)
    parser.add_argument("--accepted1-locator-sha256")
    args = parser.parse_args(argv)
    if args.accepted1_prefix is None and any(v is not None for v in (args.accepted1_locator, args.accepted1_locator_sha256)):
        parser.error("baseline mode requires explicit prefix/locator/SHA together")
    try:
        result = qualify(args)
        print(json.dumps(dict(state=result["state"], errors=result["errors"], output=str(args.output))))
        return 0 if result["state"] == "R9_PYTHON_WIRE_CLIENT_QUALIFICATION_CLEAR" else 1
    except Exception as error:
        print(str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
