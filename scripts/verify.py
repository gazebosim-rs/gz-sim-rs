#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Verify the current tree or an isolated copy of the Git index."""

import argparse
import ast
import copy
from contextlib import contextmanager
import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import tarfile
import threading
import tomllib
import time

# Keep the source-bound proto proof independent of renderer test support.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import local_release_scope
import local_scene_courses
import proto_inputs
import profile_process

ROOT = Path(__file__).resolve().parents[1]
STAGED_CACHE_ROOT = STAGED_CACHE_OWNER = None
TEST_CODEGEN_UNITS = 16
# Historical compiler-namespace salt, not authentication of current Source.
# Cargo fingerprints actual profile changes; the current contract and every
# artifact's optimization/safety policy remain independently authenticated.
COVERAGE_CACHE_ABI_SHA256 = "e554e37867b039328742bba54f612ef77a52425ae86335b46f5d823346ce594e"
# Storage compatibility for the pre-suite scene manifest only. These are not
# current Source hashes: full manifests remain inputs to Cargo and evidence.
SCENE_MANIFEST_BASELINE_SHA256 = "71a8182a477d0ed567927b05cc45277752291d6d7cb0dc8eebb868c7a142cb34"
SCENE_MANIFEST_SEMANTICS_SHA256 = "164fa8cb6cee2959121c1c23e54e748848d76ff4726c918b8c173e057f95c885"
# Historical compiler-storage identities for the exact owned 1.3/1.4 version-only bumps.
# Actual manifests/lockfiles still enter Source evidence and Cargo fingerprinting.
WORKSPACE_CACHE_MANIFEST_SHA256 = "4b2aa5882e6b727a8709778cafb358096eac10fcbab354528c2ed900b7851ce8"
WORKSPACE_CACHE_LOCK_SHA256 = "935e88dfafa2e30e605606033ef074412e91ef431cab001c82bc96d4afded325"
# Exact accepted inputs, projected only for the listed owned release version bumps.
WORKSPACE_2_0_CACHE_MANIFEST_SHA256 = "4e456b6a19f482aa94d51132bafa72b0ab80df681503c6ec5e3ceb2ff778ccc9"
WORKSPACE_2_0_CACHE_LOCK_SHA256 = "9d75a2a52a57fd9664c40fbf2a5a8d5fca4a3fd0e0bc2d3107025c4bd920a4de"
# The walking patch updates only the 21 workspace package versions. Admit only
# these exact files to the compiler storage used by the accepted 2.1.0 inputs.
WALKING_PATCH_CACHE_INPUTS = {
    ("Cargo.toml", "4a6c6d396653114148e19d387cdceac9311ca2a8ce30d56abe7836cbc7780419"): WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
    ("Cargo.lock", "8d8795bb9f9181ed048e9749588cfce0018febceb346aaeaca2420081d5eb9fe"): "00cf79523ed4855de2501f1b28ea5450f18bea8bdae8caddabc3befea7979d68",
}
# The accepted 2.1 lock adds zip; never project it onto the older dependency graph.
WORKSPACE_2_1_CACHE_LOCK_SHA256 = "00cf79523ed4855de2501f1b28ea5450f18bea8bdae8caddabc3befea7979d68"
# Exact v2.3.0/v2.4.0/v2.5.0/v2.6.0 workspace-version inputs reuse only compiler storage. Other input
# bytes retain their own namespace; actual Source and Cargo fingerprints are unchanged.
WAREHOUSE_RELEASE_CACHE_INPUTS = {
    ("Cargo.toml", "5516f293c2b5e8ec0340f3889bd8f9f08b0fa174befb2886f7c2dd4b9d1ef215"): WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
    ("Cargo.lock", "53a17ece2b7ca041f026f8f1bc8accf8302df0f8ad5c1c5c451da62902b22931"): WORKSPACE_2_1_CACHE_LOCK_SHA256,
    ("Cargo.toml", "07769a93cbdfd85e26e6cb66c0301c330234538c50d6181bdb6e068cdc2f93a2"): WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
    ("Cargo.lock", "21b7b48a0dcad28d61e80e64ec73422ab7d32ba58a740f31534efc8ff4606ef0"): WORKSPACE_2_1_CACHE_LOCK_SHA256,
    ("Cargo.toml", "7b34a41ed088b3997580440f7b0c031c69a9642c51391552c6b26d10a5605a25"): WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
    ("Cargo.lock", "1ab74406e3708bc6c6d10c9ebf78819094bcd29bd2c3f3ac2592f7dfdbac13fa"): WORKSPACE_2_1_CACHE_LOCK_SHA256,
    ("Cargo.toml", "05e13e710555b0af740015ba1ae0c1ad9233ba4c0fbde931d73d92d43a493303"): WORKSPACE_2_0_CACHE_MANIFEST_SHA256,
    ("Cargo.lock", "03b9aa50aef3c75a5045854eaaf0edb736bc93039e836e26fa84e979d5291a1d"): WORKSPACE_2_1_CACHE_LOCK_SHA256,
}
WORKSPACE_CACHE_OWNED_NAMES = frozenset({
    "gz-assets", "gz-camera-output", "gz-physics", "gz-physics-gpu",
    "gz-physics-multifidelity", "gz-physics-rapier", "gz-physics-tpe",
    "gz-physics-xpbd", "gz-render-client", "gz-render-frame", "gz-render-protocol",
    "gz-render-scene", "gz-render-test-support", "gz-render-worker", "gz-renderer",
    "gz-sensors", "gz-sim-cli", "gz-sim-core", "gz-sim-proto", "gz-sim-scene",
    "gz-sim-server",
})
TEST_PACKAGE_OPT_LEVELS = {
    "gz-physics-rapier:2.6.0": 2,
    "gz-physics-multifidelity:2.6.0": 2,
    "gz-physics-xpbd:2.6.0": 2,
    "gz-rapier3d-f64:0.36.1": 2,
    "parry3d-f64:0.31.1": 2,
    "glamx:0.3.1": 2,
    "glam:0.33.12": 2,
    "libm:0.2.16": 2,
}
WIRE_HELPER_INPUTS = ("tests/support/wire_peer.rs",
                      "crates/gz-render-worker/tests/support/camera_wire.rs")
PYTHON_WIRE_INPUTS = (
    "scripts/prepare-python-wire-client.py", "scripts/qualify-python-wire-client.py",
    "scripts/python_wire_client_evidence.py", "docs/R9_PYTHON_WIRE_CLIENT.md",
    "examples/python-wire-client/client.py", "examples/python-wire-client/inputs.json",
    "examples/python-wire-client/requirements.txt", "examples/python-wire-client/BUILD.md",
    "examples/python-wire-client/USAGE.md", "examples/python-wire-client/tests/test_client.py",
    "examples/python-wire-client/tests/test_live.py", "tests/test_python_wire_client_prepare.py",
    "tests/test_python_wire_client_qualification.py", "tests/test_python_wire_client_evidence.py",
    "tests/test_profile_process.py", "tests/test_staged_evidence.py",
    "tests/test_selected_native_gate.py", "tests/test_staged_environment.py", ".github/workflows/ci.yml",
)


def python_wire_inputs(root):
    """Close the external example's Source without changing Rust ownership."""
    marker = root / "scripts/qualify-python-wire-client.py"
    if not marker.exists():
        return []  # Older retained fixtures predate this mandatory component.
    paths = [root / name for name in PYTHON_WIRE_INPUTS]
    if any(path.is_symlink() or not path.is_file()
           or not path.resolve().is_relative_to(root.resolve()) for path in paths):
        raise ValueError("missing or unsafe Python wire-client Source input")
    return paths


def run(command, **kwargs):
    return profile_process.call(command, cwd=ROOT, check=True, **kwargs)


def build_target(lane):
    if not re.fullmatch(r"[a-z][a-z0-9-]*", lane):
        raise ValueError("invalid verification build lane")
    cache = os.environ.get("GZ_VERIFY_BUILD_CACHE")
    target = Path(cache) / lane if cache else ROOT / "target" / lane
    if not target.is_absolute() or target.resolve() != target:
        raise ValueError("verification build lane is not canonical")
    if cache:
        # build_cache admits the base. Only a direct, fresh lane is created
        # here; never repair permissions or traverse/create missing ancestors.
        base = Path(cache)
        if not base.exists():
            raise ValueError("verification build cache has not been admitted")
        info = base.lstat()
        if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid()
                or info.st_mode & 0o022):
            raise ValueError("unsafe verification build lane")
        try:
            target.mkdir(mode=0o700)
        except FileExistsError:
            pass
        info = target.lstat()
        if (target.resolve() != target or not stat.S_ISDIR(info.st_mode)
                or info.st_uid != os.getuid() or info.st_mode & 0o022):
            raise ValueError("unsafe verification build lane")
    return target


def compiler_input_digest(path):
    """Project only exact historical storage-compatible inputs; never Source proof."""
    raw = path.read_bytes()
    actual = hashlib.sha256(raw).hexdigest()
    if path in (ROOT / "Cargo.toml", ROOT / "Cargo.lock") and len(raw) <= 1024**2:
        pinned = WALKING_PATCH_CACHE_INPUTS.get((path.name, actual))
        if pinned is None:
            pinned = WAREHOUSE_RELEASE_CACHE_INPUTS.get((path.name, actual))
        if pinned is not None:
            return pinned
        try:
            parsed = tomllib.loads(raw.decode("utf-8"))
            normalized = raw
            historical = WORKSPACE_CACHE_MANIFEST_SHA256
            prior_version = b'1.2.0'
            if path == ROOT / "Cargo.toml":
                current_version = parsed.get("workspace", {}).get("package", {}).get("version")
                if current_version in ("2.1.0", "2.2.0"):
                    historical, prior_version = WORKSPACE_2_0_CACHE_MANIFEST_SHA256, b'2.0.0'
                elif current_version not in ("1.3.0", "1.4.0"):
                    return actual
                section = ('[workspace.package]\nversion = "'+current_version+'"\n').encode()
                if raw.count(section) != 1:
                    return actual
                normalized = raw.replace(section, section.replace(current_version.encode(), prior_version), 1)
            else:
                historical = WORKSPACE_CACHE_LOCK_SHA256
                owned = [package for package in parsed.get("package", [])
                         if package.get("name") in WORKSPACE_CACHE_OWNED_NAMES]
                versions = {package.get("version") for package in owned}
                if len(versions) != 1 or not versions <= {"1.3.0", "1.4.0", "2.1.0", "2.2.0"}:
                    return actual
                current_version = next(iter(versions))
                if current_version == "2.2.0":
                    historical, prior_version = WORKSPACE_2_1_CACHE_LOCK_SHA256, b'2.1.0'
                elif current_version == "2.1.0":
                    historical, prior_version = WORKSPACE_2_0_CACHE_LOCK_SHA256, b'2.0.0'
                if (len(owned) != len(WORKSPACE_CACHE_OWNED_NAMES)
                        or {package["name"] for package in owned} != WORKSPACE_CACHE_OWNED_NAMES
                        or any("source" in package for package in owned)):
                    return actual
                blocks = raw.split(b"\n[[package]]\n")
                changed = set()
                for index, block in enumerate(blocks[1:], 1):
                    name = re.search(rb'^name = "([^"]+)"$', block, re.M)
                    if name is not None and name[1].decode() in WORKSPACE_CACHE_OWNED_NAMES:
                        version = ('version = "'+current_version+'"\n').encode()
                        if not block.startswith(b'name = "'+name[1]+b'"\n'+version):
                            return actual
                        changed.add(name[1].decode())
                        blocks[index] = block.replace(version, b'version = "'+prior_version+b'"\n', 1)
                if changed != WORKSPACE_CACHE_OWNED_NAMES:
                    return actual
                normalized = b"\n[[package]]\n".join(blocks)
            if hashlib.sha256(normalized).hexdigest() == historical:
                return historical
        except (UnicodeError, tomllib.TOMLDecodeError, TypeError, ValueError):
            pass
        return actual
    if (path != ROOT / "crates/gz-sim-scene/Cargo.toml"
            or actual == SCENE_MANIFEST_BASELINE_SHA256 or len(raw) > 128 * 1024):
        return actual
    try:
        manifest = tomllib.loads(raw.decode("utf-8"))
        package = manifest.get("package")
        targets = manifest.get("test")
        if (not isinstance(package, dict) or package.get("autotests") is not False
                or not isinstance(targets, list) or not 1 <= len(targets) <= 256):
            return actual
        names, paths = set(), set()
        for target in targets:
            if not isinstance(target, dict) or set(target) != {"name", "path"}:
                return actual
            name, source = target["name"], target["path"]
            if (not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", name)
                    or not isinstance(source, str)
                    or not re.fullmatch(r"tests/(?:[A-Za-z0-9_-]+/)*[A-Za-z0-9_-]+\.rs", source)
                    or name in names or source in paths):
                return actual
            names.add(name)
            paths.add(source)
        del package["autotests"]
        del manifest["test"]
        semantic = hashlib.sha256(json.dumps(
            manifest, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
        if semantic == SCENE_MANIFEST_SEMANTICS_SHA256:
            return SCENE_MANIFEST_BASELINE_SHA256
    except (UnicodeError, tomllib.TOMLDecodeError, TypeError, ValueError):
        pass
    return actual  # All other changes retain a distinct compiler namespace.


@contextmanager
def build_cache():
    """Cache compiler products only; every invocation still runs fresh checks."""
    global STAGED_CACHE_ROOT, STAGED_CACHE_OWNER
    selected = Path(os.environ.get("GZ_VERIFY_BUILD_CACHE",
                                   str(Path.home() / ".cache/gz-sim-verification")))
    if not selected.is_absolute() or selected.resolve() != selected:
        raise ValueError("verification build cache must be an absolute canonical directory")
    selected.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = selected.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o022:
        raise ValueError("verification build cache must be owned and not writable by others")
    descriptor = os.open(selected / ".lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        lock = os.fstat(descriptor)
        if (not stat.S_ISREG(lock.st_mode) or lock.st_uid != os.getuid()
                or lock.st_nlink != 1 or lock.st_mode & 0o022):
            raise ValueError("unsafe verification build cache lock")
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError("verification build cache is busy; refusing an unbounded queue") from error
        inputs = [ROOT / name for name in ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml",
                                          ".cargo/config.toml", "scripts/rustc-coverage.py",
                                          "planning/coverage-profiles.json")]
        inputs += sorted((ROOT / "crates").glob("*/Cargo.toml"))
        compiler = run(["rustc", "-vV"], capture_output=True, text=True).stdout
        identity = {"lane_layout": 2, "compiler": compiler, "platform": sys.platform,
                    "inputs": {str(p.relative_to(ROOT)): (
                                   COVERAGE_CACHE_ABI_SHA256
                                   if p == ROOT / "planning/coverage-profiles.json"
                                   else compiler_input_digest(p))
                               for p in inputs},
                    "flags": {k: v for k, v in os.environ.items()
                              if k.startswith(("CARGO_PROFILE_", "RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS"))
                              or k in ("CARGO_INCREMENTAL", "RUSTC", "RUSTC_WRAPPER", "RUSTUP_TOOLCHAIN")}}
        key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
        cache = selected / key
        cache.mkdir(mode=0o700, exist_ok=True)
        info = cache.lstat()
        if (cache.resolve() != cache or not stat.S_ISDIR(info.st_mode)
                or info.st_uid != os.getuid() or info.st_mode & 0o022):
            raise ValueError("unsafe verification cache lane")
        previous = {k: os.environ.get(k) for k in ("GZ_VERIFY_BUILD_CACHE", "CARGO_TARGET_DIR")}
        previous_staged = STAGED_CACHE_ROOT, STAGED_CACHE_OWNER
        try:
            os.environ["GZ_VERIFY_BUILD_CACHE"] = str(cache)
            os.environ["CARGO_TARGET_DIR"] = str(build_target("ordinary"))
            STAGED_CACHE_ROOT, STAGED_CACHE_OWNER = cache, os.getpid()
            yield cache
        finally:
            STAGED_CACHE_ROOT, STAGED_CACHE_OWNER = previous_staged
            for name, value in previous.items():
                if value is None:
                    os.environ.pop(name, None)
                else:
                    os.environ[name] = value
    finally:
        os.close(descriptor)


def owned_coverage(report, lcov, crates):
    """Select whole owned records without merging aliases or changing counters."""
    owned = {path for paths in crates.values() for path in paths}
    view = {"data": [{"files": [file for file in data["files"]
                               if Path(file["filename"]).resolve() in owned]}
                     for data in report["data"]]}
    records, block = [], []
    for line in lcov.split("\n"):
        block.append(line)
        if line == "end_of_record":
            sources = [value[3:] for value in block if value.startswith("SF:")]
            if len(sources) != 1:
                raise ValueError("LCOV record must have exactly one source")
            if Path(sources[0]).resolve() in owned:
                records.append("\n".join(block) + "\n")
            block = []
    if any(block):
        raise ValueError("unterminated LCOV record")
    return view, "".join(records)


def check_coverage(report, crates, zero_executable=frozenset()):
    """Reject missing instrumentation and enforce each crate independently."""
    facade = (ROOT / "crates/gz-renderer/src/lib.rs").resolve()
    if not set(zero_executable) <= {facade, (ROOT / proto_inputs.FACADE).resolve()}:
        raise ValueError("unrecognized zero-executable source")
    if facade in zero_executable:
        check_gpu_source(report)
    files = {}
    for data in report["data"]:
        for file in data["files"]:
            path = Path(file["filename"]).resolve()
            if path in files:
                raise ValueError(f"duplicate coverage for {path}")
            files[path] = file
    total = {metric: [0, 0] for metric in ("lines", "regions")}
    summaries = {}
    for crate, sources in crates.items():
        if not sources:
            raise ValueError(f"{crate}: no production sources")
        missing = set(sources) - files.keys() - set(zero_executable)
        if missing:
            raise ValueError(f"{crate}: uninstrumented sources: {sorted(map(str, missing))}")
        counts = {metric: [0, 0] for metric in total}
        for source in sources:
            if source in zero_executable:
                if source in files and any(files[source]["summary"][metric]["count"] for metric in counts):
                    raise ValueError(f"zero-executable source has executable regions: {source}")
                continue
            for metric in counts:
                value = files[source]["summary"][metric]
                counts[metric][0] += value["covered"]
                counts[metric][1] += value["count"]
        for metric, (covered, count) in counts.items():
            if count == 0 or covered * 100 <= count * 95:
                raise ValueError(f"{crate}: {metric} {covered}/{count} must exceed 95%")
            total[metric][0] += covered
            total[metric][1] += count
        summaries[crate] = counts
    if not summaries:
        raise ValueError("no production crates")
    summaries["workspace"] = total
    return summaries


TEST_SUPPORT_PACKAGE = "gz-render-test-support"


def validate_test_support(metadata, required=True):
    members = set(metadata["workspace_members"])
    packages = [package for package in metadata["packages"] if package["id"] in members]
    support = [package for package in packages if package["name"] == TEST_SUPPORT_PACKAGE]
    if not support and not required:
        return
    if len(support) != 1:
        raise ValueError("missing or duplicate render test-support package")
    package = support[0]
    expected = (ROOT / "tests/support/render-fixtures/Cargo.toml").resolve()
    if (Path(package["manifest_path"]).resolve() != expected or package.get("publish") != []
            or package.get("metadata", {}).get("gz-sim", {}).get("role") != "test-support"):
        raise ValueError("invalid render test-support ownership")
    targets = package["targets"]
    root = expected.parent
    if (not any("bin" in target["kind"] for target in targets)
            or not any("test" in target["kind"] for target in targets)
            or any(not set(target["kind"]) <= {"bin", "test"}
                   or not Path(target["src_path"]).resolve().is_relative_to(root)
                   for target in targets)):
        raise ValueError("invalid render test-support targets")
    for other in packages:
        if other["id"] != package["id"] and any(
                dependency["name"] == TEST_SUPPORT_PACKAGE for dependency in other["dependencies"]):
            raise ValueError("production package depends on test-support")


def production_sources():
    metadata = json.loads(run(["cargo", "metadata", "--locked", "--no-deps", "--format-version=1"], capture_output=True, text=True).stdout)
    validate_test_support(metadata, required=False)
    members = set(metadata["workspace_members"])
    production_kinds = {"lib", "rlib", "staticlib", "cdylib", "proc-macro", "bin", "custom-build"}
    sources = {}
    for package in metadata["packages"]:
        if package["id"] not in members or package["name"] == TEST_SUPPORT_PACKAGE:
            continue
        root = Path(package["manifest_path"]).parent.resolve()
        paths = set((root / "src").rglob("*.rs"))
        if (root / "build.rs").exists():
            paths.add(root / "build.rs")
        for target in package["targets"]:
            if production_kinds.intersection(target["kind"]):
                source = Path(target["src_path"]).resolve()
                if not source.is_relative_to(root):
                    raise ValueError(f"production target outside package root: {source}")
                paths.add(source)
        sources[package["name"]] = sorted(paths)
    return sources


def changed_lines(diff):
    result, path = {}, None
    old_left = new_left = 0
    have_file = expect_new = False
    for line in diff.split("\n"):
        if line == "\\ No newline at end of file":
            continue
        if old_left or new_left:
            prefix = line[:1]
            if prefix not in ("+", "-", " "):
                raise ValueError("incomplete changed-line hunk")
            old_left -= prefix != "+"
            new_left -= prefix != "-"
            if old_left < 0 or new_left < 0:
                raise ValueError("changed-line hunk exceeds its counts")
            continue
        if line.startswith("diff --git "):
            path, have_file, expect_new = None, False, False
        elif line.startswith("--- "):
            path, have_file, expect_new = None, False, True
        elif line.startswith("+++ "):
            if not expect_new:
                raise ValueError("changed-line file header without old path")
            name = line[4:].removesuffix("\t")
            if name != "/dev/null" and not name.startswith("b/"):
                raise ValueError("unsupported quoted diff path")
            path = None if name == "/dev/null" else name[2:]
            have_file, expect_new = True, False
        elif line.startswith("@@"):
            match = re.fullmatch(r"@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@(?: .*)?", line)
            if not match or not have_file:
                raise ValueError("invalid changed-line hunk")
            old_left, new_left = int(match[2] or 1), int(match[4] or 1)
            start = int(match[3])
            if path is None and new_left:
                raise ValueError("changed lines without a file")
            if path is not None and new_left:
                result.setdefault(path, set()).update(range(start, start + new_left))
        elif line.startswith(("+", "-", " ")):
            raise ValueError("changed-line content outside a hunk")
    if old_left or new_left or expect_new:
        raise ValueError("incomplete changed-line diff")
    return result


def source_line_numbers(path):
    data = path.read_bytes()
    count = data.count(b"\n") + bool(data and not data.endswith(b"\n"))
    return set(range(1, count + 1))


def changed_sources(sources, index=False):
    files = {str(path.relative_to(ROOT)): path for paths in sources.values() for path in paths}
    base = os.environ.get("GZ_COVERAGE_BASE") if not index else None
    head = profile_process.call(["git", "rev-parse", "--verify", "HEAD"], cwd=ROOT, capture_output=True, text=True)
    command = ["git", "-c", "core.quotepath=false", "diff", "--no-ext-diff", "--no-renames", "--unified=0"]
    if index:
        command += ["--cached", *(["HEAD"] if head.returncode == 0 else [])]
    elif base:
        if not re.fullmatch(r"[0-9a-f]{40}", base):
            raise ValueError("invalid coverage base SHA")
        if base == "0" * 40:
            return {name: source_line_numbers(path) for name, path in files.items()}
        run(["git", "cat-file", "-e", f"{base}^{{commit}}"], capture_output=True)
        command += [base, "HEAD"]
    else:
        if head.returncode != 0:
            return {name: source_line_numbers(path) for name, path in files.items()}
        command += [head.stdout.strip()]
    diff = run([*command, "--", "*.rs"], capture_output=True).stdout.decode("utf-8")
    changed = changed_lines(diff)
    if not index and not base:
        untracked = run(["git", "ls-files", "--others", "--exclude-standard", "-z"], capture_output=True).stdout.decode("utf-8").split("\0")
        for name in set(untracked) & files.keys():
            changed[name] = source_line_numbers(files[name])
        if not changed:
            # A clean checkout validates its latest commit; CI supplies the full push/PR base.
            parent = profile_process.call(["git", "rev-parse", "--verify", "HEAD^"], cwd=ROOT, capture_output=True, text=True)
            if parent.returncode == 0:
                changed = changed_lines(run([*command[:-1], "HEAD^", "HEAD", "--", "*.rs"], capture_output=True).stdout.decode("utf-8"))
            else:
                changed = {name: source_line_numbers(path) for name, path in files.items()}
    return changed


def check_changed_coverage(lcov, changed, crates, executable_counts=None, zero_executable=frozenset()):
    lines, source = {}, None
    for line in lcov.split("\n"):
        if line.startswith("SF:"):
            source = Path(line[3:]).resolve()
            if source in lines:
                raise ValueError(f"duplicate LCOV source: {source}")
            lines[source] = {}
        elif line.startswith("DA:"):
            if source is None:
                raise ValueError("LCOV count without source")
            number, count, *_ = line[3:].split(",")
            number, count = int(number), int(count)
            if number <= 0 or count < 0 or number in lines[source]:
                raise ValueError(f"invalid or duplicate LCOV line: {source}:{number}")
            lines[source][number] = count
    totals = {}
    for crate, sources in crates.items():
        covered, count = 0, 0
        for path in sources:
            if path in zero_executable:
                if lines.get(path):
                    raise ValueError(f"zero-executable source has LCOV lines: {path}")
                continue
            if path not in lines:
                raise ValueError(f"missing LCOV source: {path}")
            if not lines[path] and (executable_counts is None or executable_counts[path] > 0):
                raise ValueError(f"missing executable LCOV lines: {path}")
            changed_in_file = set(changed.get(str(path.relative_to(ROOT)), []))
            for number in changed_in_file & lines[path].keys():
                count += 1
                covered += lines[path][number] > 0
        if count and covered * 100 <= count * 95:
            raise ValueError(f"{crate}: changed executable lines {covered}/{count} must exceed 95%")
        totals[crate] = [covered, count]
    return totals


# Vulkan-only crates run on the renderer runner, including the optional physics accelerator.
RENDER_PACKAGES = frozenset({
    "gz-camera-output", "gz-physics-gpu",
    "gz-render-frame", "gz-renderer", "gz-render-protocol",
    "gz-render-client", "gz-render-worker", "gz-render-scene",
})
RENDER_SHARED_PACKAGES = frozenset({"gz-sim-core", "gz-sim-scene", "gz-sim-cli", "gz-sim-server", proto_inputs.PACKAGE})
# These two complete module trees are owned by the GPU-enabled build. Shared
# source files, including their conditional branches, remain in both reports.
GPU_MODULES = {"gz-sim-scene": "gpu_scene", "gz-sim-server": "gpu_control"}


def gpu_module_files(crate, sources):
    if crate not in GPU_MODULES:
        return set()
    module = ROOT / "crates" / crate / "src" / GPU_MODULES[crate]
    return {path for path in sources if path == module.with_suffix(".rs") or path.is_relative_to(module)}


def check_gpu_module_dependencies(profile, artifacts, target_dir):
    """Bind each conditional module to the exact package lib compiled by Cargo."""
    proof = {}
    for crate, name in GPU_MODULES.items():
        src = ROOT / "crates" / crate / "src"
        if not src.is_dir():
            continue
        expected = gpu_module_files(crate, src.rglob("*.rs"))
        if src / (name + ".rs") not in expected:
            raise ValueError(f"{crate}: missing declared GPU module root")
        active = profile == "renderer"
        builds = [item for item in artifacts
                  if item["target"]["kind"] == ["lib"]
                  and Path(item["target"]["src_path"]) == src / "lib.rs"
                  and not item["profile"]["test"]]
        outputs = {Path(file) for item in builds for file in item["filenames"]}
        metadata = [path for path in outputs if path.suffix == ".rmeta"]
        libraries = [path for path in outputs if path.suffix == ".rlib"]
        if (len(metadata) != 1 or len(libraries) != 1
                or any(("gpu-batch" in item["features"]) != active for item in builds)):
            raise ValueError(f"{crate}: wrong GPU module feature graph for {profile}")
        rmeta, library = metadata[0], libraries[0]
        dep_info = rmeta.with_name(rmeta.stem.removeprefix("lib") + ".d")
        if (not rmeta.name.startswith("lib" + crate.replace("-", "_") + "-")
                or any(path.is_symlink() or not path.is_file()
                       or not path.resolve().is_relative_to(target_dir.resolve())
                       for path in (library, rmeta, dep_info))):
            raise ValueError(f"{crate}: invalid Cargo library dependency file")
        data = dep_info.read_bytes()
        # rustc emits one stand-alone make target per source file as well as
        # the combined output rules. Resolve the former relative to Cargo's cwd.
        used = {(ROOT / line[:-1].replace("\\ ", " ")).resolve()
                for line in data.decode().splitlines() if line.endswith(".rs:")}
        if src / "lib.rs" not in used or (expected & used) != (expected if active else set()):
            raise ValueError(f"{crate}: compiled modules disagree with {profile} ownership")
        proof[crate] = {"feature": "gpu-batch", "enabled": active,
                        "dep_info_sha256": hashlib.sha256(data).hexdigest(),
                        "modules": sorted(str(p.relative_to(ROOT)) for p in expected)}
    return proof


RGB_FEATURE = "gz-sim-cli/rgb-camera"
HEADLESS_FEATURES = [RGB_FEATURE, "gz-sim-cli/landing-audit", "gz-physics-xpbd/one-way-checkpoint"]
RENDER_FEATURES = ["gz-renderer/gpu", RGB_FEATURE, "gz-sim-cli/gpu-batch"]


def test_profile_policy():
    return {"opt_level": 1, "debug_assertions": True, "overflow_checks": True,
            "codegen_units": TEST_CODEGEN_UNITS, "package_opt_levels": dict(TEST_PACKAGE_OPT_LEVELS)}


def test_profile_config():
    return [arg for package, level in sorted(TEST_PACKAGE_OPT_LEVELS.items())
            for arg in ("--config", f'profile.test.package."{package}".opt-level={level}')]


def test_package_profiles(metadata):
    """Bind actual Cargo IDs to package names/versions, never target-name guesses."""
    profiles = {}
    for package in metadata["packages"]:
        identity, name, version = (package.get(key) for key in ("id", "name", "version"))
        if (not all(isinstance(value, str) and value for value in (identity, name, version))
                or identity in profiles):
            raise ValueError("invalid or duplicate Cargo package identity")
        profiles[identity] = {"name": name, "version": version,
                              "opt_level": TEST_PACKAGE_OPT_LEVELS.get(f"{name}:{version}", 1)}
    return profiles


def check_test_artifact_profiles(artifacts, packages):
    # This is the existing executable coverage-object domain. Host build
    # scripts, proc macros and their dependencies keep Cargo's separate policy.
    if not artifacts:
        raise ValueError("Cargo runtime/test artifact domain is empty")
    for artifact in artifacts:
        package = packages.get(artifact.get("package_id"))
        profile = artifact.get("profile")
        if (package is None or not isinstance(profile, dict)
                or profile.get("opt_level") != str(package["opt_level"])
                or profile.get("debug_assertions") is not True
                or profile.get("overflow_checks") is not True):
            raise ValueError("Cargo runtime/test artifact optimization or safety policy differs")


def profile_package_metadata(directory, command):
    options = []
    for index, arg in enumerate(command):
        if arg == "--features":
            options += [arg, command[index + 1]]
        elif arg in ("--all-features", "--no-default-features"):
            options.append(arg)
    # All measured executable/test targets are workspace members. Asking Cargo
    # for unrelated target-platform dependency manifests can fetch Android
    # packages even after every actual Linux target has successfully run.
    result = run(["cargo", "metadata", "--locked", "--offline", "--no-deps", "--format-version=1", *options],
                 capture_output=True, text=True)
    metadata = json.loads(result.stdout)
    packages = test_package_profiles(metadata)
    members = metadata.get("workspace_members")
    if (metadata.get("resolve") is not None or not isinstance(members, list) or not members
            or not all(isinstance(member, str) for member in members)
            or len(set(members)) != len(members) or set(packages) != set(members)):
        raise ValueError("profile metadata does not describe exactly the workspace package domain")
    (directory / "cargo-metadata.json").write_text(result.stdout)
    return packages


def load_profile_contract():
    path = ROOT / "planning/coverage-profiles.json"
    if path.is_symlink() or not path.is_file() or not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError("missing or unsafe coverage profile contract")
    contract = json.loads(path.read_text())
    expected = {
        "version": 2,
        "test_profile": test_profile_policy(),
        "source_distribution": "local-physics",
        "interoperability": "wire-protocol",
        "profiles": {
            "headless": {"exclude_packages": sorted(RENDER_PACKAGES | {TEST_SUPPORT_PACKAGE}),
                         "runner": "cpu", "features": HEADLESS_FEATURES},
            "renderer": {"packages": sorted(RENDER_PACKAGES | RENDER_SHARED_PACKAGES),
                         "consumer_packages": [],
                         "features": RENDER_FEATURES, "runner": "vulkan"},
        },
        "gpu_module_roots": GPU_MODULES,
        "excluded_sources": [],
        "test_support_packages": [TEST_SUPPORT_PACKAGE],
    }
    if (contract != expected
            or type(contract["test_profile"]["codegen_units"]) is not int
            or type(contract["test_profile"]["opt_level"]) is not int
            or contract["test_profile"]["debug_assertions"] is not True
            or contract["test_profile"]["overflow_checks"] is not True
            or any(type(value) is not int for value in contract["test_profile"]["package_opt_levels"].values())):
        raise ValueError("invalid coverage profile contract")
    return contract


def profile_plan(sources):
    """Measure every source and exercise the shared CLI camera path in both runs."""
    if local_release_scope.WORKER in sources:
        raise ValueError("local physics profile received distributed sources")
    missing = (RENDER_PACKAGES | RENDER_SHARED_PACKAGES) - sources.keys()
    if missing:
        raise ValueError(f"required renderer profile packages missing: {sorted(missing)}")
    unexpected = {name for name in sources if name.startswith("gz-render") and name not in RENDER_PACKAGES}
    if unexpected:
        raise ValueError(f"undeclared renderer packages: {sorted(unexpected)}")
    headless = {}
    for name, files in sources.items():
        if name not in RENDER_PACKAGES:
            gpu_only = gpu_module_files(name, files)
            headless[name] = [path for path in files if path not in gpu_only]
    render = {name: sources[name] for name in sorted(RENDER_PACKAGES | RENDER_SHARED_PACKAGES)}
    if not headless or any(not files for files in sources.values()):
        raise ValueError("empty production crate or headless profile")
    owners = {}
    for name, files in sources.items():
        for path in files:
            path = Path(path).resolve()
            if path in owners:
                raise ValueError(f"production source has multiple owners: {path}")
            owners[path] = name
    headless_command = ["cargo", "test", "--locked", "--no-fail-fast", "--workspace", "--all-targets", "--features", ",".join(HEADLESS_FEATURES)]
    for name in sorted(RENDER_PACKAGES | {TEST_SUPPORT_PACKAGE}):
        headless_command += ["--exclude", name]
    render_command = ["cargo", "test", "--locked", "--no-fail-fast", "--all-targets"]
    for name in render:
        render_command += ["--package", name]
    render_command += ["--package", TEST_SUPPORT_PACKAGE, "--features", ",".join(RENDER_FEATURES)]
    headless_command += test_profile_config()
    render_command += test_profile_config()
    return {"headless": (headless, headless_command), "renderer": (render, render_command)}


def check_profile_reports(plan, reports, zero_sources=None):
    """Each mandatory profile is independently complete and strictly covered."""
    if set(plan) != {"headless", "renderer"} or set(reports) != set(plan):
        raise ValueError("missing or unexpected required coverage profiles")
    zero_sources = zero_sources or {}
    if (set(zero_sources) - {"headless", "renderer"}
            or set(zero_sources.get("headless", ())) - {(ROOT / proto_inputs.FACADE).resolve()}):
        raise ValueError("zero-executable classification in an unexpected profile")
    return {name: check_coverage(reports[name], crates, zero_sources.get(name, frozenset()))
            for name, (crates, _) in plan.items()}


def check_gpu_source(report):
    gpu_source = (ROOT / "crates/gz-renderer/src/gpu.rs").resolve()
    gpu_files = [file for data in report["data"] for file in data["files"]
                 if Path(file["filename"]).resolve() == gpu_source]
    if (len(gpu_files) != 1 or any(gpu_files[0]["summary"][metric]["count"] == 0
                                   for metric in ("lines", "regions"))):
        raise ValueError("renderer GPU implementation is inactive or uninstrumented")


def check_headless_dependencies():
    metadata = json.loads(run(["cargo", "metadata", "--locked", "--no-deps", "--format-version=1"],
                              capture_output=True, text=True).stdout)
    defaults = set(metadata["workspace_default_members"])
    default_names = {package["name"] for package in metadata["packages"] if package["id"] in defaults}
    forbidden_defaults = default_names & (RENDER_PACKAGES | {TEST_SUPPORT_PACKAGE})
    if forbidden_defaults:
        raise ValueError(f"renderer packages in default workspace build: {sorted(forbidden_defaults)}")
    forbidden = {"bevy_render", "bevy_window", "bevy_winit", "bevy_core_pipeline", "bevy_pbr",
                 "bevy_shader", "ash", "naga", "vulkano", "winit", "raw-window-handle"}
    common = ["cargo", "tree", "--locked", "--edges", "normal,build", "--prefix", "none", "--format", "{p}"]
    selected = ["--workspace"]
    for name in sorted(RENDER_PACKAGES | {TEST_SUPPORT_PACKAGE}):
        selected += ["--exclude", name]
    for label, selection in (("CLI", ["--package", "gz-sim-cli"]), ("workspace", selected)):
        result = run([*common, *selection], capture_output=True, text=True)
        packages = {line.split()[0] for line in result.stdout.splitlines() if line.strip()}
        found = {name for name in packages if name in forbidden or name.startswith(("gz-render", "wgpu"))}
        if found:
            raise ValueError(f"headless {label} has rendering dependencies: {sorted(found)}")


def require_toolchain(version, environment):
    if "release: 1.97.1" not in version.splitlines():
        raise ValueError("coverage requires Rust 1.97.1")
    if any(environment.get(name) for name in ("RUSTC", "CARGO_BUILD_RUSTC", "RUSTC_WRAPPER")):
        raise ValueError("unverified compiler override")


def renderer_executables(stdout, target_root):
    """Bind cross-package subprocesses to Cargo's actual feature-enabled binaries."""
    expected = {
        "gz-sim-rs": ("gz-sim-cli", "crates/gz-sim-cli/src/main.rs"),
        "gz-render-worker": ("gz-render-worker", "crates/gz-render-worker/src/main.rs"),
    }
    bound = {}
    target_root = Path(target_root).resolve()
    for line in stdout.splitlines():
        try:
            item = json.loads(line)
        except json.JSONDecodeError:
            continue
        if not isinstance(item, dict) or item.get("reason") != "compiler-artifact":
            continue
        target = item.get("target", {})
        name = target.get("name")
        if name not in expected or item.get("profile", {}).get("test") is not False:
            continue
        package, source = expected[name]
        manifest = (ROOT / "crates" / package / "Cargo.toml").resolve()
        path = Path(item.get("executable") or "")
        if (name in bound or target.get("kind") != ["bin"]
                or target.get("crate_types") != ["bin"]
                or target.get("src_path") != str((ROOT / source).resolve())
                or item.get("manifest_path") != str(manifest)
                or not item.get("package_id", "").startswith("path+" + manifest.parent.as_uri() + "#")
                or not path.is_absolute() or path.is_symlink() or not path.is_file()
                or str(path) != str(path.resolve()) or not path.resolve().is_relative_to(target_root)
                or str(path) not in item.get("filenames", [])
                or not os.access(path, os.X_OK)
                or (name == "gz-sim-rs" and "rgb-camera" not in item.get("features", []))):
            raise ValueError(f"invalid renderer executable binding: {name}")
        with path.open("rb") as binary:
            if binary.read(4) != b"\x7fELF":
                raise ValueError(f"renderer executable is not ELF: {name}")
            binary.seek(0)
            digest = hashlib.file_digest(binary, "sha256").hexdigest()
        bound[name] = {"sha256": digest, "cargo_artifact": item}
    if set(bound) != set(expected):
        raise ValueError("missing renderer CLI/worker executable binding")
    return bound


def same_renderer_executables(prepared, actual):
    """Cargo may mark a cached artifact fresh; its identity and bytes cannot drift."""
    identity = ("package_id", "manifest_path", "target", "profile", "features", "executable", "filenames")
    if (set(prepared) != set(actual) or any(
            prepared[name]["sha256"] != actual[name]["sha256"]
            or any(prepared[name]["cargo_artifact"].get(key) != actual[name]["cargo_artifact"].get(key)
                   for key in identity) for name in prepared)):
        raise ValueError("renderer executable changed between preparation and execution")


def cargo_build_rows(output):
    """Read Cargo's machine records alongside ordinary libtest output."""
    rows = []
    for line in output.splitlines():
        if not line.startswith("{"):
            continue
        try:
            item = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(item, dict) and item.get("reason") == "compiler-artifact":
            rows.append(item)
    return rows


SCENE_SUITE_MANIFEST = "planning/scene-integration-suites.json"


def scene_suite_layout(root):
    """Close Cargo's explicit targets over every original integration module."""
    package = root / "crates/gz-sim-scene"
    manifest = package / "Cargo.toml"
    if not manifest.is_file():
        return {}
    cargo = tomllib.loads(manifest.read_text())
    if cargo.get("package", {}).get("autotests") is not False:
        return {}  # Retained older/native fixtures still use ordinary Cargo roots.
    data = json.loads((root / SCENE_SUITE_MANIFEST).read_text())
    if (set(data) != {"version", "package", "suites", "standalone"} or data["version"] != 1
            or data["package"] != "gz-sim-scene" or not isinstance(data["suites"], dict)
            or not 8 <= len(data["suites"]) <= 12 or not isinstance(data["standalone"], list)):
        raise ValueError("invalid scene integration suite manifest")
    all_sources = set(); targets = []; suites = {}
    def admit(name):
        if (not isinstance(name, str) or not re.fullmatch(r"crates/gz-sim-scene/tests/[a-z][a-z0-9_]*\.rs", name)
                or name in all_sources):
            raise ValueError("duplicate or unsafe scene integration module")
        path = root / name
        if path.resolve() != path or not path.is_file():
            raise ValueError("scene integration module escaped Source")
        all_sources.add(name)
        return path
    for name in data["standalone"]:
        path = admit(name); targets.append({"name": path.stem, "path": "tests/" + path.name})
    for name, sources in data["suites"].items():
        if (not re.fullmatch(r"scene_suite_[0-9]{2}", name) or not isinstance(sources, list)
                or not sources or len(sources) > 64 or sources != sorted(sources)):
            raise ValueError("invalid scene suite/module roster")
        paths = [admit(source) for source in sources]
        wrapper = package / "tests/suites" / (name + ".rs")
        body = ("// Copyright (C) 2026 Open Source Robotics Foundation\n"
                "// SPDX-License-Identifier: Apache-2.0\n"
                "// Original integration modules retain their source paths and run in separate processes.\n")
        body += "".join(f'#[path = "../{path.name}"]\nmod {path.stem};\n' for path in paths)
        if wrapper.resolve() != wrapper or wrapper.read_text() != body:
            raise ValueError("scene suite wrapper differs from its complete module roster")
        suites[str(wrapper)] = {path.stem: str(path.relative_to(root)) for path in paths}
        targets.append({"name": name, "path": "tests/suites/" + name + ".rs"})
    physical = {str(path.relative_to(root)) for path in (package / "tests").glob("*.rs")}
    if all_sources != physical or len(all_sources) > 1024:
        raise ValueError("scene suite partition omits or adds an original integration module")
    if sorted(cargo.get("test", []), key=lambda row: row.get("name", "")) != sorted(targets, key=lambda row: row["name"]):
        raise ValueError("Cargo scene test targets differ from suite/standalone closure")
    if {str(path) for path in (package / "tests/suites").glob("*.rs")} != set(suites):
        raise ValueError("undeclared scene suite Source")
    return suites


def scene_suite_inputs(root):
    layout = scene_suite_layout(root)
    return ([root / SCENE_SUITE_MANIFEST, *(Path(path) for path in layout),
             *(root / name for modules in layout.values() for name in modules.values())] if layout else [])


def scene_suite_listing(text):
    lines = [line for line in text.splitlines() if line]
    names = []
    for line in lines:
        match = re.fullmatch(r"([A-Za-z0-9_:]+): test", line)
        if match is None or match[1] in names or len(names) >= 10000:
            raise ValueError("invalid or duplicate scene suite test listing")
        names.append(match[1])
    return sorted(names)


def discover_scene_modules(executable, modules, context, directory, index, channel_budget):
    """Retain actual full/ignored listings; each module is a separate runtime."""
    raw = directory / "primary-discovery-raw"
    proof = {"modules": {}}
    lists = {}
    for label, flags in (("all", []), ("ignored", ["--ignored"])):
        stem = f"tests-primary-suite-{index:03d}-{label}"
        selected = dict(context["env"]); selected.pop(CLI_CONTEXT_ENV)
        selected["LLVM_PROFILE_FILE"] = str(raw / (stem + "-%p-%m.profraw"))
        result = profile_process.run([executable, *flags, "--list", "--format", "terse"], cwd=Path(context["cwd"]),
            env=selected, directory=directory, label=stem, channel_budget=channel_budget)
        result.check_returncode(); lists[label] = scene_suite_listing(result.stdout)
        for channel in ("stdout", "stderr"):
            proof[label + "_" + channel] = stem + "." + channel
            proof[label + "_" + channel + "_sha256"] = hashlib.sha256((directory / (stem + "." + channel)).read_bytes()).hexdigest()
    if (not lists["all"] or not set(lists["ignored"]) <= set(lists["all"])
            or any(name.split("::", 1)[0] not in modules for name in lists["all"])):
        raise ValueError("scene suite listed cases escape the declared module roster")
    for module, source in modules.items():
        names = [name for name in lists["all"] if name.startswith(module + "::")]
        if not names:
            raise ValueError("scene logical module has no listed tests")
        proof["modules"][module] = {"source": source, "source_sha256": hashlib.sha256((ROOT / source).read_bytes()).hexdigest(),
                                   "cases": names, "ignored": [name for name in lists["ignored"] if name in names]}
    return proof


def check_scene_module_result(result, module, suite_cases):
    if result.returncode:
        return  # Original failing channels remain failed; never turn them into a pass.
    expected = module["cases"]; ignored = module["ignored"]
    summaries = re.findall(r"test result: ok\. (\d+) passed; (\d+) failed; (\d+) ignored; 0 measured; (\d+) filtered out; finished in [0-9.]+s", result.stdout)
    observed = re.findall(r"(?m)^test ([A-Za-z0-9_:]+) \.\.\. ", result.stdout)
    if (len(summaries) != 1 or tuple(map(int, summaries[0])) != (len(expected)-len(ignored), 0, len(ignored), suite_cases-len(expected))
            or sorted(observed) != expected):
        raise ValueError("scene logical module runtime omitted or added listed cases")


CI_SHARD_COUNT = 4
ACTIVE_CI_SHARD = None


def ci_execution_shard():
    # Activation comes only from validated CI command-line flags in main.
    # Ambient environment variables cannot turn a local hook into a partial run.
    if ACTIVE_CI_SHARD is None:
        return None
    index, count = ACTIVE_CI_SHARD
    if type(index) is not int or type(count) is not int or count != CI_SHARD_COUNT or index not in range(CI_SHARD_COUNT):
        raise ValueError("invalid CI execution shard")
    return index, count


def execution_unit(group, artifact, module=None, case=None):
    manifest = Path(artifact["manifest_path"]); source = Path(artifact["target"]["src_path"])
    if any(not path.is_relative_to(ROOT) or path.resolve() != path or not path.is_file() for path in (manifest, source)):
        raise ValueError("execution unit escaped current Source")
    package = artifact["package_id"].replace(ROOT.as_uri(), "$SOURCE").replace(str(ROOT), "$SOURCE")
    identity = dict(group=group, package=package, manifest=manifest.relative_to(ROOT).as_posix(),
        source=source.relative_to(ROOT).as_posix(), target=artifact["target"]["name"],
        kind=artifact["target"]["kind"], features=artifact.get("features", []), module=module, case=case)
    key = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    # Ownership needs the complete group roster; identity never includes cost.
    return dict(id=key, identity=identity, source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())



CLI_CASE_FAMILIES = frozenset(("local_robot_foundations", "terrain_walk", "walking_robot"))
CLI_FIRST_CASE = "sheet_setdown::impact_clock::tests::fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison"


def cli_case_family(executable, artifact, target):
    """Match only the existing runner's exact, canonical isolated examples."""
    record = artifact["target"]; name = record["name"]
    families = CLI_CASE_FAMILIES | ({"serial_transfer"} if ci_execution_shard() is not None else set())
    if record["kind"] != ["example"] or name not in families:
        return False
    source = ROOT / "crates/gz-sim-cli/examples" / (name + ".rs")
    path = Path(executable)
    if (record["src_path"] != str(source) or source.resolve() != source or not source.is_file()
            or path.parent != target / "debug/examples"
            or re.fullmatch(re.escape(name) + r"-[0-9a-fA-F]{16}", path.name) is None):
        raise ValueError("isolated CLI case family differs from its canonical Cargo target")
    return True


def discover_cli_cases(executable, artifact, context, directory, index, channel_budget):
    """Retain real listings without a parent runner occupying a CPU slot."""
    source = artifact["target"]["src_path"]
    proof = dict(source=source, source_sha256=hashlib.sha256(Path(source).read_bytes()).hexdigest())
    listings = {}
    for label, flags in (("all", []), ("ignored", ["--ignored"])):
        stem = f"tests-cli-cases-{index:03d}-{label}"
        selected = dict(context["env"]); selected.pop(CLI_CONTEXT_ENV)
        selected["LLVM_PROFILE_FILE"] = str(directory / "cli-discovery-raw" / (stem + "-%p-%m.profraw"))
        result = profile_process.run([executable, *flags, "--list", "--format", "terse"],
            cwd=Path(context["cwd"]), env=selected, directory=directory, label=stem, channel_budget=channel_budget)
        result.check_returncode(); listings[label] = scene_suite_listing(result.stdout)
        for channel in ("stdout", "stderr"):
            proof[label + "_" + channel] = stem + "." + channel
            proof[label + "_" + channel + "_sha256"] = hashlib.sha256((directory / (stem + "." + channel)).read_bytes()).hexdigest()
    if not listings["all"] or not set(listings["ignored"]) <= set(listings["all"]):
        raise ValueError("isolated CLI case roster is empty or has an unknown ignored case")
    return dict(proof, cases=listings["all"], ignored=listings["ignored"])


def cli_case_order(names):
    # Start the measured long tail while other independent cases can overlap it.
    names = list(names)
    if CLI_FIRST_CASE in names:
        index = names.index(CLI_FIRST_CASE)
        names[0], names[index] = names[index], names[0]
    priority = (CLI_FIRST_CASE,
        "sheet_setdown::tests::the_same_receiver_can_drop_before_or_after_the_fingers_unload",
        "sheet_setdown::edge::tests::an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls",
        "sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks",
        "sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks",
        "carry::tests::convergence_tests::a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset",
        "payload::tests::light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports",
        "tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals")
    first = [name for name in priority if name in names]
    return first + [name for name in names if name not in first]


def check_cli_case_result(result, case):
    if result.returncode:
        return  # Retain actual failures; they can never qualify.
    ignored = int(case["ignored"])
    summaries = re.findall(r"test result: ok\. (\d+) passed; (\d+) failed; (\d+) ignored; 0 measured; (\d+) filtered out; finished in [0-9.]+s", result.stdout)
    observed = re.findall(r"(?m)^test ([A-Za-z0-9_:]+) \.\.\. ", result.stdout)
    if (len(summaries) != 1 or tuple(map(int, summaries[0])) != (1-ignored, 0, ignored, case["total_cases"]-1)
            or observed != [case["name"]]):
        raise ValueError("isolated CLI runtime omitted, added or changed its exact case")


HEADLESS_TEST_GROUPS = ("primary", "cli", "scene")


def headless_test_groups(prepared):
    """Split only Cargo targets that the full feature-aware cold build selected."""
    roots = [row for row in prepared if row["profile"]["test"] and row.get("executable")]
    suite_layout = scene_suite_layout(ROOT)
    groups = {name: [] for name in HEADLESS_TEST_GROUPS}
    flags = {name: set() for name in groups}
    # Cargo selects a target name across packages. Keep collisions in one
    # group, and keep one integration target with each example family so Cargo
    # unifies its binary/dev dependency graph exactly as in --all-targets.
    families = {"cli": "gz-sim-cli", "scene": "gz-sim-scene"}
    owners = {}
    for row in roots:
        kind, = row["target"]["kind"]
        package = Path(row["manifest_path"]).parent.name
        owners.setdefault((kind, row["target"]["name"]), set()).add(package)
    anchors = {}
    for group, package in families.items():
        candidates = sorted(name for (kind, name), packages in owners.items()
                            if kind == "test" and packages == {package}
                            and not any(row["target"]["name"] == name and row["target"]["src_path"] in suite_layout for row in roots))
        if not candidates:
            raise ValueError(f"no integration companion for headless {package} examples")
        anchors[candidates[0]] = group
    for row in roots:
        kind, = row["target"]["kind"]
        name = row["target"]["name"]
        group = "primary"
        if kind == "example":
            group = next((g for g, package in families.items() if package in owners[(kind, name)]), group)
        elif kind == "test":
            group = anchors.get(name, group)
        elif kind not in ("lib", "proc-macro", "bin", "bench"):
            raise ValueError(f"unsupported headless Cargo test target: {kind} {name}")
        selector = {"lib": ("--lib",), "proc-macro": ("--lib",), "bin": ("--bins",)}.get(kind, ("--" + kind, name))
        flags[group].add(selector)
        groups[group].append(row["executable"])
    if len({row["executable"] for row in roots}) != len(roots):
        raise ValueError("duplicate prepared headless test executable")
    return [(group, [arg for selector in sorted(flags[group]) for arg in selector], sorted(roots))
            for group, roots in groups.items()]


CLI_CONTEXT_ENV = "GZ_COVERAGE_CONTEXT_DIR"
TEST_GROUP_PLAN_LIMIT = 8 * 1024**2
TEST_GROUP_PLAN_LOCK = threading.RLock()


def write_test_group_plan(path, plan, *, item=None):
    # Published groups are detached snapshots. Another group may keep preparing
    # discovery or completing children while this complete plan is serialized.
    with TEST_GROUP_PLAN_LOCK:
        if item is not None:
            matches = [index for index, row in enumerate(plan) if row["name"] == item["name"]]
            if len(matches) != 1:
                raise ValueError("prepared test-group publication has no unique owner")
            plan[matches[0]] = copy.deepcopy(item)
        data = (json.dumps(plan, indent=2) + "\n").encode()
        if len(data) > TEST_GROUP_PLAN_LIMIT:
            raise ValueError("prepared test-group plan exceeds 8 MiB")
        path.write_bytes(data)


def cli_safe_environment(environment, binary_paths):
    exact = {"CARGO", "CARGO_MANIFEST_DIR", "CARGO_MANIFEST_PATH", "CARGO_BIN_NAME", "CARGO_CRATE_NAME",
             "CARGO_HOME", "RUSTUP_HOME", "RUSTUP_TOOLCHAIN", "RUSTC", "RUSTDOC", "OUT_DIR", "PATH",
             "LD_LIBRARY_PATH", "DYLD_FALLBACK_LIBRARY_PATH", "LIBPATH"}
    exact.update("CARGO_PKG_" + name for name in (
        "VERSION", "VERSION_MAJOR", "VERSION_MINOR", "VERSION_PATCH", "VERSION_PRE", "AUTHORS",
        "NAME", "DESCRIPTION", "HOMEPAGE", "REPOSITORY", "LICENSE", "LICENSE_FILE", "RUST_VERSION",
        "README"))
    for name, path in binary_paths.items():
        key = "CARGO_BIN_EXE_" + name
        if key in environment and environment[key] != path:
            raise ValueError("Cargo runtime binary environment differs from its package artifact")
        exact.add(key)
    return {key: value for key, value in sorted(environment.items()) if key in exact}


def cli_environment_digest(environment):
    return hashlib.sha256(json.dumps(environment, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def cli_private_record(path, directory):
    before = path.lstat()
    if (path.parent != directory or path.resolve() != path or not stat.S_ISREG(before.st_mode)
            or before.st_uid != os.getuid() or stat.S_IMODE(before.st_mode) != 0o600
            or before.st_nlink != 1 or before.st_size > 1024**2):
        raise ValueError("unsafe private Cargo runtime context")
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(descriptor, "rb") as stream:
        if ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before):
            raise ValueError("private Cargo context descriptor changed")
        raw = stream.read(1024**2 + 1)
        if (len(raw) != before.st_size or ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before)
                or ci_file_identity(path.lstat()) != ci_file_identity(before)):
            raise ValueError("private Cargo context changed during read")
    row = json.loads(raw)
    if (not isinstance(row, dict) or set(row) != {"argv", "cwd", "env"}
            or not isinstance(row["argv"], list) or not all(isinstance(x, str) for x in row["argv"])
            or not isinstance(row["cwd"], str) or not isinstance(row["env"], dict)
            or not all(isinstance(k, str) and isinstance(v, str) for k, v in row["env"].items())):
        raise ValueError("invalid Cargo runtime context")
    # Live descriptor-backed jobserver capabilities cannot survive the discovery
    # Cargo's exit. Refuse rather than silently replay dangling descriptors.
    if any("--jobserver-" in row["env"].get(key, "") for key in ("CARGO_MAKEFLAGS", "MAKEFLAGS")):
        raise ValueError("descriptor-backed Cargo runtime context cannot be replayed")
    return row, (hashlib.sha256(raw).hexdigest(), ci_file_identity(before))


# Static completed-run component observations, in centiseconds. These are
# priority proxies, never wall-time/acceptance bounds or runtime history.
CLI_ROOT_WEIGHTS = {
    'serial_transfer': (27770, 27770, False),
    'local_robot_foundations': (152872, 19782, True),
    'terrain_walk': (92581, 53712, True),
    'walking_robot': (37477, 37176, True),
    'anchored_ankle': (824, 824, False),
    'gravity_wrist': (526, 526, False),
    'gripping_ankle': (576, 576, False),
    'humanoid_stand': (11097, 11097, False),
    'humanoid_terrain': (13752, 13752, False),
    'loaded_arm_grip': (549, 549, False),
    'parked_spindle': (6770, 6770, False),
    'returning_ankle': (850, 850, False),
    'serial_bilateral': (5051, 5051, False),
    'serial_cable': (9268, 9268, False),
    'serial_impact_inertia': (6641, 6641, False),
    'serial_place': (7213, 7213, False),
    'serial_switch_soak': (1383, 1383, False),
    'settling_ankle': (556, 556, False),
    'support_reacquisition': (1290, 1290, False),
    'traction_course': (3456, 3456, False),
}


def cli_execution_order(roots, case_workers):
    if type(case_workers) is not int or not 1 <= case_workers <= 4:
        raise ValueError("invalid CLI priority case-worker bound")
    def key(path):
        target = roots[path]["target"]
        total, maximum, isolated = CLI_ROOT_WEIGHTS.get(target["name"], (0, 0, False))
        score = (max(maximum, (total + case_workers - 1) // case_workers) if isolated else maximum)
        if target["kind"] != ["example"]:
            score = 0
        return -score, path
    return sorted(roots, key=key)


# Completed local 80e84188 primary-root timings, in centiseconds. Source paths
# distinguish identically named tests in different packages; these only order work.
PRIMARY_ROOT_WEIGHTS = {
    "crates/gz-sim-scene/tests/force_aware.rs": 12006,
    "crates/gz-sim-scene/tests/walk_heading.rs": 9689,
    "crates/gz-sim-scene/tests/two_finger_load.rs": 6055,
    "crates/gz-sim-scene/tests/oblique_support.rs": 3570,
}


# Accepted v2.4.0 5a096583, hosted run 51477157577/1: maximum of the exact
# unit's headless/core-renderer/companion libtest times, in centiseconds.
# Retain the 31 units observed at >=120s. These static scheduling estimates
# change ownership only, never workload, qualification bounds or runtime history.
# Source and original artifact provenance: docs/R33_VERIFICATION_TIMING.md.
CI_UNIT_COSTS = {
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals'): 68209,
    ('crates/gz-sim-cli/examples/walking_robot.rs', None, 'tests::three_strides_reset_replay_and_rejection_of_corrupted_measurements'): 43506,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'sheet_setdown::impact_clock::tests::fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison'): 36822,
    ('crates/gz-sim-scene/tests/force_aware.rs', None, None): 30689,
    ('crates/gz-sim-cli/examples/serial_cable.rs', None, None): 30027,
    ('crates/gz-sim-scene/tests/walk_heading.rs', None, None): 29405,
    ('crates/gz-sim-scene/tests/two_finger_load.rs', None, None): 27208,
    ('crates/gz-sim-cli/examples/parked_spindle.rs', None, None): 26648,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'fold_pull::recovery::tests::invalid_mesh_and_failed_archive_storage_propagate_through_the_pair'): 25871,
    ('crates/gz-sim-cli/examples/serial_impact_inertia.rs', None, None): 24345,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks'): 23115,
    ('crates/gz-sim-cli/examples/humanoid_terrain.rs', None, None): 22641,
    ('crates/gz-sim-cli/examples/serial_transfer.rs', None, 'adaptive::tests::light_wake_loaded_reset_repeats_the_motion_and_every_observed_impulse'): 22558,
    ('crates/gz-sim-cli/examples/serial_transfer.rs', None, 'carry::tests::convergence_tests::a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset'): 22273,
    ('crates/gz-sim-cli/examples/serial_place.rs', None, None): 21444,
    ('crates/gz-sim-scene/examples/garment_grasp.rs', None, None): 20468,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'sheet_setdown::edge::tests::an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls'): 20444,
    ('crates/gz-sim-cli/examples/humanoid_stand.rs', None, None): 19286,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks'): 19239,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'tests::delayed_recontact_replays_and_corrupt_measurements_fail_closed'): 19097,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'sheet_setdown::tests::the_same_receiver_can_drop_before_or_after_the_fingers_unload'): 19024,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'coverage_tests::long_support_tests::four_remaining_placements_preserve_both_feet_through_the_last_transfer'): 15806,
    ('crates/gz-sim-cli/examples/local_robot_foundations.rs', None, 'cloth_course::tests::unresolved_compliant_fold_leaves_no_partial_replay'): 14699,
    ('crates/gz-sim-cli/examples/serial_transfer.rs', None, 'payload::tests::light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports'): 14656,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'coverage_tests::measured_right_foot_rebound_changes_only_the_following_left_transfer'): 14560,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'coverage_tests::partial_left_return_takes_weight_sooner_with_less_sliding_on_both_feet'): 14428,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'coverage_tests::long_support_tests::three_remaining_placements_take_weight_earlier_without_harder_later_landings'): 14139,
    ('crates/gz-sim-cli/examples/traction_course.rs', None, None): 13412,
    ('crates/gz-sim-cli/examples/terrain_walk.rs', None, 'coverage_tests::two_remaining_placements_take_weight_sooner_and_preserve_the_next_two_landings'): 13396,
    ('crates/gz-sim-server/src/lib.rs', None, None): 12698,
    ('crates/gz-sim-cli/examples/serial_transfer.rs', None, 'adaptive::tests::missing_feedback_at_a_stage_boundary_never_starts_the_next_motion'): 12590,
}
CI_UNKNOWN_UNIT_COST = 100
# One hundred seconds per group, five minutes of estimated work in total,
# leaves modest capacity for shard zero's unchanged auxiliary qualifications.
CI_AUXILIARY_RESERVE = 10000
# Stagger the independently assigned groups without moving shard zero's
# auxiliary work or changing any group's cost ordering and load calculation.
CI_GROUP_OWNER_MAP = {
    "cli": (0, 1, 2, 3),
    "primary": (0, 2, 3, 1),
    "scene": (0, 3, 1, 2),
}


def execution_unit_cost(unit):
    """Estimate only canonical package/target units; unmeasured work still runs."""
    identity = unit["identity"]
    source = identity["source"]
    parts = source.split("/")
    if len(parts) != 4 or parts[0] != "crates":
        return CI_UNKNOWN_UNIT_COST
    crate = parts[1]; package = "/".join(parts[:2])
    if (identity["manifest"] != package + "/Cargo.toml"
            or re.fullmatch(r"path\+\$SOURCE/" + re.escape(package)
                            + r"#[0-9]+\.[0-9]+\.[0-9]+(?:[-+][0-9A-Za-z.+-]+)?", identity["package"]) is None):
        return CI_UNKNOWN_UNIT_COST
    if parts[2] == "examples" and crate in ("gz-sim-cli", "gz-sim-scene"):
        group, kind, target = ("cli" if crate == "gz-sim-cli" else "scene"), ["example"], Path(source).stem
    elif parts[2] == "tests":
        group, kind, target = "primary", ["test"], Path(source).stem
    elif parts[2:] == ["src", "lib.rs"]:
        group, kind, target = "primary", ["lib"], crate.replace("-", "_")
    else:
        return CI_UNKNOWN_UNIT_COST
    if (identity["group"] != group or identity["kind"] != kind or identity["target"] != target
            or not source.endswith(".rs")):
        return CI_UNKNOWN_UNIT_COST
    key = source, identity["module"], identity["case"]
    if key in CI_UNIT_COSTS:
        return CI_UNIT_COSTS[key]
    if identity["module"] is None and identity["case"] is None:
        if group == "cli":
            total, maximum, isolated = CLI_ROOT_WEIGHTS.get(target, (0, 0, False))
            return max(CI_UNKNOWN_UNIT_COST, total if isolated else maximum)
        if group == "primary":
            return max(CI_UNKNOWN_UNIT_COST, PRIMARY_ROOT_WEIGHTS.get(source, 0))
    return CI_UNKNOWN_UNIT_COST


def assign_execution_unit_owners(roster):
    """Assign by longest estimated work, then stagger the complete group's labels."""
    if (len(roster) > 1024 or len({unit["id"] for unit in roster}) != len(roster)
            or len({unit["identity"]["group"] for unit in roster}) > 1):
        raise ValueError("CI cost assignment requires one complete unique group roster")
    if not roster:
        return []
    group = roster[0]["identity"]["group"]
    if group not in CI_GROUP_OWNER_MAP:
        raise ValueError("CI cost assignment requires a supported execution group")
    owner_map = CI_GROUP_OWNER_MAP[group]
    loads = [CI_AUXILIARY_RESERVE, 0, 0, 0]
    costs = {unit["id"]: execution_unit_cost(unit) for unit in roster}
    if any(type(cost) is not int or cost <= 0 for cost in costs.values()):
        raise ValueError("CI execution cost must be a positive integer")
    owners = {}
    for unit in sorted(roster, key=lambda row: (-costs[row["id"]], row["id"])):
        owner = min(range(CI_SHARD_COUNT), key=lambda index: (loads[index], index))
        owners[unit["id"]] = owner
        loads[owner] += costs[unit["id"]]
    return [dict(unit, owner=owner_map[owners[unit["id"]]]) for unit in roster]


def primary_execution_order(roots):
    def key(path):
        source = Path(roots[path]["target"]["src_path"])
        if not source.is_relative_to(ROOT):
            raise ValueError("primary runtime Source escaped the checkout")
        return -PRIMARY_ROOT_WEIGHTS.get(source.relative_to(ROOT).as_posix(), 0), path
    return sorted(roots, key=key)


def cli_zero_test_harness(stdout):
    """Only the complete canonical unfiltered zero-test runtime may lack RAW."""
    lines = [line for line in stdout.splitlines() if line.strip()]
    return (len(lines) == 2 and lines[0] == "running 0 tests"
            and re.fullmatch(r"test result: ok\. 0 passed; 0 failed; 0 ignored; 0 measured; "
                             r"0 filtered out; finished in [0-9]+(?:\.[0-9]+)?s", lines[1]) is not None)


def cli_check_runtime_counters(result, raw, prefix):
    if result.returncode == 0:
        counters = list(raw.glob(prefix + "*.profraw"))
        if any(path.stat().st_size for path in counters):
            return
        # Existing but empty files are malformed evidence, not an absence.
        if not counters and cli_zero_test_harness(result.stdout):
            return
        raise ValueError("selected CLI runtime executable emitted no counters")


def prepared_cli_execution(item, prepared, directory, env, runner, plan, plan_path):
    """Discover Cargo's actual context, then execute each immutable root once."""
    group = item["name"]
    with TEST_GROUP_PLAN_LOCK:
        # Keep the caller's live item for its owning group and worker lock, but
        # never expose it to a sibling's progress serializer.
        matches = [index for index, row in enumerate(plan) if row is item]
        if len(matches) != 1:
            raise ValueError("prepared test-group has no unique live owner")
        plan[matches[0]] = copy.deepcopy(item)
    shard = ci_execution_shard()
    if group not in ("cli", "primary") and not (group == "scene" and shard is not None):
        raise ValueError("unsupported prepared execution group")
    manifest = ROOT / "crates/gz-sim-cli/Cargo.toml"
    roots = {row["executable"]: row for row in prepared if row["profile"]["test"] and row.get("executable")
             and row["executable"] in item["test_executables"]}
    if (set(roots) != set(item["test_executables"]) or len(roots) != len(item["test_executables"]) or not roots or len(roots) > 1024
            or (group == "cli" and (len({row["package_id"] for row in roots.values()}) != 1
                or any(row["manifest_path"] != str(manifest) or row["target"]["kind"] not in (["example"], ["test"])
                       for row in roots.values())))):
        raise ValueError("prepared CLI roots have missing, mixed or unsupported owners")
    owners = {}
    for row in roots.values():
        owner = Path(row["manifest_path"])
        if (not owner.is_absolute() or owner.resolve() != owner or not owner.is_relative_to(ROOT)
                or not owner.is_file() or owner.name != "Cargo.toml"
                or row["target"]["kind"] not in (["lib"], ["proc-macro"], ["bin"], ["example"], ["test"], ["bench"])
                or owners.setdefault(row["package_id"], str(owner)) != str(owner)):
            raise ValueError("prepared runtime package identity or manifest differs")
    if len(owners) > 1024:
        raise ValueError("prepared CLI roots have missing, mixed or unsupported owners")
    runner = Path(runner)
    if (runner != directory / "coverage-test-runner" or runner.resolve() != runner
            or runner.is_symlink() or not runner.is_file() or not runner.stat().st_mode & 0o111):
        raise ValueError("prepared CLI runner is not the current owned compiled runner")
    target = Path(env["CARGO_TARGET_DIR"])
    raw = Path(env["LLVM_PROFILE_FILE"])
    if raw.parent != directory / "raw" or raw.parent.resolve() != raw.parent:
        raise ValueError("prepared CLI runtime RAW directory differs")
    for executable in roots:
        path = Path(executable)
        if path.resolve() != path or path.is_symlink() or not path.is_file() or not path.is_relative_to(target):
            raise ValueError("prepared CLI executable escaped its compiler target")
    available = os.cpu_count() or 1
    if hasattr(os, "sched_getaffinity"):
        available = min(available, len(os.sched_getaffinity(0)))
    request = int(env.get("GZ_COVERAGE_CASE_WORKERS", env.get("RUST_TEST_THREADS", str(max(1, available // 2)))))
    if request <= 0:
        raise ValueError("invalid CLI case-worker request")
    shared_cases = (group == "cli" and (available <= 4 or shard is not None)
                    and any(cli_case_family(executable, record, target) for executable, record in roots.items()))
    cases = 1 if shared_cases or group == "primary" or shard is not None else min(request, 4, max(1, available // 2))
    if cases <= 0:
        raise ValueError("invalid primary libtest worker request")
    # A CLI parent may itself own several case processes. Leave capacity for
    # pressure, primary and scene groups instead of multiplying four CPU slots
    # into four parents each with multiple runnable children.
    workers = min(2 if available <= 4 else 4, max(1, available // cases), len(roots))
    if shard is not None:
        workers = min(4, available, len(roots))
    logical = item["command"]
    boundary = logical.index("--") if "--" in logical else len(logical)
    args = logical[boundary + 1:] if boundary < len(logical) else []
    command = [*logical[:boundary], "--", *args, "--list"]
    parent = Path(os.environ.get("TMPDIR", tempfile.gettempdir()))
    protected = [ROOT / "artifacts", ROOT / "target", target, directory]
    protected.extend(Path(values["GZ_VERIFY_BUILD_CACHE"]) for values in (env, os.environ)
                     if values.get("GZ_VERIFY_BUILD_CACHE"))
    # TMPDIR may be an ancestor of an exported tree. Only containment INSIDE a
    # retained output/compiler cache is forbidden; fresh siblings remain valid.
    if (not parent.is_absolute() or parent.resolve() != parent or not parent.is_dir()
            or any(part in {"artifacts", "coverage", "verification"} for part in parent.parts)
            or any(parent.is_relative_to(path.resolve()) for path in protected)):
        raise ValueError("private Cargo contexts require TMPDIR outside retained output and compiler caches")
    ordered = cli_execution_order(roots, cases) if group == "cli" else primary_execution_order(roots)
    runner_sha = hashlib.sha256(runner.read_bytes()).hexdigest()
    item.update(execution_kind="prepared-binaries", logical_command=list(logical), command=command,
                runner=dict(path=str(runner), sha256=runner_sha), binary_workers=workers,
                case_workers_per_binary=cases, executions=[], discovery_raw={},
                private_context_bytes_retained=False, private_environment_independently_rehashed=False)
    discovery = directory / f"{group}-discovery-raw"; discovery.mkdir()
    private = Path(tempfile.mkdtemp(prefix=f"gz-{group}-context-", dir=parent))
    original_directory = private.lstat()
    directory_identity = (original_directory.st_dev, original_directory.st_ino, original_directory.st_uid, original_directory.st_mode)
    if (original_directory.st_uid != os.getuid() or stat.S_IMODE(original_directory.st_mode) != 0o700
            or private.resolve() != private or any(private.is_relative_to(path.resolve()) for path in protected)):
        raise ValueError("private Cargo context directory ownership or separation differs")
    failure = None
    budget_lock = threading.Lock()
    captured_sizes = {"stdout": 0, "stderr": 0}
    def channel_budget(channel, requested):
        with budget_lock:
            allowed = min(requested, 64 * 1024**2 - captured_sizes[channel])
            captured_sizes[channel] += allowed
            return allowed
    try:
        selected = dict(env, **{CLI_CONTEXT_ENV: str(private)}, LLVM_PROFILE_FILE=str(discovery / raw.name))
        preparation = profile_process.run(command, cwd=ROOT, env=selected, directory=directory, label=f"tests-{group}-discovery", channel_budget=channel_budget)
        item["preparation"] = dict(purpose="cargo-runtime-context-and-test-list-only", returncode=preparation.returncode,
            stdout=f"tests-{group}-discovery.stdout", stderr=f"tests-{group}-discovery.stderr",
            stdout_sha256=hashlib.sha256((directory / f"tests-{group}-discovery.stdout").read_bytes()).hexdigest(),
            stderr_sha256=hashlib.sha256((directory / f"tests-{group}-discovery.stderr").read_bytes()).hexdigest())
        write_test_group_plan(plan_path, plan, item=item)
        if preparation.returncode:
            return subprocess.CompletedProcess(logical, preparation.returncode, "", "")
        discovered = cargo_build_rows(preparation.stdout)
        identity = lambda row: json.dumps({key: value for key, value in row.items() if key != "fresh"}, sort_keys=True)
        expected = {identity(row) for row in prepared}
        actual = {identity(row) for row in discovered}
        selected_roots = sorted(row["executable"] for row in discovered
                                if row["profile"]["test"] and row.get("executable"))
        if (selected_roots != sorted(roots) or len(actual) != len(discovered) or not actual <= expected):
            raise ValueError("CLI discovery changed the prepared Cargo graph before runtime")
        binaries = {identity: {} for identity in owners}
        for row in discovered:
            if (row["target"]["kind"] == ["bin"] and row["profile"]["test"] is False and row["package_id"] in owners
                    and row["manifest_path"] == owners[row["package_id"]]):
                binary_paths = binaries[row["package_id"]]
                name = row["target"]["name"]
                if name in binary_paths or not isinstance(row.get("executable"), str):
                    raise ValueError("duplicate or missing CLI package binary artifact")
                binary_paths[name] = row["executable"]
        records = sorted(private.iterdir())
        if (len(records) != len(roots) or sum(p.lstat().st_size for p in records) > 128 * 1024**2
                or any(not re.fullmatch(r"context-[0-9]+\.json", p.name) for p in records)):
            raise ValueError("Cargo discovery context roster or total byte bound differs")
        contexts = {}; stamps = {}; context_hashes = {}
        for path in records:
            context, stamp = cli_private_record(path, private)
            argv = context["argv"]
            owner = Path(roots[argv[0]]["manifest_path"]) if argv and argv[0] in roots else None
            if (not argv or argv[0] not in roots or argv[0] in contexts or argv[1:] != [*args, "--list"]
                    or context["cwd"] != str(owner.parent)
                    or context["env"].get("CARGO_MANIFEST_DIR") != str(owner.parent)
                    or context["env"].get("CARGO_MANIFEST_PATH") != str(owner)
                    or context["env"].get(CLI_CONTEXT_ENV) != str(private)):
                raise ValueError("Cargo discovery runtime owner, cwd or argument binding differs")
            contexts[argv[0]] = context; stamps[path] = stamp; context_hashes[argv[0]] = stamp[0]
        if set(contexts) != set(roots):
            raise ValueError("Cargo discovery omitted a selected CLI executable")
        jobs = []; before_hashes = {}; units = []; case_lanes = []
        layout = scene_suite_layout(ROOT) if group == "primary" else {}
        for suite_index, executable in enumerate(ordered):
            suite_source = roots[executable]["target"]["src_path"]
            if suite_source in layout:
                proof = discover_scene_modules(executable, layout[suite_source], contexts[executable], directory,
                                               suite_index, channel_budget)
                proof["source"] = suite_source
                item.setdefault("suite_discovery", {})[executable] = proof
                count = sum(len(card["cases"]) for card in proof["modules"].values())
                units.extend((executable, module, card, count, None) for module, card in sorted(proof["modules"].items()))
            elif shared_cases and cli_case_family(executable, roots[executable], target):
                proof = discover_cli_cases(executable, roots[executable], contexts[executable], directory,
                                           suite_index, channel_budget)
                item.setdefault("case_discovery", {})[executable] = proof
                case_lanes.append([(executable, None, None, None, dict(name=name,
                    ignored=name in proof["ignored"], total_cases=len(proof["cases"])))
                    for name in cli_case_order(proof["cases"])])
            else:
                units.append((executable, None, None, None, None))
        if case_lanes:
            # Original families already used one process per exact case. Admit
            # those actual children directly, so an idle sibling group lends its
            # capacity rather than leaving an opaque parent with one serial lane.
            lanes = [*case_lanes, units]
            units = [lane[index] for index in range(max(map(len, lanes))) for lane in lanes if index < len(lane)]
            cases = 1; workers = min(4, available, len(units))
            item.update(case_execution_policy="shared-command-budget", case_workers_per_binary=cases, binary_workers=workers)
        if len(units) > 1024:
            raise ValueError("prepared logical execution roster exceeds bound")
        roster = []
        if shard is not None:
            item["ci_shard"] = dict(index=shard[0], count=shard[1], provisional=True)
            item["context_roster"] = {executable: dict(package_id=roots[executable]["package_id"],
                manifest_path=roots[executable]["manifest_path"], cwd=context["cwd"], argv=context["argv"],
                captured_context_sha256=context_hashes[executable],
                captured_environment_sha256=cli_environment_digest(context["env"]),
                cargo_environment=cli_safe_environment(context["env"], binaries[roots[executable]["package_id"]]))
                for executable, context in contexts.items()}
            for index, (executable, module, card, total, exact) in enumerate(units):
                unit = execution_unit(group, roots[executable], module, exact["name"] if exact is not None else None)
                roster.append(dict(unit, index=index, executable=executable,
                    logical_module=dict(name=module, **card, suite_cases=total) if module is not None else None,
                    logical_case=exact))
            if len({unit["id"] for unit in roster}) != len(roster):
                raise ValueError("duplicate logical CI execution unit")
            roster = assign_execution_unit_owners(roster)
            item["unit_roster"] = roster
            item["unit_roster_sha256"] = hashlib.sha256(json.dumps(roster, sort_keys=True).encode()).hexdigest()
        for index, (executable, module, module_card, suite_cases, exact_case) in enumerate(units):
            if shard is not None and roster[index]["owner"] != shard[0]:
                continue
            context = contexts[executable]; label = f"tests-{group}-{index:03d}"; prefix = f"{group}-exec-{index:03d}-"
            runtime_env = dict(context["env"]); runtime_env.pop(CLI_CONTEXT_ENV)
            runtime_env["LLVM_PROFILE_FILE"] = str(raw.with_name(prefix + raw.name))
            overrides = dict(LLVM_PROFILE_FILE=runtime_env["LLVM_PROFILE_FILE"])
            if group == "primary" or case_lanes or shard is not None:
                runtime_env["RUST_TEST_THREADS"] = str(cases)
                overrides["RUST_TEST_THREADS"] = str(cases)
            binary_paths = binaries[roots[executable]["package_id"]]
            argv = context["argv"][:-1]
            if module is not None:
                argv = [*argv, module + "::", "--test-threads=1"]
            elif exact_case is not None:
                argv = [executable, "--exact", exact_case["name"], "--test-threads=1", *args]
            invocation = [str(runner), *argv]
            if executable not in before_hashes:
                before_hashes[executable] = hashlib.sha256(Path(executable).read_bytes()).hexdigest()
            item["executions"].append(dict(index=index, label=label, executable=executable,
                package_id=roots[executable]["package_id"], manifest_path=roots[executable]["manifest_path"], cwd=context["cwd"],
                command=invocation, argv=argv, executable_sha256_before=before_hashes[executable],
                executable_sha256_after=None, captured_context_sha256=context_hashes[executable],
                captured_environment_sha256=cli_environment_digest(context["env"]),
                runtime_environment_sha256=cli_environment_digest(runtime_env), cargo_environment=cli_safe_environment(runtime_env, binary_paths),
                environment_overrides=overrides,
                removed_internal_environment=[CLI_CONTEXT_ENV], raw_prefix=prefix,
                stdout=label+".stdout", stderr=label+".stderr", returncode=None, stdout_sha256=None, stderr_sha256=None))
            if shard is not None:
                item["executions"][-1]["unit_id"] = roster[index]["id"]
                item["executions"][-1]["shard_owner"] = shard[0]
            if module is not None:
                item["executions"][-1]["logical_module"] = dict(name=module, **module_card, suite_cases=suite_cases)
            elif exact_case is not None:
                item["executions"][-1]["logical_case"] = exact_case
            jobs.append(dict(command=invocation, cwd=Path(context["cwd"]), env=runtime_env,
                             directory=directory, label=label, channel_budget=channel_budget))
        write_test_group_plan(plan_path, plan, item=item)
        item["discovery_raw"] = {str(path.relative_to(directory)): dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), bytes=path.stat().st_size)
                                 for path in sorted(discovery.glob("*.profraw"))}
        lock = threading.Lock()
        def execute(index):
            result = profile_process.run(**jobs[index])
            row = item["executions"][index]
            with lock:
                for channel in ("stdout", "stderr"):
                    path = directory / row[channel]
                    row[channel+"_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
                row["returncode"] = result.returncode
                row["executable_sha256_after"] = hashlib.sha256(Path(row["executable"]).read_bytes()).hexdigest()
                write_test_group_plan(plan_path, plan, item=item)
            cli_check_runtime_counters(result, raw.parent, row["raw_prefix"])
            if "logical_module" in row:
                check_scene_module_result(result, row["logical_module"], row["logical_module"]["suite_cases"])
            if "logical_case" in row:
                check_cli_case_result(result, row["logical_case"])
            return result
        results = profile_process.run_many([lambda index=index: execute(index) for index in range(len(jobs))], workers=workers)
        for path, stamp in stamps.items():
            _, after = cli_private_record(path, private)
            if after != stamp:
                raise ValueError("private Cargo context changed during actual execution")
        if (hashlib.sha256(runner.read_bytes()).hexdigest() != runner_sha
                or any(row["executable_sha256_after"] != row["executable_sha256_before"] for row in item["executions"])):
            raise ValueError("prepared CLI runner or executable changed")
        write_test_group_plan(plan_path, plan, item=item)
        result = subprocess.CompletedProcess(logical, next((r.returncode for r in results if r.returncode), 0),
                                             "".join(r.stdout for r in results), "".join(r.stderr for r in results))
        result.cargo_preparation_stdout = preparation.stdout
        return result
    except BaseException as error:
        failure = error
        raise
    finally:
        try:
            current = private.lstat()
            if (current.st_dev,current.st_ino,current.st_uid,current.st_mode) != directory_identity:
                raise ValueError("private Cargo context directory identity changed; cleanup refused")
            for path in private.iterdir():
                info = path.lstat()
                if (path.is_symlink() or not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                        or stat.S_IMODE(info.st_mode) != 0o600 or info.st_nlink != 1
                        or not re.fullmatch(r"context-[0-9]+\.json",path.name)):
                    raise ValueError("private Cargo context member changed; cleanup refused")
            shutil.rmtree(private)
        except BaseException as error:
            if failure is None:
                raise
            failure.add_note("private Cargo context cleanup refused: " + repr(error))


def headless_test_execution(command, prepared_output, directory, env, *, profile="headless", runner=None):
    """Run the same prepared target partition for either complete profile."""
    if profile not in ("headless", "renderer") or command.count("--all-targets") != 1:
        raise ValueError("unexpected grouped Cargo target selection")
    boundary = command.index("--") if "--" in command else len(command)
    cargo_args, test_args = command[:boundary], command[boundary:]
    if ((profile == "headless" and test_args)
            or (profile == "renderer" and test_args != ["--", "--nocapture"])):
        raise ValueError("unexpected grouped libtest arguments")
    prepared = cargo_build_rows(prepared_output)
    groups = headless_test_groups(prepared)
    # The exact output filenames bind Cargo's dependency fingerprints. Verify
    # all library/build and execution records, allowing only Cargo's fresh bit
    # to vary between preparation and execution.
    def identity(row):
        return json.dumps({k: v for k, v in row.items() if k != "fresh"}, sort_keys=True)

    expected = {identity(row) for row in prepared}
    if len(expected) != len(prepared):
        raise ValueError("duplicate prepared Cargo artifact")
    seen = set()
    actual_records = {}
    results = []
    plan = []
    for group, selectors, roots in groups:
        args = [arg for arg in cargo_args if arg != "--all-targets"] + selectors + test_args
        plan.append({"name": group, "command": args, "test_executables": roots})
    plan_path = directory / f"{profile}-test-groups.json"
    write_test_group_plan(plan_path, plan)
    def execute(item):
        if (item["name"] in ("cli", "primary") or ci_execution_shard() is not None) and runner is not None:
            try:
                return prepared_cli_execution(item, prepared, directory, env, runner, plan, plan_path)
            finally:
                # Preserve original runtime bytes even when a guard interrupts a
                # partially completed batch. Discovery is never a test result.
                for channel in ("stdout", "stderr"):
                    with (directory / ("tests-" + item["name"] + "." + channel)).open("wb") as output:
                        for row in item.get("executions", []):
                            source = directory / row[channel]
                            if source.is_file() and not source.is_symlink():
                                with source.open("rb") as stream:
                                    shutil.copyfileobj(stream, output)
        return profile_process.run(item["command"], cwd=ROOT, env=dict(env), directory=directory,
                                   label="tests-" + item["name"])
    results = profile_process.run_many([lambda item=item: execute(item) for item in plan], workers=3)
    for item, result in zip(plan, results):
        if result.returncode:
            # --no-fail-fast applies across these Cargo commands as well.
            continue
        rows = cargo_build_rows(getattr(result, "cargo_preparation_stdout", result.stdout))
        roots = sorted(row["executable"] for row in rows if row["profile"]["test"] and row.get("executable"))
        actual = {identity(row) for row in rows}
        if (roots != item["test_executables"] or len(actual) != len(rows)
                or not actual <= expected):
            raise ValueError(f"{profile} group {item['name']} changed the prepared Cargo graph")
        seen.update(actual)
        for row in rows:
            actual_records.setdefault(identity(row), row)
    status = next((result.returncode for result in results if result.returncode), 0)
    if not status and seen != expected:
        raise ValueError(f"{profile} test groups omitted prepared Cargo artifacts")
    result = subprocess.CompletedProcess(command, status, "".join(r.stdout for r in results),
                                         "".join(r.stderr for r in results))
    # Raw channels remain unchanged. Only this validated compiler-record view
    # removes identical records repeated by separate Cargo groups.
    result.cargo_stdout = ("\n".join(json.dumps(actual_records[key], sort_keys=True)
                                    for key in sorted(actual_records)) if not status else "")
    (directory / "tests.stdout").write_text(result.stdout)
    (directory / "tests.stderr").write_text(result.stderr)
    return result


def qualify_profile_workloads(name, crates, command, directory, env, artifacts, library_builds, *, pressure_external=False):
    def courses():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            return local_scene_courses.qualify(ROOT, directory, env, command, artifacts, name)
        return []

    module_proof = check_gpu_module_dependencies(name, library_builds, Path(env["CARGO_TARGET_DIR"]))
    if module_proof:
        (directory / "gpu-module-ownership.json").write_text(json.dumps(module_proof, indent=2) + "\n")

    def qualifications():
        raw_dir = directory / "raw"
        if name == "renderer" and "gz-physics-gpu" in crates:
            source = ROOT / "crates/gz-physics-gpu/tests/hardware_qualification.rs"
            harnesses = {Path(a["executable"]) for a in artifacts
                         if a["profile"]["test"] and Path(a["target"]["src_path"]) == source}
            target_root = Path(env["CARGO_TARGET_DIR"]).resolve()
            if len(harnesses) != 1:
                raise ValueError("missing or ambiguous renderer hardware qualification harness")
            harness = harnesses.pop()
            if harness.is_symlink() or not harness.is_file() or not harness.resolve().is_relative_to(target_root):
                raise ValueError("renderer hardware qualification harness is outside the owned target")
            profiles = ["software", "hardware"] if env.get("GZ_GPU_ADAPTER") else ["software"]
            for profile in profiles:
                label = f"gpu-{profile}"
                (directory / f"{label}-artifacts.json").write_text(json.dumps(artifacts))
                raw_pattern = Path(env["LLVM_PROFILE_FILE"])
                selected = dict(env, GZ_GPU_PROFILE_EVIDENCE=str(directory),
                                LLVM_PROFILE_FILE=str(raw_pattern.with_name(label + "-" + raw_pattern.name)))
                result = profile_process.run([str(harness), "--ignored", "--exact", f"selected_{profile}_physics"],
                                             cwd=ROOT, env=selected, directory=directory, label=label + "-qualification")
                if (result.returncode or not (directory / f"{label}.json").is_file()
                        or not any(path.stat().st_size for path in raw_dir.glob(label + "-*.profraw"))):
                    raise ValueError(f"{label} qualification failed: {result.stdout}{result.stderr}")
                local_release_scope.check_gpu_roster(ROOT, json.loads((directory / f"{label}.json").read_text()))
        return module_proof

    def pressure():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys() and not pressure_external:
            local_release_scope.pressure_cases(ROOT, directory, env, artifacts)

    def registered():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            local_release_scope.registered_cases(ROOT, directory, env, artifacts, name)

    _pressure, proof, examples, _registered = profile_process.run_many(
        [pressure, qualifications, courses, registered], workers=4)
    return examples, proof


def pressure_artifact(output, target):
    rows = [row for row in cargo_build_rows(output) if row.get("profile", {}).get("test") is True
            and row.get("target", {}).get("kind") == ["example"]
            and row["target"].get("src_path") == str(ROOT / local_release_scope.SERIAL)]
    if len(rows) != 1:
        raise ValueError("missing or duplicate prepared pressure artifact")
    row = rows[0]
    path = Path(row["executable"])
    info = path.lstat()
    if (path.resolve() != path or not path.is_relative_to(Path(target).resolve())
            or not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
            or info.st_mode & 0o022 or not info.st_mode & 0o100
            or not 0 < info.st_size <= 512*1024**2 or str(path) not in row["filenames"]
            or row["profile"].get("opt_level") != "1"
            or row["profile"].get("debug_assertions") is not True
            or row["profile"].get("overflow_checks") is not True):
        raise ValueError("unsafe prepared pressure artifact or profile")
    return row


def prepare_early_pressure(command, directory, env, name):
    if command[:2] != ["cargo", "test"] or command.count("--all-targets") != 1 or "--" in command:
        raise ValueError("unexpected early pressure Cargo selection")
    selected = [arg for arg in command if arg != "--all-targets"]
    selected += ["--example", "serial_transfer", "--no-run", "--message-format=json"]
    result = profile_process.run(selected, cwd=ROOT, env=env, directory=directory,
                                 label=name + "-pressure-build")
    result.check_returncode()
    records = [json.loads(line) for line in result.stdout.splitlines() if line.startswith("{")]
    if not records or records[-1] != {"reason": "build-finished", "success": True}:
        raise ValueError("early pressure preparation did not complete")
    row = pressure_artifact(result.stdout, env["CARGO_TARGET_DIR"])
    source = Path(row["executable"]); before = source.lstat()
    identity = lambda value: (value.st_dev, value.st_ino, value.st_uid, value.st_mode,
                              value.st_nlink, value.st_size, value.st_mtime_ns, value.st_ctime_ns)
    prepared = directory / "pressure-prepared"
    digest = hashlib.sha256(); total = 0
    with os.fdopen(os.open(source, os.O_RDONLY | os.O_NOFOLLOW), "rb") as original:
        if identity(os.fstat(original.fileno())) != identity(before):
            raise ValueError("pressure executable descriptor changed")
        with os.fdopen(os.open(prepared, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o500), "wb") as copy:
            while chunk := original.read(1024**2):
                profile_process.remaining_budget(env, 10)
                total += len(chunk)
                if total > 512*1024**2:
                    raise ValueError("early pressure copy exceeds bound")
                digest.update(chunk); copy.write(chunk)
        if (total != before.st_size or identity(os.fstat(original.fileno())) != identity(before)
                or identity(source.lstat()) != identity(before)):
            raise ValueError("pressure executable changed during copy")
    return {"command": selected, "artifact": row, "prepared": str(prepared),
            "sha256": digest.hexdigest(), "bytes": total,
            "stdout": name + "-pressure-build.stdout", "stderr": name + "-pressure-build.stderr",
            "stdout_sha256": hashlib.sha256(result.stdout.encode()).hexdigest(),
            "stderr_sha256": hashlib.sha256(result.stderr.encode()).hexdigest()}


def validate_early_pressure(early, artifacts, directory):
    prepared = Path(early["prepared"]); info = prepared.lstat()
    if (prepared != directory / "pressure-prepared" or prepared.resolve() != prepared
            or not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_nlink != 1
            or stat.S_IMODE(info.st_mode) != 0o500 or info.st_size != early["bytes"]
            or not 0 < info.st_size <= 512*1024**2):
        raise ValueError("early and full pressure Cargo artifacts differ: unsafe prepared copy")
    selected = pressure_artifact("\n".join(json.dumps(row) for row in artifacts),
                                 Path(early["artifact"]["executable"]).parent.parent)
    identity = lambda row: {key: value for key, value in row.items() if key != "fresh"}
    if (identity(selected) != identity(early["artifact"])
            or hashlib.sha256(Path(selected["executable"]).read_bytes()).hexdigest() != early["sha256"]
            or hashlib.sha256(Path(early["prepared"]).read_bytes()).hexdigest() != early["sha256"]):
        raise ValueError("early and full pressure Cargo artifacts differ")
    receipt = json.loads((directory / "local-pressure.json").read_text())
    local_release_scope.check_pressure_receipt(directory, receipt)
    if (receipt["target_sha256"] != early["sha256"]
            or any(row["command"][0] != early["prepared"] for row in receipt["processes"])):
        raise ValueError("early pressure execution differs from the prepared copy")
    (directory / "early-pressure.json").write_text(json.dumps(early, indent=2) + "\n")


@contextmanager
def pressure_compiler_allocation(env, directory):
    """Share four existing CPU slots through Cargo's native FIFO jobserver."""
    build_env = dict(env, CARGO_BUILD_JOBS=str(min(int(env["CARGO_BUILD_JOBS"]), available_processors()-2)))
    if available_processors() != 4 or env["CARGO_BUILD_JOBS"] != "4":
        yield build_env, None
        return
    if any(env.get(name) for name in ("CARGO_MAKEFLAGS", "MAKEFLAGS", "MFLAGS")):
        raise ValueError("foreign Cargo jobserver context refused")
    profile_process.remaining_budget(env, 10)
    directory_info = directory.lstat()
    if (directory.resolve() != directory or not stat.S_ISDIR(directory_info.st_mode)
            or directory_info.st_uid != os.getuid() or directory_info.st_mode & 0o022):
        raise ValueError("unsafe Cargo jobserver parent")
    private = Path(tempfile.mkdtemp(prefix="cargo-cpu-", dir=directory)).resolve()
    owner = private.lstat()
    fifo = private / "tokens"
    descriptor = None; pin = None; failure = None
    identity = lambda value: (value.st_dev, value.st_ino, value.st_uid, value.st_mode, value.st_nlink)
    try:
        if not re.fullmatch(r"/[A-Za-z0-9_./-]+", str(fifo)):
            raise ValueError("Cargo jobserver path cannot be represented safely")
        os.mkfifo(fifo, 0o600)
        pin = fifo.lstat()
        if (not stat.S_ISFIFO(pin.st_mode) or pin.st_uid != os.getuid()
                or pin.st_nlink != 1 or stat.S_IMODE(pin.st_mode) != 0o600):
            raise ValueError("unsafe Cargo jobserver FIFO")
        descriptor = os.open(fifo, os.O_RDWR | os.O_NONBLOCK | os.O_NOFOLLOW)
        if identity(os.fstat(descriptor)) != identity(pin):
            raise ValueError("Cargo jobserver descriptor differs")
        # Cargo owns one implicit slot. Three tokens provide the remaining slots;
        # two are leased to the complete two-worker pressure batch before Cargo starts.
        if os.write(descriptor, b"+++") != 3 or os.read(descriptor, 2) != b"++":
            raise ValueError("Cargo jobserver allocation failed")
        released = set(); lock = threading.Lock()
        def reaped(index):
            with lock:
                if type(index) is not int or not 0 <= index < 2 or index in released:
                    raise ValueError("invalid or repeated pressure token release")
                profile_process.remaining_budget(env, 10)
                if identity(fifo.lstat()) != identity(pin) or identity(os.fstat(descriptor)) != identity(pin):
                    raise ValueError("Cargo jobserver identity changed")
                if os.write(descriptor, b"+") != 1:
                    raise ValueError("Cargo jobserver token return failed")
                released.add(index)
        build_env.pop("CARGO_BUILD_JOBS")
        build_env["CARGO_MAKEFLAGS"] = "-j --jobserver-auth=fifo:" + str(fifo)
        yield build_env, reaped
        if released != {0, 1} or len(os.read(descriptor, 4)) != 3:
            raise ValueError("Cargo jobserver leases were not fully retired")
    except BaseException as error:
        failure = error
        raise
    finally:
        try:
            if identity(private.lstat()) != identity(owner):
                raise ValueError("Cargo jobserver directory changed; cleanup refused")
            if pin is not None:
                with os.scandir(private) as entries:
                    names = []
                    for entry in entries:
                        names.append(entry.name)
                        if len(names) == 2:
                            break
                if identity(fifo.lstat()) != identity(pin) or names != [fifo.name]:
                    raise ValueError("Cargo jobserver path changed; cleanup refused")
                if descriptor is not None and identity(os.fstat(descriptor)) != identity(pin):
                    raise ValueError("Cargo jobserver descriptor changed; cleanup refused")
                fifo.unlink()
            private.rmdir()
        except BaseException as error:
            if failure is None:
                raise
            failure.add_note("Cargo jobserver cleanup refused: " + repr(error))
        finally:
            if descriptor is not None:
                os.close(descriptor)



SHARD_OBJECT_LIMIT = 1500
SHARD_OBJECT_BYTES = 16 * 1024**3
SHARD_ARCHIVE_BYTES = 8 * 1024**3



# Observational markers in the existing guardian stdout, never qualification data.
CI_TIMING_STAGES = frozenset((
    "shard_authentication", "execution_graph_validation", "selected_object_decode",
    "object_archive_authentication", "object_stream_decode",
    "decoded_object_validation", "raw_merge", "json_export", "lcov_export",
    "production_audit", "strict_coverage_validation", "object_evidence_hashing",
))


@contextmanager
def ci_stage_timing(stage, *, profile=None, selected_owners=None, enabled=True):
    if not enabled:
        yield
        return
    if (stage not in CI_TIMING_STAGES or profile not in (None, "headless", "renderer")
            or (selected_owners is not None and
                (type(selected_owners) is not int or not 1 <= selected_owners <= CI_SHARD_COUNT))):
        raise ValueError("invalid fixed CI timing label")
    try:
        started = time.monotonic()
    except Exception:
        started = None
    returned = False
    try:
        yield
        returned = True
    finally:
        # Timing is best-effort observation. A faulty clock or log stream must
        # never replace the operation's return value or original exception.
        try:
            finished = time.monotonic()
            if (type(started) in (int, float) and type(finished) in (int, float)
                    and 0 <= finished-started < float("inf")):
                record = dict(stage=stage, elapsed_seconds=finished-started,
                              outcome="returned" if returned else "raised")
                if profile is not None:
                    record["profile"] = profile
                if selected_owners is not None:
                    record["selected_owners"] = selected_owners
                print("GZ_CI_STAGE_TIMING " + json.dumps(record, separators=(",", ":")), flush=True)
        except Exception:
            pass


def ci_object_guard(path):
    profile_process.check_budget(os.environ,10)
    if shutil.disk_usage(Path(path).parent).free < 8*1024**3:
        raise ValueError("CI object transport SSD floor exhausted")
    available=int(next(line.split()[1]for line in Path("/proc/meminfo").read_text().splitlines()if line.startswith("MemAvailable:")))*1024
    if available < 2*1024**3:
        raise ValueError("CI object transport memory floor exhausted")

def shard_object_card(path):
    path = Path(path); before = path.lstat()
    if (path.resolve() != path or not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid()
            or before.st_nlink < 1 or not 0 < before.st_size <= 512 * 1024**2):
        raise ValueError("unsafe CI compiler object")
    digest = hashlib.sha256()
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), "rb") as stream:
        if ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before) or stream.read(4) != b"\x7fELF":
            raise ValueError("CI compiler object is not its original ELF")
        stream.seek(0)
        for block in iter(lambda: stream.read(1024**2), b""):
            digest.update(block); ci_object_guard(path)
        if ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before):
            raise ValueError("CI compiler object changed")
    if ci_file_identity(path.lstat()) != ci_file_identity(before):
        raise ValueError("CI compiler object path changed")
    return dict(path=str(path), sha256=digest.hexdigest(), bytes=before.st_size)



@contextmanager
def ci_object_directory(prefix):
    directory=Path(tempfile.mkdtemp(prefix=prefix)).resolve();owner=ci_file_identity(directory.lstat());failure=None
    try:
        yield directory
    except BaseException as error:
        failure=error;raise
    finally:
        try:
            if ci_file_identity(directory.lstat())[:6]!=owner[:6]or directory.is_symlink():
                raise ValueError("CI object workspace identity changed; cleanup refused")
            if failure is not None and (getattr(failure,"preserve_profile_workspace",None)==directory
                    or directory in getattr(failure,"preserve_profile_workspaces", ())):
                raise ValueError("CI binary consumer still owns workspace; cleanup refused")
            paths=list(directory.iterdir())
            if len(paths)>SHARD_OBJECT_LIMIT+8:raise ValueError("CI object workspace member bound exceeded")
            for path in paths:
                info=path.lstat()
                if (path.is_symlink()or not stat.S_ISREG(info.st_mode)or info.st_uid!=os.getuid()or info.st_nlink!=1
                        or re.fullmatch(r'(object-[0-9]{4}\.elf|members\.txt|objects\.tar|object-expand\.(stdout|stderr))',path.name)is None):
                    raise ValueError("CI object workspace member changed; cleanup refused")
            for path in paths:path.unlink()
            directory.rmdir()
        except BaseException as error:
            if failure is None:raise
            failure.add_note("CI object cleanup refused: "+repr(error))


def ci_stream_digest(path):
    digest=hashlib.sha256()
    with Path(path).open("rb")as stream:
        for block in iter(lambda:stream.read(1024**2),b""):
            digest.update(block);ci_object_guard(path)
    return digest.hexdigest()

def bundle_shard_objects(directory, cards):
    if len(cards) > SHARD_OBJECT_LIMIT or sum(card["bytes"] for card in cards) > SHARD_OBJECT_BYTES:
        raise ValueError("CI object transport bound exceeded")
    archive_limit=min(SHARD_ARCHIVE_BYTES,sum(card["bytes"]for card in cards)+8*1024**2)
    if shutil.disk_usage(directory).free < sum(card["bytes"]for card in cards)+archive_limit+8*1024**3:
        raise ValueError("CI object staging initial SSD allocation is insufficient")
    archive = directory / "objects.tar.zst"
    if archive.exists() or os.environ.get("TAR_OPTIONS"):
        raise ValueError("fresh unmodified native object archive required")
    with ci_object_directory("gz-ci-objects-") as stage:
        manifest = []
        for index, card in enumerate(cards):
            name = f"object-{index:04d}.elf"; target = stage / name
            if shard_object_card(card["path"]) != card:
                raise ValueError("CI object changed before transport")
            with Path(card["path"]).open("rb") as source, target.open("xb") as destination:
                for block in iter(lambda:source.read(1024**2),b""):
                    destination.write(block);ci_object_guard(target)
            target.chmod(0o500)
            if shard_object_card(target) != dict(card, path=str(target)):
                raise ValueError("CI object transport copy differs")
            manifest.append(dict(card, member=name))
        names = stage / "members.txt"; names.write_text("".join(card["member"]+"\n" for card in manifest))
        result = profile_process.run(["prlimit", "--fsize="+str(archive_limit), "tar", "--posix", "-I", "zstd -1 -T2",
            "-cf", str(archive), "--files-from", str(names)], cwd=stage, env=dict(os.environ),
            directory=directory, label="object-bundle", timeout=180, output_limit=1024**2)
        result.check_returncode()
    archive.chmod(0o600)
    if not 0 < archive.stat().st_size <= SHARD_ARCHIVE_BYTES:
        raise ValueError("CI object archive exceeds compressed bound")
    digest = ci_stream_digest(archive)
    return dict(file=archive.name, sha256=digest, bytes=archive.stat().st_size, objects=manifest)


def ci_runtime_object_cards(artifacts):
    """Hash the complete prepared child-executable closure, including CLI and workers."""
    paths = [row["executable"] for row in artifacts
             if row.get("executable") and row["profile"]["test"] is False]
    if len(paths) != len(set(paths)):
        raise ValueError("duplicate prepared child executable")
    return [shard_object_card(path) for path in sorted(paths)]


def write_execution_shard(name, directory, artifacts, module_proof, version, source_hashes, finalization=None,
                          *, runtime_objects_before=None):
    index, count = ci_execution_shard()
    objects = []
    for artifact in artifacts:
        card = shard_object_card(artifact["executable"])
        objects.append(dict(card, package_id=artifact.get("package_id"), target=artifact.get("target"),
                            profile=artifact.get("profile"), features=artifact.get("features", [])))
    baseline = cargo_build_rows((directory / (name+"-build.stdout")).read_text())
    baseline_paths = {row["executable"] for row in baseline if row.get("executable")}
    if not baseline_paths <= {card["path"] for card in objects}:
        raise ValueError("CI shard omitted a full-build object")
    runtime_objects_after = ci_runtime_object_cards(baseline)
    if runtime_objects_before is None or runtime_objects_after != runtime_objects_before:
        raise ValueError("CI prepared child executable changed during runtime")
    payload = dict(runtime_objects_before=runtime_objects_before, runtime_objects_after=runtime_objects_after,
        state="CI_PROFILE_EXECUTION_SHARD_COMPLETE", provisional=True, qualified=False, accepted=False,
        profile=name, shard=index, shard_count=count, auxiliary_owner=0, rustc=version,
        sources=source_hashes, test_profile=test_profile_policy(),
        test_package_profiles=profile_package_metadata(directory, profile_plan(production_sources())[name][1]),
        objects=objects, baseline_objects=sorted(baseline_paths), gpu_module_ownership=module_proof,
        groups_sha256=hashlib.sha256((directory/(name+"-test-groups.json")).read_bytes()).hexdigest(),
        finalization=finalization)
    check_test_artifact_profiles(objects, payload["test_package_profiles"])
    if index == 0:
        cards = {row["path"]: {key: row[key] for key in ("path", "sha256", "bytes")} for row in objects}
        if finalization and finalization.get("production_auditor"):
            card = shard_object_card(finalization["production_auditor"]); cards[card["path"]] = card
        payload["object_bundle"] = bundle_shard_objects(directory, list(cards.values()))
    else:
        # Independently compiled test harnesses need not be byte-reproducible.
        # Retain the exact binaries this shard executed, not another runner's copy.
        groups = ci_read_json(directory/(name+"-test-groups.json"), TEST_GROUP_PLAN_LIMIT)
        selected = ({entry["executable"] for group in groups for entry in group["executions"]}
                    | {row["path"] for row in runtime_objects_after})
        cards = [{key: row[key] for key in ("path", "sha256", "bytes")}
                 for row in objects if row["path"] in selected]
        if {card["path"] for card in cards} != selected:
            raise ValueError("CI executed object is absent from its compiler graph")
        payload["object_bundle"] = bundle_shard_objects(directory, cards)
    (directory/"shard-execution.json").write_text(json.dumps(payload, indent=2)+"\n")
    return None, None

def profile_coverage(name, crates, command, directory, changed, wrapper, llvm, version, target=None, production_auditor=None):
    directory.mkdir(parents=True)
    raw_dir = directory / "raw"
    raw_dir.mkdir()
    source_hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                     for paths in crates.values() for path in paths}
    auditor_source = ROOT / "tests/support/render-fixtures/src/bin/source_audit.rs"
    auditor_source_hash = (hashlib.sha256(auditor_source.read_bytes()).hexdigest()
                           if name == "renderer" and auditor_source.is_file() else None)
    proto_auditor_hash = (hashlib.sha256((ROOT / proto_inputs.AUDITOR).read_bytes()).hexdigest()
                          if proto_inputs.PACKAGE in crates else None)
    env = os.environ.copy()
    env["CARGO_TARGET_DIR"] = str(target or build_target("coverage-" + name))
    # Keep full numerical workloads inside the bounded coverage command.
    env["CARGO_PROFILE_TEST_OPT_LEVEL"] = "1"
    env["CARGO_PROFILE_TEST_DEBUG_ASSERTIONS"] = "true"
    env["CARGO_PROFILE_TEST_OVERFLOW_CHECKS"] = "true"
    env["CARGO_PROFILE_TEST_CODEGEN_UNITS"] = str(TEST_CODEGEN_UNITS)
    env["RUSTFLAGS"] = ""
    env.pop("CARGO_ENCODED_RUSTFLAGS", None)
    env["RUSTC_WORKSPACE_WRAPPER"] = str(wrapper)
    cpu_environment_defaults(env)
    if ci_execution_shard() is not None:
        env.update(RUST_TEST_THREADS="1", GZ_COVERAGE_CASE_WORKERS="1", LP_NUM_THREADS="1")
    # An individual mapping per PID keeps counters from workers killed during
    # recovery. The paired relocation flag lives in rustc-coverage.py.
    profile_name = "%p-%m%c.profraw" if sys.platform == "linux" else "%p-%m.profraw"
    env["LLVM_PROFILE_FILE"] = str(raw_dir / profile_name)
    for key in ("GZ_RENDER_CLI_PATH", "GZ_RENDER_WORKER_PATH", "GZ_RENDER_EXECUTABLES_JSON",
                "GZ_R14_INSTALLED_PREFIX"):
        env.pop(key, None)
    prepared_executables = None
    runtime_objects_before = None
    if name == "renderer":
        # Worker integration tests pass this exact path as the child's LLVM_PROFILE_FILE.
        env["GZ_RENDER_WORKER_PROFILE"] = str(raw_dir / f"worker-{profile_name}")
    # Compile this small owner before a completed profile can fill global
    # command slots with long cases. Its path/Source/toolchain stay identical.
    runner = None
    host = next((line[6:] for line in version.splitlines() if line.startswith("host: ")), "")
    if name in ("headless", "renderer") and "gz-sim-cli" in crates and "-linux-" in host:
        runner = (directory / "coverage-test-runner").resolve()
        run(["rustc", "--edition=2024", "-O", str(ROOT / "scripts/coverage-test-runner.rs"),
             "-o", str(runner)])
    grouped = name in ("headless", "renderer") and {"gz-sim-cli", "gz-sim-scene"} <= crates.keys()
    early = None
    build_env = env
    if grouped and runner is not None and available_processors() >= 4 and (ci_execution_shard() is None or ci_execution_shard()[0] == 0):
        early = prepare_early_pressure(command, directory, env, name)
        build_env = dict(env, CARGO_BUILD_JOBS=str(min(int(env["CARGO_BUILD_JOBS"]), available_processors()-2)))

    early_ready = threading.Event()
    early_work = {}

    def prepare_and_execute():
        nonlocal prepared_executables, runtime_objects_before
        if "gz-sim-cli" in crates:
            # Build the complete, identically instrumented target set before the
            # bounded execution. A cold workspace build took 13m22s on hosted CI.
            label = f"{name}-build"
            preparation = profile_process.run([*command, "--no-run", "--message-format=json"],
                                              cwd=ROOT, env=build_env, directory=directory, label=label)
            (directory / f"{label}-output.log").write_text(preparation.stdout + preparation.stderr)
            if preparation.returncode:
                raise subprocess.CalledProcessError(preparation.returncode, preparation.args,
                                                    preparation.stdout, preparation.stderr)
            if name == "renderer":
                prepared_executables = renderer_executables(preparation.stdout, env["CARGO_TARGET_DIR"])
                env["GZ_RENDER_CLI_PATH"] = prepared_executables["gz-sim-rs"]["cargo_artifact"]["executable"]
                env["GZ_RENDER_WORKER_PATH"] = prepared_executables["gz-render-worker"]["cargo_artifact"]["executable"]
                env["GZ_RENDER_EXECUTABLES_JSON"] = json.dumps(prepared_executables)
        if ci_execution_shard() is not None:
            runtime_objects_before = ci_runtime_object_cards(cargo_build_rows(preparation.stdout))
        test_command = [*command, "--message-format=json"]
        if runner is not None:
            test_command += ["--config", f"target.{host}.runner=" + json.dumps([str(runner)])]
        if name == "renderer":
            # Preserve adapter identity in evidence, including for successful tests.
            test_command += ["--", "--nocapture"]
        def execute_tests():
            if grouped:
                result = headless_test_execution(test_command, preparation.stdout, directory, env, profile=name, runner=runner)
            else:
                result = profile_process.run(test_command, cwd=ROOT, env=env, directory=directory, label="tests")
            (directory / "test-output.log").write_text(result.stdout + result.stderr)
            if result.returncode:
                raise subprocess.CalledProcessError(result.returncode, result.args, result.stdout, result.stderr)
            if prepared_executables is not None:
                same_renderer_executables(prepared_executables,
                                          renderer_executables(result.cargo_stdout if grouped else result.stdout,
                                                               env["CARGO_TARGET_DIR"]))
            return result

        if not grouped:
            result = execute_tests()
        objects = []
        artifacts = []
        worker_objects = []
        library_builds = []
        audit_objects = []
        proto_auditors, proto_ids, build_events = [], set(), []
        cargo_output = preparation.stdout if grouped else result.stdout
        for line in cargo_output.splitlines():
            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                continue
            # With --nocapture, test output may also be a JSON number or array.
            if not isinstance(item, dict):
                continue
            if item.get("reason") == "build-script-executed":
                build_events.append(item)
            if item.get("reason") == "compiler-artifact":
                target = item.get("target", {})
                if target.get("kind") == ["lib"]:
                    library_builds.append(item)
                source = Path(target.get("src_path", "")).resolve()
                if source == (ROOT / proto_inputs.BUILD).resolve() and "custom-build" in target.get("kind", []):
                    proto_ids.add(item["package_id"])
                if (source == (ROOT / proto_inputs.AUDITOR).resolve()
                        and "test" in target.get("kind", []) and item.get("executable")):
                    proto_auditors.append(Path(item["executable"]))
            if item.get("reason") == "compiler-artifact" and item.get("executable"):
                objects.append(item["executable"])
                artifacts.append(item)
                target = item.get("target", {})
                source = Path(target.get("src_path", "")).resolve()
                if (target.get("name") == "gz-render-worker" and "bin" in target.get("kind", [])
                        and source == (ROOT / "crates/gz-render-worker/src/main.rs").resolve()
                        and not item.get("profile", {}).get("test", False)):
                    worker_objects.append(item["executable"])
                if (target.get("name") == "source_audit" and "bin" in target.get("kind", [])
                        and source == (ROOT / "tests/support/render-fixtures/src/bin/source_audit.rs").resolve()
                        and not item.get("profile", {}).get("test", False)):
                    audit_objects.append(item["executable"])
        if not objects:
            raise ValueError(f"{name}: no instrumented test binaries")
        work = (lambda: ([], check_gpu_module_dependencies(name, library_builds, Path(env["CARGO_TARGET_DIR"])))) if (ci_execution_shard() is not None and ci_execution_shard()[0] != 0) else lambda: qualify_profile_workloads(name, crates, command, directory, env,
                                                 artifacts, library_builds, pressure_external=early is not None)
        if early is not None:
            # Share the original batch level with pressure and remaining courses;
            # retain the existing five-level owner bound for prepared test roots.
            early_work["prepared"] = (artifacts, library_builds)
            early_ready.set()
            result = execute_tests()
            courses, module_proof = [], None
        elif grouped:
            (courses, module_proof), result = profile_process.run_many([work, execute_tests], workers=2)
        else:
            courses, module_proof = work()
        artifacts.extend(courses)
        objects.extend(item["executable"] for item in courses)
        return objects, artifacts, worker_objects, audit_objects, proto_auditors, proto_ids, build_events, module_proof

    if early is None:
        completed = prepare_and_execute()
    else:
        def pressure():
            local_release_scope.pressure_cases(ROOT, directory, dict(env), [early["artifact"]],
                                               prepared=Path(early["prepared"]), on_reaped=pressure_reaped)
        def build_and_tests():
            try:
                return prepare_and_execute()
            except BaseException as error:
                early_work["error"] = error
                raise
            finally:
                early_ready.set()
        def remaining_courses():
            while not early_ready.wait(.02):
                profile_process.remaining_budget(env, 10)
            if "error" in early_work:
                raise ValueError("full preparation failed before remaining courses") from early_work["error"]
            artifacts, libraries = early_work["prepared"]
            return qualify_profile_workloads(name, crates, command, directory, env, artifacts, libraries,
                                             pressure_external=True)
        with pressure_compiler_allocation(env, directory) as (build_env, pressure_reaped):
            _, completed, remaining = profile_process.run_many([pressure, build_and_tests, remaining_courses], workers=3)
    objects, artifacts, worker_objects, audit_objects, proto_auditors, proto_ids, build_events, module_proof = completed
    if early is not None:
        courses, module_proof = remaining
        artifacts.extend(courses); objects.extend(row["executable"] for row in courses)
        validate_early_pressure(early, artifacts, directory)
    if name == "renderer":
        target_root = Path(env["CARGO_TARGET_DIR"]).resolve()
        if (len(worker_objects) != 1 or not Path(worker_objects[0]).is_file()
                or not Path(worker_objects[0]).resolve().is_relative_to(target_root)):
            raise ValueError("renderer worker binary absent from feature test graph")
    if run(["rustc", "-vV"], capture_output=True, text=True).stdout != version:
        raise ValueError(f"{name}: compiler changed during profile")
    current_hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                      for paths in crates.values() for path in paths}
    if current_hashes != source_hashes:
        raise ValueError(f"{name}: production sources changed during profile")
    if auditor_source_hash is not None and hashlib.sha256(auditor_source.read_bytes()).hexdigest() != auditor_source_hash:
        raise ValueError("renderer source auditor changed during profile")
    if (ci_execution_shard() is not None and ci_execution_shard()[0] != 0):
        return write_execution_shard(name, directory, artifacts, module_proof, version, source_hashes,
                                     runtime_objects_before=runtime_objects_before)
    facade = (ROOT / "crates/gz-renderer/src/lib.rs").resolve()
    facade_audit = None
    if name == "renderer" and len(audit_objects) == 1:
        auditor = Path(audit_objects[0])
        if auditor.is_file() and auditor.resolve().is_relative_to(Path(env["CARGO_TARGET_DIR"]).resolve()):
            audit = profile_process.call([str(auditor), str(facade)], cwd=ROOT, env=env,
                                   capture_output=True, text=True)
            if audit.returncode == 0 and audit.stdout == "renderer-facade-v1\n":
                facade_audit = auditor
    proto_audit, proto_proof = None, None
    if proto_inputs.PACKAGE in crates:
        if hashlib.sha256((ROOT / proto_inputs.AUDITOR).read_bytes()).hexdigest() != proto_auditor_hash:
            raise ValueError("proto source auditor changed during profile")
        generated = [Path(item["out_dir"]) for item in build_events if item.get("package_id") in proto_ids]
        if len(proto_ids) != 1 or len(generated) != 1 or len(proto_auditors) != 1:
            raise ValueError("missing or duplicate proto build/auditor artifacts")
        target_root = Path(env["CARGO_TARGET_DIR"]).resolve()
        proto_evidence = proto_inputs.generated_inputs(ROOT, target_root, generated[0])
        (directory / "proto-generated.json").write_text(json.dumps(proto_evidence, indent=2) + "\n")
        (directory / "proto-generated.rs").write_bytes((generated[0] / "gz.msgs.rs").read_bytes())
        (directory / "proto-descriptor.pb").write_bytes((generated[0] / "schema-descriptor.pb").read_bytes())
        proto_audit = proto_auditors[0]
        if (not proto_audit.is_file() or proto_audit.is_symlink()
                or not proto_audit.resolve().is_relative_to(target_root)):
            raise ValueError("proto auditor is outside the owned target")
        proof_path = directory / "proto-facade-audit.json"
        audit_env = dict(env, GZ_PROTO_FACADE=str((ROOT / proto_inputs.FACADE).resolve()),
                         GZ_PROTO_FACADE_PROOF=str(proof_path))
        audit = profile_process.call([str(proto_audit), "--exact", "source_audit_child", "--ignored", "--nocapture"],
                               cwd=ROOT, env=audit_env, capture_output=True, text=True)
        (directory / "proto-facade-audit-output.log").write_text(audit.stdout + audit.stderr)
        if audit.returncode or not proof_path.is_file() or proof_path.is_symlink():
            raise ValueError("proto facade syntax proof failed")
        proto_proof = json.loads(proof_path.read_text())
    if ci_execution_shard() is not None:
        return write_execution_shard(name, directory, artifacts, module_proof, version, source_hashes,
            dict(early=early, facade_audit=str(facade_audit) if facade_audit else None,
                 proto_audit=str(proto_audit) if proto_audit else None, proto_proof=proto_proof,
                 proto_evidence=proto_evidence if proto_proof is not None else None,
                 auditor_source_hash=auditor_source_hash, prepared_executables=prepared_executables,
                 production_auditor=str(production_auditor) if production_auditor else None),
            runtime_objects_before=runtime_objects_before)
    return finish_profile_coverage(name, crates, command, directory, changed, llvm, version, objects, artifacts,
        module_proof, early, source_hashes, facade_audit, proto_audit, proto_proof,
        proto_evidence if proto_proof is not None else None, production_auditor, auditor_source_hash, prepared_executables)


def finish_profile_coverage(name, crates, command, directory, changed, llvm, version, objects, artifacts,
        module_proof, early, source_hashes, facade_audit, proto_audit, proto_proof, proto_evidence,
        production_auditor, auditor_source_hash, prepared_executables, coverage_objects=None, package_profiles=None, logical_auditors=None):
    raw_dir = directory / "raw"; grouped = {"gz-sim-cli", "gz-sim-scene"} <= crates.keys()
    facade = (ROOT / "crates/gz-renderer/src/lib.rs").resolve()
    raw = sorted(raw_dir.glob("*.profraw"))
    if not raw:
        raise ValueError(f"{name}: no raw coverage profiles")
    if name == "renderer" and not list(raw_dir.glob("worker-*.profraw")):
        raise ValueError("renderer worker emitted no raw profile")
    merged = directory / "merged.profdata"
    # Workers each own a profile. Large suites and long checkout paths exceed
    # the kernel argument limit even though LLVM can merge the complete set.
    raw_inputs = directory / "raw-inputs.txt"
    if any("\n" in str(path) or "\r" in str(path) for path in raw):
        raise ValueError(f"{name}: coverage input path cannot be represented in an LLVM file list")
    raw_inputs.write_text("".join(f"{path}\n" for path in raw))
    with ci_stage_timing("raw_merge", profile=name, enabled=coverage_objects is not None):
        run([str(llvm / "llvm-profdata"), "merge", "-sparse", "--failure-mode=any",
             "--input-files=" + str(raw_inputs), "-o", str(merged)])
    export = [str(llvm / "llvm-cov"), "export", "--fatal-warnings", "-instr-profile=" + str(merged)]
    for binary in dict.fromkeys(objects):
        export += ["-object", str(coverage_objects[binary]) if coverage_objects is not None else binary]
    with ci_stage_timing("json_export", profile=name, enabled=coverage_objects is not None):
        with (directory / "proto-coverage.json").open("w") as output:
            run(export, stdout=output)
    unfiltered = json.loads((directory / "proto-coverage.json").read_text())
    if name == "headless":
        claimed_gpu = {ROOT / module for proof in module_proof.values() for module in proof["modules"]}
        measured = {Path(file["filename"]).resolve() for data in unfiltered["data"] for file in data["files"]}
        if overlap := claimed_gpu & measured:
            raise ValueError(f"headless binary instruments renderer-owned modules: {sorted(overlap)}")
    if proto_proof is not None:
        proto_inputs.generated_report(unfiltered, proto_evidence)
    with ci_stage_timing("lcov_export", profile=name, enabled=coverage_objects is not None):
        lcov = run([*export, "-format=lcov"], capture_output=True).stdout.decode("utf-8")
    (directory / "coverage-unfiltered.lcov").write_text(lcov)
    report, lcov = owned_coverage(unfiltered, lcov, crates)
    del unfiltered
    (directory / "coverage.json").write_text(json.dumps(report) + "\n")
    (directory / "coverage.lcov").write_text(lcov)
    zero_executable = frozenset()
    if name == "renderer":
        check_gpu_source(report)
        present = {Path(file["filename"]).resolve() for data in report["data"] for file in data["files"]}
        if facade not in present:
            if facade_audit is None:
                (directory / "facade-audit.json").write_text(json.dumps({
                    "source": str(facade.relative_to(ROOT)), "classification": "unproven"
                }, indent=2) + "\n")
                raise ValueError("missing renderer facade without a syntax proof")
            zero_executable = frozenset({facade})
        audit_evidence = {"source": str(facade.relative_to(ROOT)),
                          "source_sha256": source_hashes[str(facade.relative_to(ROOT))],
                          "classification": "zero-executable" if zero_executable else "instrumented"}
        if zero_executable:
            with facade_audit.open("rb") as auditor:
                audit_evidence["auditor_sha256"] = hashlib.file_digest(auditor, "sha256").hexdigest()
            audit_evidence["proof"] = "syn2-renderer-facade-v1"
            audit_evidence["auditor_source_sha256"] = auditor_source_hash
        (directory / "facade-audit.json").write_text(json.dumps(audit_evidence, indent=2) + "\n")
    if proto_inputs.PACKAGE in crates:
        zero_executable |= proto_inputs.zero_facade(ROOT, report, lcov, crates, proto_proof)
    production_check = None
    if production_auditor is not None:
        # Submit exactly the files claimed by this profile and the staged/CI diff
        # already selected above. The Rust auditor reconstructs the LLVM counts.
        present = {Path(f["filename"]).resolve() for data in report["data"] for f in data["files"]}
        files = {str(source.relative_to(ROOT)): crate for crate, sources in crates.items()
                 for source in sources if source not in zero_executable or source in present}
        selection = {"profile": name, "files": files,
                     "changed": {path: sorted(changed[path]) for path in files if path in changed}}
        selection_file = directory / "production-selection.json"
        selection_file.write_text(json.dumps(selection) + "\n")
        with ci_stage_timing("production_audit", profile=name, enabled=coverage_objects is not None):
            with (directory / "production-coverage.json").open("w") as output, (directory / "production-check.log").open("w") as errors:
                production_check = profile_process.call([
                    str(production_auditor), "--check", "--current", str(ROOT), name,
                    str(directory / "proto-coverage.json"), str(directory / "coverage.json"),
                    str(directory / "coverage.lcov"), str(selection_file),
                ], cwd=ROOT, stdout=output, stderr=errors)
        if production_check.returncode:
            print((directory / "production-check.log").read_text(), file=sys.stderr)
    with ci_stage_timing("strict_coverage_validation", profile=name, enabled=coverage_objects is not None):
        summary = check_coverage(report, crates, zero_executable)
        counts = {Path(file["filename"]).resolve(): file["summary"]["lines"]["count"]
                  for data in report["data"] for file in data["files"]}
        changed_totals = check_changed_coverage(lcov, changed, crates, counts, zero_executable)
    object_evidence = []
    with ci_stage_timing("object_evidence_hashing", profile=name, enabled=coverage_objects is not None):
        for artifact in artifacts:
            path = Path(artifact["executable"])
            measured_path = coverage_objects[str(path)] if coverage_objects is not None else path
            with measured_path.open("rb") as executable:
                digest = hashlib.file_digest(executable, "sha256").hexdigest()
            object_evidence.append({"path": str(path), "sha256": digest,
                                    "package_id": artifact.get("package_id"),
                                    "target": artifact.get("target"), "profile": artifact.get("profile"),
                                    "features": artifact.get("features", [])})
    evidence = {"profile": name, "rustc": version, "coverage": summary,
                "changed_lines": changed_totals, "sources": source_hashes,
                "zero_executable_sources": {str(path.relative_to(ROOT)): {
                    "proof": (proto_inputs.PROOF if path == (ROOT / proto_inputs.FACADE).resolve() else "syn2-renderer-facade-v1"),
                    "source_sha256": source_hashes[str(path.relative_to(ROOT))],
                    "auditor": (logical_auditors["proto_audit" if path == (ROOT / proto_inputs.FACADE).resolve() else "facade_audit"] if logical_auditors is not None else str(proto_audit if path == (ROOT / proto_inputs.FACADE).resolve() else facade_audit))} for path in zero_executable},
                "objects": object_evidence}
    if coverage_objects is not None:
        evidence["coverage_object_transport"] = {key: str(value) for key, value in coverage_objects.items()}
    evidence["gpu_module_ownership"] = module_proof
    if early is not None:
        evidence["early_pressure"] = early
    packages = profile_package_metadata(directory, command) if package_profiles is None else package_profiles
    check_test_artifact_profiles(object_evidence, packages)
    evidence["test_profile"] = test_profile_policy()
    evidence["test_package_profiles"] = packages
    if grouped:
        evidence[f"{name}_test_groups_sha256"] = hashlib.sha256(
            (directory / f"{name}-test-groups.json").read_bytes()).hexdigest()
    if prepared_executables is not None:
        evidence["prepared_executables"] = prepared_executables
    (directory / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    (directory / "evidence.json").write_text(json.dumps(evidence, indent=2) + "\n")
    if production_check is not None:
        production_check.check_returncode()
    return report, zero_executable


def ci_profile_run_name(value):
    if not isinstance(value, str) or not re.fullmatch(r"profiles-ci-[1-9][0-9]*-[1-9][0-9]*", value):
        raise ValueError("invalid deterministic CI profile run name")
    return value


def available_processors():
    processors = os.cpu_count() or 1
    if hasattr(os, "sched_getaffinity"):
        try:
            processors = min(processors, len(os.sched_getaffinity(0)))
        except OSError:
            pass
    return max(1, processors)


def cpu_environment_defaults(environment):
    processors = available_processors()
    # Keep an explicit legacy request before installing our libtest default.
    environment.setdefault("GZ_COVERAGE_CASE_WORKERS", environment.get(
        "RUST_TEST_THREADS", str(1 if processors <= 4 else min(4, processors // 2))))
    environment.setdefault("RUST_TEST_THREADS", str(max(1, min(4, processors // 4))))
    environment.setdefault("LP_NUM_THREADS", str(max(1, min(4, processors // 4))))
    environment.setdefault("CARGO_BUILD_JOBS", str(min(8, processors)))


def ci_file_identity(info):
    return (info.st_dev, info.st_ino, info.st_mode, info.st_uid, info.st_gid,
            info.st_nlink, info.st_size, info.st_mtime_ns, info.st_ctime_ns)


def ci_source_identity():
    """Authenticate every tracked physical blob/exec bit against current HEAD."""
    commit, tree = run(["git", "rev-parse", "HEAD", "HEAD^{tree}"],
                       capture_output=True, text=True).stdout.splitlines()
    algorithm = run(["git", "rev-parse", "--show-object-format"],
                    capture_output=True, text=True).stdout.strip()
    index = run(["git", "ls-files", "--stage", "-z"], capture_output=True).stdout
    committed = run(["git", "ls-tree", "-r", "-z", "HEAD"], capture_output=True).stdout
    expected = {}
    for entry in committed.split(b"\0"):
        if entry:
            meta, name = entry.split(b"\t", 1)
            mode, kind, oid = meta.split()
            if kind != b"blob" or name in expected:
                raise ValueError("CI Source contains unsupported or duplicate entries")
            expected[name] = (mode, oid)
    actual = {}; digest = hashlib.sha256(); total = 0
    for entry in index.split(b"\0"):
        if not entry:
            continue
        meta, name = entry.split(b"\t", 1)
        mode, oid, stage = meta.split()
        relative = Path(os.fsdecode(name))
        if (stage != b"0" or mode not in (b"100644", b"100755") or name in actual
                or relative.is_absolute() or ".." in relative.parts):
            raise ValueError("unsafe or unmerged CI Source index")
        path = ROOT / relative
        if (path.is_symlink() or not path.is_file() or path.resolve() != path
                or bool(path.stat().st_mode & 0o111) != (mode == b"100755")):
            raise ValueError("CI physical Source type/mode differs")
        before = path.stat(); body = path.read_bytes(); after = path.stat()
        if ci_file_identity(before) != ci_file_identity(after) or hashlib.new(algorithm, f"blob {len(body)}\0".encode() + body).hexdigest() != oid.decode():
            raise ValueError("CI physical Source blob differs")
        actual[name] = (mode, oid); total += len(body)
        digest.update(json.dumps([relative.as_posix(), mode.decode(), hashlib.sha256(body).hexdigest()],
                                 separators=(",", ":")).encode() + b"\n")
        profile_process.remaining_budget(os.environ)
    if actual != expected or not actual:
        raise ValueError("CI Source index differs from current HEAD")
    return dict(commit=commit, tree=tree, index_sha256=hashlib.sha256(index).hexdigest(),
                source_sha256=digest.hexdigest(), files=len(actual), bytes=total)


def ci_profile_contracts(plan):
    return {name: dict(command=command, crates={crate: sorted(str(p.relative_to(ROOT)) for p in paths)
                                              for crate, paths in crates.items()})
            for name, (crates, command) in plan.items()}


def ci_artifact_manifest(directory, *, excluded_files=("profile-index.json", "ci-resources.log"), prune_r9=True):
    """Hash original retained bytes; prune only the existing R9 exclusions."""
    records = {}; total = 0
    excluded = {"prefix", "prepare-work", "cwd", "tmp", "cache"}
    def failed(error):
        raise error  # An unreadable retained subtree is not an empty subtree.
    for base, directories, files in os.walk(directory, followlinks=False, onerror=failed):
        parent = Path(base)
        # Do not enter or inspect environment-only venv links (lib64 -> lib).
        # These exact subtrees were never portable artifact members. Every
        # retained directory/file still receives the strict alias/type checks.
        for name in list(directories):
            path = parent / name; relative = path.relative_to(directory)
            if prune_r9 and len(relative.parts) == 2 and relative.parts[0] == "python-wire-client" and name in excluded:
                directories.remove(name)
                continue
            if path.is_symlink() or path.resolve() != path or not path.is_dir():
                raise ValueError("unsafe CI artifact member")
        for name in sorted(files):
            path = parent / name; relative = path.relative_to(directory)
            if path.is_symlink() or path.resolve() != path or not path.is_file():
                raise ValueError("unsafe CI artifact member")
            if relative.as_posix() in excluded_files:
                continue
            total += path.stat().st_size
            if len(records) >= 100000 or total > 64 * 1024**3:
                raise ValueError("CI artifact manifest bound exceeded")
            before = path.stat()
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            if ci_file_identity(path.stat()) != ci_file_identity(before):
                raise ValueError("CI artifact changed while hashing")
            records[relative.as_posix()] = dict(sha256=digest, bytes=before.st_size)
            profile_process.remaining_budget(os.environ)
    return records


def finalize_ci_artifact_index(run_name):
    # Headless calls only AFTER its Rapier/R9 checks AND coverage join;
    # renderer calls after its full profile. Never hash files mid-production.
    out = ROOT / "artifacts/coverage"
    path = out / "profile-index.json"
    index = json.loads(path.read_text())
    if index.get("run") != run_name or index.get("ci_source") != ci_source_identity():
        raise ValueError("CI component Source/index changed before completion")
    index.update(artifact_files=ci_artifact_manifest(out), ci_component_complete=ci_execution_shard() is None)
    if ci_execution_shard() is not None:
        if index.get("ci_shard") != dict(index=ci_execution_shard()[0], count=CI_SHARD_COUNT, state="provisional_execution_only"):
            raise ValueError("CI shard completion identity changed")
        index["ci_shard_complete"] = True
    path.write_text(json.dumps(index, indent=2) + "\n")


def ci_current_inputs_proof(environment):
    # This maintained helper authenticates the exact push, fork PR or manual
    # run and its actual upstream jobs/immutable needs-output index digests.
    # A manual event is a fresh API-created run, never a renewed retry clock;
    # no local JSON or prior failed qualification is an authority.
    import ci_qualification_reuse
    return ci_qualification_reuse.current_inputs_proof(environment)


def ci_check_profile(name, directory, index, plan, changed):
    crates = plan[name][0]
    report = json.loads((directory / "coverage.json").read_text())
    evidence = json.loads((directory / "evidence.json").read_text())
    expected_sources = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for paths in crates.values() for p in paths}
    if (evidence.get("profile") != name or evidence.get("rustc") != index["rustc"]
            or evidence.get("sources") != expected_sources
            or evidence.get("test_profile") != test_profile_policy()
            or type(evidence["test_profile"]["codegen_units"]) is not int
            or type(evidence["test_profile"]["opt_level"]) is not int
            or evidence["test_profile"]["debug_assertions"] is not True
            or evidence["test_profile"]["overflow_checks"] is not True
            or any(type(value) is not int for value in evidence["test_profile"]["package_opt_levels"].values())):
        raise ValueError("CI profile Source/compiler/test graph differs")
    packages = test_package_profiles(json.loads((directory / "cargo-metadata.json").read_text()))
    if (evidence.get("test_package_profiles") != packages
            or any(type(value["opt_level"]) is not int
                   for value in evidence["test_package_profiles"].values())):
        raise ValueError("CI Cargo package identity/profile map differs")
    check_test_artifact_profiles(evidence["objects"], packages)
    lcov = (directory / "coverage.lcov").read_text()
    zero = frozenset()
    if proto_inputs.PACKAGE in crates:
        zero |= proto_inputs.zero_facade(ROOT, report, lcov, crates,
                                        json.loads((directory / "proto-facade-audit.json").read_text()))
    if name == "renderer":
        check_gpu_source(report)
        facade = ROOT / "crates/gz-renderer/src/lib.rs"
        present = {Path(f["filename"]).resolve() for data in report["data"] for f in data["files"]}
        if facade not in present:
            proof = json.loads((directory / "facade-audit.json").read_text())
            if (proof.get("source") != str(facade.relative_to(ROOT))
                    or proof.get("source_sha256") != hashlib.sha256(facade.read_bytes()).hexdigest()
                    or proof.get("classification") != "zero-executable"
                    or proof.get("proof") != "syn2-renderer-facade-v1"
                    or proof.get("auditor_source_sha256") != hashlib.sha256(
                        (ROOT / "tests/support/render-fixtures/src/bin/source_audit.rs").read_bytes()).hexdigest()):
                raise ValueError("CI renderer zero-source proof differs")
            zero |= {facade}
    if set(evidence.get("zero_executable_sources", {})) != {str(p.relative_to(ROOT)) for p in zero}:
        raise ValueError("CI zero-executable source roster differs")
    summary = check_coverage(report, crates, zero)
    counts = {Path(f["filename"]).resolve(): f["summary"]["lines"]["count"]
              for data in report["data"] for f in data["files"]}
    changes = check_changed_coverage(lcov, changed, crates, counts, zero)
    if evidence.get("coverage") != summary or evidence.get("changed_lines") != changes or json.loads(
            (directory / "summary.json").read_text()) != summary:
        raise ValueError("CI profile strict coverage summary differs")
    present = {Path(f["filename"]).resolve() for data in report["data"] for f in data["files"]}
    files = {str(p.relative_to(ROOT)): crate for crate, paths in crates.items()
             for p in paths if p not in zero or p in present}
    selection = dict(profile=name, files=files,
                     changed={path: sorted(changed[path]) for path in files if path in changed})
    if json.loads((directory / "production-selection.json").read_text()) != selection:
        raise ValueError("CI production Source/changed selection differs")
    production = json.loads((directory / "production-coverage.json").read_text())
    if (production.get("profile") != name or set(production.get("crates", {})) != set(crates)
            or production.get("checked_owned_files") != len(files)
            or (directory / "production-check.log").read_text()):
        raise ValueError("CI production audit graph or failure channel differs")
    for scope in [production["workspace"], *production["crates"].values()]:
        for metric in ("lines", "regions", "changed_lines"):
            pair = scope["production"][metric]
            if (not isinstance(pair, list) or len(pair) != 2
                    or any(type(value) is not int for value in pair)
                    or not 0 <= pair[0] <= pair[1]
                    or (pair[1] == 0 and metric != "changed_lines")
                    or (pair[1] and pair[0] * 100 <= pair[1] * 95)):
                raise ValueError("CI production coverage must strictly exceed 95%")
    raw = list((directory / "raw").glob("*.profraw"))
    if not raw or not any(p.stat().st_size for p in raw) or (name == "renderer" and not any(
            p.name.startswith("worker-") and p.stat().st_size for p in raw)):
        raise ValueError("CI profile original RAW roster is absent")
    required = local_release_scope.receipt_files(ROOT, directory, name)
    for filename in required:
        path = directory / filename
        if path.is_symlink() or path.resolve() != path or not path.is_file():
            raise ValueError("CI profile mandatory receipt is missing or unsafe: " + filename)
    return report, zero


def ci_ordinary_input(inputs, run_name, proof, identity, *, expected_verifier_sha=None):
    """Bind the original successful ordinary guardian to immutable needs output."""
    base = inputs / "ordinary/verification"
    if base.is_symlink() or base.resolve() != base or not base.is_dir():
        raise ValueError("missing or unsafe ordinary CI input")
    results = sorted(base.glob("run-*/result.json"))
    if (len(results) != 1 or not re.fullmatch(r"run-[a-z0-9_]+", results[0].parent.name)
            or results[0].is_symlink() or results[0].resolve() != results[0]
            or not results[0].is_file() or results[0].stat().st_size > 16 * 1024**2):
        raise ValueError("ordinary CI requires one bounded original guardian")
    path = results[0]
    before = path.stat()
    with path.open("rb") as stream:
        original = stream.read(16 * 1024**2 + 1)
        if (len(original) > 16 * 1024**2 or ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before)
                or ci_file_identity(path.stat()) != ci_file_identity(before)):
            raise ValueError("ordinary CI guardian changed during bounded read")
    digest = hashlib.sha256(original).hexdigest()
    if digest != proof.get("ordinary_result_sha256"):
        raise ValueError("ordinary CI guardian differs from authenticated producer output")
    result = json.loads(original)
    if not isinstance(result, dict):
        raise ValueError("ordinary CI guardian must be an object")
    component = result.get("ci_ordinary", {})
    command = result.get("command")
    if (result.get("state") != "passed" or result.get("passed") is not True
            or type(result.get("actual_exit_code")) is not int or result["actual_exit_code"] != 0
            or result.get("invocation_returned") is not True or result.get("child_reaped") is not True
            or result.get("error") is not None
            or result.get("verifier_sha256") != (expected_verifier_sha or hashlib.sha256((ROOT / "scripts/verify.py").read_bytes()).hexdigest())
            or not isinstance(command, list) or len(command) != 5 or not isinstance(command[0], str)
            or not Path(command[0]).is_absolute() or not re.fullmatch(r"python3(?:\.[0-9]+)?", Path(command[0]).name)
            or command[1:] != [str(ROOT / "scripts/verify.py"), "--ci-ordinary-core", "--ci-run-name", run_name]
            or not isinstance(component, dict) or set(component) != {"run", "source_before", "source_after", "artifact_files"}
            or component["run"] != run_name or component["source_before"] != identity
            or component["source_after"] != identity):
        raise ValueError("ordinary CI guardian completion or current Source differs")
    relative = path.relative_to(base).as_posix()
    actual = ci_artifact_manifest(base, excluded_files=(relative, "ci-resources.log"), prune_r9=False)
    required = {str(path.parent.relative_to(base) / ("verification." + channel)) for channel in ("stdout", "stderr")}
    if (actual != component["artifact_files"] or not required <= actual.keys()
            or any(not key.startswith(path.parent.relative_to(base).as_posix() + "/") for key in actual)):
        raise ValueError("ordinary CI original channel bytes or complete file roster differs")
    files = {key: (base / key, card) for key, card in actual.items()}
    files[relative] = (path, dict(sha256=digest, bytes=len(original)))
    return relative, files



def ci_read_json(path, limit=16*1024**2):
    path = Path(path)
    if path.resolve() != path or path.is_symlink() or not path.is_file() or path.stat().st_size > limit:
        raise ValueError("unsafe CI shard metadata")
    return json.loads(path.read_bytes())


def ci_copy_file(source, target, expected=None):
    target.parent.mkdir(parents=True, exist_ok=True)
    digest = hashlib.sha256(); before = source.lstat()
    if source.resolve() != source or not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid():
        raise ValueError("unsafe CI shard file")
    with source.open("rb") as reader, target.open("xb") as writer:
        for block in iter(lambda: reader.read(1024**2), b""):
            writer.write(block); digest.update(block); ci_object_guard(target)
    if ci_file_identity(source.lstat()) != ci_file_identity(before):
        raise ValueError("CI shard changed during installation")
    target.chmod(stat.S_IMODE(before.st_mode))
    card=dict(sha256=digest.hexdigest(), bytes=before.st_size)
    if expected is not None and any(card[key]!=expected[key]for key in("sha256","bytes")):
        raise ValueError("CI shard copied bytes differ from authenticated file manifest")
    return card


def ci_listing_proof(directory, proof, stem):
    listings = {}
    for variant in ("all", "ignored"):
        for channel in ("stdout", "stderr"):
            name = stem + "-" + variant + "." + channel
            path = directory / name
            if (proof.get(variant+"_"+channel) != name or not path.is_file() or path.is_symlink()
                    or path.stat().st_size > 64*1024**2
                    or hashlib.sha256(path.read_bytes()).hexdigest() != proof.get(variant+"_"+channel+"_sha256")):
                raise ValueError("CI shard listing channel differs")
            if channel == "stdout": listings[variant] = scene_suite_listing(path.read_text())
    if not listings["all"] or not set(listings["ignored"]) <= set(listings["all"]):
        raise ValueError("CI shard listing/ignored roster differs")
    return listings


def ci_expected_units(group, prepared, directory):
    roots = {row["executable"]: row for row in prepared if row.get("executable") and row["profile"]["test"]
             and row["executable"] in group["test_executables"]}
    if len(roots) != len(group["test_executables"]): raise ValueError("CI shard physical root roster differs")
    ordered = cli_execution_order(roots, 1) if group["name"] == "cli" else primary_execution_order(roots)
    layout = scene_suite_layout(ROOT) if group["name"] == "primary" else {}
    units = []; lanes = []; expected_suites = set(); expected_cases = set()
    for index, executable in enumerate(ordered):
        artifact = roots[executable]; source = artifact["target"]["src_path"]
        if source in layout:
            expected_suites.add(executable); proof = group.get("suite_discovery", {})[executable]
            lists = ci_listing_proof(directory, proof, f"tests-primary-suite-{index:03d}")
            if proof.get("source") != source or any(case.split("::", 1)[0] not in layout[source] for case in lists["all"]):
                raise ValueError("CI suite Source/module list differs")
            modules = {}
            for module, path in sorted(layout[source].items()):
                cases = [case for case in lists["all"] if case.startswith(module+"::")]
                if not cases: raise ValueError("CI suite omitted a logical module")
                card = dict(source=path, source_sha256=hashlib.sha256((ROOT/path).read_bytes()).hexdigest(),
                            cases=cases, ignored=[case for case in lists["ignored"] if case in cases])
                modules[module] = card
                units.append((executable, module, dict(name=module, **card, suite_cases=len(lists["all"])), None))
            if proof.get("modules") != modules: raise ValueError("CI suite case/ignored proof differs")
        elif group["name"] == "cli" and artifact["target"]["kind"] == ["example"] and artifact["target"]["name"] in CLI_CASE_FAMILIES|{"serial_transfer"}:
            # Reconstruct the CI-only fourth family without changing local mode.
            source_path = ROOT/"crates/gz-sim-cli/examples"/(artifact["target"]["name"]+".rs")
            target = Path(executable).parent.parent.parent
            name = artifact["target"]["name"]
            if source != str(source_path) or Path(executable).parent != target/"debug/examples" or re.fullmatch(re.escape(name)+r"-[0-9a-fA-F]{16}",Path(executable).name) is None:
                raise ValueError("CI exact case family identity differs")
            expected_cases.add(executable); proof = group.get("case_discovery", {})[executable]
            lists = ci_listing_proof(directory, proof, f"tests-cli-cases-{index:03d}")
            if (proof.get("source") != source or proof.get("source_sha256") != hashlib.sha256(source_path.read_bytes()).hexdigest()
                    or proof.get("cases") != lists["all"] or proof.get("ignored") != lists["ignored"]):
                raise ValueError("CI exact case Source/roster differs")
            lanes.append([(executable, None, None, dict(name=case, ignored=case in lists["ignored"], total_cases=len(lists["all"])))
                          for case in cli_case_order(lists["all"])])
        else: units.append((executable, None, None, None))
    if set(group.get("suite_discovery", {})) != expected_suites or set(group.get("case_discovery", {})) != expected_cases:
        raise ValueError("CI extra or omitted listing proof")
    if lanes:
        queues = [*lanes, units]
        units = [queue[index] for index in range(max(map(len,queues))) for queue in queues if index < len(queue)]
    roster = [dict(execution_unit(group["name"],roots[exe],module,case["name"] if case else None),
                   index=index, executable=exe, logical_module=card, logical_case=case)
              for index,(exe,module,card,case) in enumerate(units)]
    if len(roster)>1024 or len({row["id"] for row in roster}) != len(roster):
        raise ValueError("CI unit identity roster is duplicate or oversized")
    return roots, assign_execution_unit_owners(roster)


def ci_join_execution_groups(name, directories, output, object_hashes, command=None, compiler=None):
    if len(directories) != CI_SHARD_COUNT or len(set(directories)) != CI_SHARD_COUNT:
        raise ValueError("CI requires four distinct execution shard inputs")
    plans = [ci_read_json(directory/(name+"-test-groups.json"), TEST_GROUP_PLAN_LIMIT) for directory in directories]
    builds = [cargo_build_rows((directory/(name+"-build.stdout")).read_text()) for directory in directories]
    identity = lambda row: json.dumps({key:value for key,value in row.items() if key != "fresh"},sort_keys=True)
    if (any({identity(row) for row in builds[0]} != {identity(row) for row in build} for build in builds[1:])
            or any(len({identity(row) for row in build}) != len(build) for build in builds)
            or any([row.get("name") for row in plan] != list(HEADLESS_TEST_GROUPS) for plan in plans)):
        raise ValueError("CI shard complete Cargo/group graphs differ")
    expected_groups=headless_test_groups(builds[0])
    joined = []
    for cohort,(expected_group,selectors,physical) in zip(zip(*plans),expected_groups):
        left = cohort[0]
        group = left["name"]
        if any(row.get("name")!=expected_group or row.get("test_executables")!=physical for row in cohort):
            raise ValueError("CI shard omitted or added a prepared Cargo root")
        if command is not None:
            host=next(line[6:]for line in compiler.splitlines()if line.startswith("host: "))
            for row,directory in zip(cohort,directories):
                runner=ROOT/"artifacts/coverage"/directory.parent.name/name/"coverage-test-runner"
                logical=[arg for arg in command if arg!="--all-targets"]+["--message-format=json","--config",f'target.{host}.runner='+json.dumps([str(runner)])]+selectors
                if name=="renderer":logical += ["--","--nocapture"]
                if (row.get("logical_command")!=logical or row.get("command")!=logical+(["--"]if"--"not in logical else[])+["--list"]
                        or row.get("runner")!=dict(path=str(runner),sha256=ci_stream_digest(directory/"coverage-test-runner"))):
                    raise ValueError("CI shard Cargo selector, runner or argument context differs")
        roots, roster = ci_expected_units(left, builds[0], directories[0])
        other_units = [ci_expected_units(row, build, directory)
                       for row, build, directory in zip(cohort[1:], builds[1:], directories[1:])]
        expected_digest = hashlib.sha256(json.dumps(roster,sort_keys=True).encode()).hexdigest()
        if (any(type(unit.get("owner"))is not int or type(unit.get("index"))is not int
                or (unit.get("logical_case")is not None and (type(unit["logical_case"].get("ignored"))is not bool
                    or type(unit["logical_case"].get("total_cases"))is not int))for row in cohort for unit in row.get("unit_roster",[]))
                or any(roster != other_roster or {identity(r) for r in roots.values()} != {identity(r) for r in other_roots.values()}
                       for other_roots, other_roster in other_units)
                or any(row.get("unit_roster") != roster or row.get("unit_roster_sha256") != expected_digest for row in cohort)):
            raise ValueError("CI shard full logical rosters differ")
        contexts = [row.get("context_roster") for row in cohort]
        if any(not isinstance(c,dict) or set(c)!=set(roots) for c in contexts):
            raise ValueError("CI shard context roster differs")
        for exe in roots:
            for context in contexts:
                card=context[exe];manifest=Path(roots[exe]["manifest_path"])
                if (set(card)!={"package_id","manifest_path","cwd","argv","captured_context_sha256","captured_environment_sha256","cargo_environment"}
                        or card["package_id"]!=roots[exe]["package_id"]or card["manifest_path"]!=str(manifest)
                        or card["cwd"]!=str(manifest.parent)or card["argv"]!=[exe,*(["--nocapture"]if name=="renderer"else[]),"--list"]
                        or card["cargo_environment"].get("CARGO_MANIFEST_DIR")!=str(manifest.parent)
                        or card["cargo_environment"].get("CARGO_MANIFEST_PATH")!=str(manifest)
                        or any(re.fullmatch('[0-9a-f]{64}',card[key])is None for key in("captured_context_sha256","captured_environment_sha256"))):
                    raise ValueError("CI shard package or runtime context binding differs")
            public = lambda card:{key:value for key,value in card.items() if key not in ("captured_context_sha256","captured_environment_sha256")}
            if any(public(contexts[0][exe]) != public(context[exe]) for context in contexts[1:]):
                raise ValueError("CI shard relevant Cargo contexts differ")
        entries = {}; owners = {}
        for shard,(row,directory) in enumerate(zip(cohort,directories)):
            if (any(type(row.get("ci_shard",{}).get(key))is not int for key in("index","count"))
                    or type(row.get("binary_workers"))is not int or type(row.get("case_workers_per_binary"))is not int
                    or row.get("ci_shard") != dict(index=shard,count=CI_SHARD_COUNT,provisional=True)
                    or row.get("case_workers_per_binary") != 1 or not 1<=row.get("binary_workers",0)<=4):
                raise ValueError("CI shard command/thread admission differs")
            expected_ids = {unit["id"] for unit in roster if unit["owner"]==shard}
            observed = set()
            for entry in row.get("executions",[]):
                index=entry.get("index")
                if type(index)is not int or not 0<=index<len(roster):raise ValueError("CI foreign unit index")
                unit=roster[index];exe=unit["executable"];context=contexts[shard][exe]
                tail=["--nocapture"]if name=="renderer"else[]
                argv=([exe,"--exact",unit["logical_case"]["name"],"--test-threads=1",*tail] if unit["logical_case"] else
                      [exe,*tail]+([unit["identity"]["module"]+"::","--test-threads=1"]if unit["logical_module"]else[]))
                if (unit["id"]not in expected_ids or unit["id"]in observed or entry.get("unit_id")!=unit["id"]
                        or type(entry.get("shard_owner"))is not int or entry.get("shard_owner")!=shard
                        or type(entry.get("returncode"))is not int or entry.get("returncode")!=0
                        or entry.get("argv")!=argv or entry.get("cwd")!=context["cwd"]
                        or entry.get("package_id")!=roots[exe]["package_id"]or entry.get("manifest_path")!=roots[exe]["manifest_path"]
                        or entry.get("command")!=[row["runner"]["path"],*argv]
                        or entry.get("raw_prefix")!=f'{group}-exec-{index:03d}-'
                        or entry.get("environment_overrides")!=dict(RUST_TEST_THREADS="1",LLVM_PROFILE_FILE=str(Path(row["runner"]["path"]).parent/"raw"/(f'{group}-exec-{index:03d}-'+"%p-%m%c.profraw")))
                        or entry.get("removed_internal_environment")!=[CLI_CONTEXT_ENV]
                        or entry.get("label")!=f'tests-{group}-{index:03d}'
                        or any(not isinstance(entry.get(key),str)or re.fullmatch('[0-9a-f]{64}',entry[key])is None for key in("runtime_environment_sha256","captured_context_sha256","captured_environment_sha256"))
                        or entry.get("cargo_environment")!=context["cargo_environment"]
                        or entry.get("captured_context_sha256")!=context["captured_context_sha256"]
                        or entry.get("captured_environment_sha256")!=context["captured_environment_sha256"]
                        or entry.get("executable_sha256_before")!=object_hashes[shard][exe]
                        or entry.get("executable_sha256_after")!=object_hashes[shard][exe]
                        or entry.get("logical_module")!=unit["logical_module"]
                        or entry.get("logical_case")!=unit["logical_case"]):
                    raise ValueError("CI selected unit context, identity or outcome differs")
                observed.add(unit["id"]);owners[unit["id"]]=shard
                channels={}
                for channel in ("stdout","stderr"):
                    path=directory/entry[channel]
                    if path.name!=f'tests-{group}-{index:03d}.'+channel or hashlib.sha256(path.read_bytes()).hexdigest()!=entry[channel+"_sha256"]:
                        raise ValueError("CI unit original channel differs")
                    channels[channel]=path.read_text();ci_copy_file(path,output/path.name)
                result=subprocess.CompletedProcess(argv,0,channels["stdout"],channels["stderr"])
                if unit["logical_case"]:check_cli_case_result(result,unit["logical_case"])
                if unit["logical_module"]:check_scene_module_result(result,unit["logical_module"],unit["logical_module"]["suite_cases"])
                prefix=entry["raw_prefix"]
                if not any(path.stat().st_size for path in (directory/"raw").glob(prefix+"*.profraw")) and not cli_zero_test_harness(channels["stdout"]):
                    raise ValueError("CI selected unit emitted no original RAW")
                entries[index]=dict(entry,source_shard=shard)
            if observed!=expected_ids:raise ValueError("CI shard omitted an assigned execution unit")
        if len(entries)!=len(roster):raise ValueError("CI logical union is incomplete")
        result=dict(left,executions=[entries[index]for index in range(len(roster))])
        result.pop("ci_shard")
        result["ci_shards"]=dict(count=CI_SHARD_COUNT,unit_roster_sha256=expected_digest,execution_owners=owners,
            original_plans={str(i):f'ci-shards/shard{i}/{name}-test-groups.json'for i in range(CI_SHARD_COUNT)})
        for channel in ("stdout","stderr"):
            total=sum((output/entry[channel]).stat().st_size for entry in result["executions"])
            total+=(directories[0]/left["preparation"][channel]).stat().st_size
            total+=sum((directories[0]/proof[variant+"_"+channel]).stat().st_size
                       for key in("suite_discovery","case_discovery")for proof in left.get(key,{}).values()for variant in("all","ignored"))
            if total>64*1024**2:raise ValueError("CI full-cohort runtime channel bound exceeded")
            with(output/f'tests-{group}.{channel}').open("xb")as writer:
                for entry in result["executions"]:
                    with(output/entry[channel]).open("rb")as reader:
                        for block in iter(lambda:reader.read(1024**2),b""):
                            writer.write(block);profile_process.remaining_budget(os.environ,10)
        joined.append(result)
    write_test_group_plan(output/(name+"-test-groups.json"),joined)
    for channel in ("stdout","stderr"):
        (output/("tests."+channel)).write_bytes(b''.join((output/f'tests-{group}.{channel}').read_bytes()for group in HEADLESS_TEST_GROUPS))
    (output/"test-output.log").write_bytes((output/"tests.stdout").read_bytes()+(output/"tests.stderr").read_bytes())
    return joined



class CiStreamTarInfo(tarfile.TarInfo):
    """Refuse malformed headers rather than tarfile's permissive trailing EOF."""
    @classmethod
    def fromtarfile(cls, source):
        return cls._fromtarfile(source)

    @classmethod
    def _fromtarfile(cls, source, *, dircheck=True):
        # Both public and PAX follow-up paths use the strict parser on Python
        # releases with either the public or private stdlib header entry point.
        member = cls.frombuf(source.fileobj.read(tarfile.BLOCKSIZE), source.encoding, source.errors)
        member.offset = source.fileobj.tell() - tarfile.BLOCKSIZE
        return member._proc_member(source)

    @classmethod
    def frombuf(cls, buf, encoding, errors):
        if len(buf) != tarfile.BLOCKSIZE:
            raise ValueError("CI truncated tar header")
        if buf == b"\0" * tarfile.BLOCKSIZE:
            raise tarfile.EOFHeaderError("end of archive")
        try:
            member = super().frombuf(buf, encoding, errors)
        except tarfile.HeaderError:
            raise ValueError("CI malformed tar header") from None
        if member.type not in (tarfile.REGTYPE, tarfile.AREGTYPE, tarfile.XHDTYPE, tarfile.XGLTYPE):
            raise ValueError("CI unsupported object tar member type")
        if member.type in (tarfile.XHDTYPE, tarfile.XGLTYPE) and not 0 < member.size <= 8 * 1024**2:
            raise ValueError("CI tar metadata read bound exceeded")
        return member

    def _proc_pax(self, source):
        try:
            return super()._proc_pax(source)
        except tarfile.HeaderError:
            raise ValueError("CI malformed object PAX header") from None

    def _proc_gnusparse_00(self, *args):
        raise ValueError("CI sparse object archive refused")

    _proc_gnusparse_01 = _proc_gnusparse_00
    _proc_gnusparse_10 = _proc_gnusparse_00


def ci_unpack_objects(directory, payload, work):
    with ci_stage_timing("object_archive_authentication"):
        bundle=payload["object_bundle"];archive=directory/bundle["file"]
        if (bundle["file"]!="objects.tar.zst" or archive.is_symlink()or not archive.is_file()
                or type(bundle.get("bytes"))is not int or not 0<archive.stat().st_size==bundle["bytes"]<=SHARD_ARCHIVE_BYTES):
            raise ValueError("CI object archive identity differs")
        digest=ci_stream_digest(archive)
        if digest!=bundle["sha256"]:raise ValueError("CI object archive digest differs")
    cards=bundle["objects"]
    if (len(cards)>SHARD_OBJECT_LIMIT or len({card["member"]for card in cards})!=len(cards)
            or len({card["path"]for card in cards})!=len(cards) or sum(card["bytes"]for card in cards)>SHARD_OBJECT_BYTES
            or any(card["member"]!=f'object-{i:04d}.elf'or type(card.get("bytes"))is not int or not 0<card["bytes"]<=512*1024**2 for i,card in enumerate(cards))):
        raise ValueError("CI object member allowlist differs")
    expanded_limit=sum(card["bytes"]for card in cards)+8*1024**2
    if shutil.disk_usage(work).free < 2*sum(card["bytes"]for card in cards)+8*1024**3+8*1024**2:
        raise ValueError("CI object expansion initial SSD allocation is insufficient")
    selected={card["member"]:card for card in cards};mapping={};seen=set()
    def consume(descriptor):
        # tarfile buffers ahead: terminal checks must use its stream, not bypass
        # buffered bytes in the supervised reader. Bound PAX before allocation.
        with tarfile.open(fileobj=descriptor,mode="r|",bufsize=1024**2,tarinfo=CiStreamTarInfo)as source:
            for member in source:
                descriptor.check()
                if (member.name not in selected or member.name in seen or not member.isreg()or member.sparse is not None or stat.S_IMODE(member.mode)!=0o500
                        or set(member.pax_headers)-{"mtime","atime","ctime"}
                        or sum(len(str(value))for value in member.pax_headers.values())>4096
                        or member.size!=selected[member.name]["bytes"]):
                    raise ValueError("CI unsafe or extra object archive member")
                card=selected[member.name];target=work/member.name;digest=hashlib.sha256()
                with source.extractfile(member)as reader,target.open("xb")as writer:
                    for block in iter(lambda:reader.read(1024**2),b""):
                        descriptor.check();writer.write(block);digest.update(block);ci_object_guard(target)
                target.chmod(0o500)
                if digest.hexdigest()!=card["sha256"]or shard_object_card(target)!=dict(path=str(target),sha256=card["sha256"],bytes=card["bytes"]):
                    raise ValueError("CI relocated object differs")
                seen.add(member.name);mapping[card["path"]]=target
            if seen!=set(selected):raise ValueError("CI object archive omitted a member")
            # The iterator consumed exactly the first zero header. Require the
            # second, then only block-aligned zero padding through actual EOF.
            if source.fileobj.read(tarfile.BLOCKSIZE)!=b"\0"*tarfile.BLOCKSIZE:
                raise ValueError("CI object archive lacks its complete end marker")
            for block in iter(lambda:source.fileobj.read(1024**2),b""):
                descriptor.check()
                if any(block):raise ValueError("CI object archive has nonzero trailing data")
            if source.fileobj.tell()%tarfile.BLOCKSIZE:
                raise ValueError("CI object archive has truncated trailing padding")
    with ci_stage_timing("object_stream_decode"):
        result=profile_process.run(["zstd","-d","-f","-c",str(archive)],
            cwd=work,env=dict(os.environ),directory=work,label="object-expand",timeout=180,output_limit=1024**2,
            stdout_consumer=consume,stdout_limit=expanded_limit)
        result.check_returncode()
    return mapping


def ci_recovery_projection(proof, current_identity, expected_inputs):
    """Project authenticated original Git inputs; never rewrite retained producer data."""
    recovery = proof.get("recovery")
    if recovery is None:
        return None
    origin = recovery["producer"]
    equivalence = recovery["source_equivalence"]
    commit = origin["source_sha"]
    if (equivalence["baseline_commit"] != commit or proof["source_sha"] != commit
            or equivalence["candidate_commit"] != current_identity["commit"]
            or equivalence["candidate_tree"] != current_identity["tree"]):
        raise ValueError("recovery checkout differs from authenticated Source equivalence")
    tree = run(["git", "rev-parse", commit+"^{tree}"], capture_output=True, text=True).stdout.strip()
    if tree != equivalence["baseline_tree"]:
        raise ValueError("recovery original Git tree differs")
    entries = run(["git", "ls-tree", "-rz", commit], capture_output=True).stdout
    index = bytearray(); digest = hashlib.sha256(); total = 0; hashes = {}; count = 0
    changes = equivalence["changes"]
    for entry in entries.split(b"\0"):
        if not entry:
            continue
        metadata, encoded = entry.split(b"\t", 1)
        mode, kind, oid = metadata.split()
        relative = Path(os.fsdecode(encoded)); name = relative.as_posix()
        if (kind != b"blob" or mode not in (b"100644", b"100755")
                or relative.is_absolute() or ".." in relative.parts or name in hashes):
            raise ValueError("unsafe recovery Git input")
        # Current physical bytes were already authenticated by ci_source_identity;
        # the helper's complete Git closure proves all unchanged blobs and modes.
        body = (run(["git", "show", commit+":"+name], capture_output=True).stdout
                if name in changes else (ROOT/relative).read_bytes())
        total += len(body); count += 1
        if total > 512*1024**2 or count > 20000:
            raise ValueError("recovery Source projection exceeds bound")
        content = hashlib.sha256(body).hexdigest(); hashes[name] = content
        index.extend(mode+b" "+oid+b" 0\t"+encoded+b"\0")
        digest.update(json.dumps([name, mode.decode(), content], separators=(",", ":")).encode()+b"\n")
        profile_process.remaining_budget(os.environ, 120)
    identity = dict(commit=commit, tree=tree, index_sha256=hashlib.sha256(index).hexdigest(),
                    source_sha256=digest.hexdigest(), files=count, bytes=total)
    if not count or not set(expected_inputs) <= hashes.keys():
        raise ValueError("recovery original coverage input roster differs")
    original_inputs = {name: hashes[name] for name in expected_inputs}
    base = origin["coverage_base"]
    if not re.fullmatch(r"[0-9a-f]{40}", base) or base == "0"*40:
        raise ValueError("recovery requires the original concrete coverage base")
    run(["git", "cat-file", "-e", base+"^{commit}"], capture_output=True)
    diff = run(["git", "-c", "core.quotepath=false", "diff", "--no-ext-diff", "--no-renames",
                "--unified=0", base, commit, "--", "*.rs"], capture_output=True).stdout.decode("utf-8")
    return dict(source=identity, run=origin["run_name"], inputs=original_inputs,
                changed={path: sorted(lines) for path, lines in changed_lines(diff).items()}, proof=proof)


def ci_execution_object_selection(payloads, plans):
    """Retain each executed physical object while keeping its logical compiler identity."""
    if len(payloads) != CI_SHARD_COUNT or len(plans) != CI_SHARD_COUNT:
        raise ValueError("CI object selection requires the complete four-shard graph")
    graphs = []
    for payload in payloads:
        graph = {row["path"]: row for row in payload["objects"]}
        if len(graph) != len(payload["objects"]) or len(set(payload["baseline_objects"])) != len(payload["baseline_objects"]):
            raise ValueError("CI duplicate compiler object")
        graphs.append(graph)
        check_test_artifact_profiles(payload["objects"], payload["test_package_profiles"])
    test_paths = {path for group in plans[0] for path in group["test_executables"]}
    if any({path for group in plan for path in group["test_executables"]} != test_paths for plan in plans[1:]):
        raise ValueError("CI prepared test roots differ")
    baseline = {path: graphs[0][path] for path in payloads[0]["baseline_objects"]}
    if not test_paths <= baseline.keys():
        raise ValueError("CI prepared test root is outside the full compiler graph")
    sizes = {}
    for shard, (payload, graph) in enumerate(zip(payloads, graphs)):
        if shard and (set(payload["baseline_objects"]) != set(baseline) or set(graph) != set(baseline)
                or payload.get("finalization") is not None
                or payload["test_package_profiles"] != payloads[0]["test_package_profiles"]):
            raise ValueError("CI full compiler graph or auxiliary ownership differs")
        for path, original in baseline.items():
            row = graph[path]
            if ({k: v for k, v in original.items() if k not in ("sha256", "bytes")}
                    != {k: v for k, v in row.items() if k not in ("sha256", "bytes")}):
                raise ValueError("CI compiler metadata differs")
            if (type(row["bytes"]) is not int or not 0 < row["bytes"] <= 512 * 1024**2
                    or re.fullmatch(r"[0-9a-f]{64}", row["sha256"]) is None
                    or sizes.setdefault(row["sha256"], row["bytes"]) != row["bytes"]):
                raise ValueError("CI physical object digest/size identity differs")
    selected = {}; owners = {}; physical = {}
    def retain(path, shard):
        row = graphs[shard][path]
        identity = (path, row["sha256"], row["bytes"])
        if identity in physical:
            return
        # The alias is an export/transport key only, never an authored Cargo path.
        alias = path if shard == 0 else path + f".ci-shard{shard}-{row['sha256']}"
        if alias in selected or (shard and alias in graphs[0]):
            raise ValueError("CI physical object export alias collision")
        selected[alias] = dict(row, path=alias, original_path=path)
        owners[alias] = shard; physical[identity] = alias
    for shard, (payload, graph, plan) in enumerate(zip(payloads, graphs, plans)):
        runtime = [{key: graph[path][key] for key in ("path", "sha256", "bytes")}
                   for path in sorted(baseline) if graph[path]["profile"]["test"] is False]
        if (payload.get("runtime_objects_before") != runtime
                or payload.get("runtime_objects_after") != runtime):
            raise ValueError("CI prepared child executable closure or runtime identity differs")
        owned_paths = ({entry["executable"] for group in plan for entry in group["executions"]}
                       | {row["path"] for row in runtime})
        transported = payload.get("object_bundle", {}).get("objects", [])
        auditor = (payload.get("finalization") or {}).get("production_auditor") if shard == 0 else None
        auxiliary = {auditor} - set(graph) if auditor else set()
        if (len({card.get("path") for card in transported}) != len(transported)
                or {card.get("path") for card in transported} - set(graph) != auxiliary
                or (shard and {card.get("path") for card in transported} != owned_paths)
                or any({key: card.get(key) for key in ("path", "sha256", "bytes")}
                       != {key: graph[card["path"]][key] for key in ("path", "sha256", "bytes")}
                       for card in transported if card.get("path") in graph)):
            raise ValueError("CI follower transport differs from its executed object set")
        for group in plan:
            for entry in group["executions"]:
                path = entry["executable"]
                if (path not in test_paths or path not in graph
                        or entry.get("executable_sha256_before") != graph[path]["sha256"]
                        or entry.get("executable_sha256_after") != graph[path]["sha256"]):
                    raise ValueError("CI executed binary differs from its owning shard")
        required = set(graph) if shard == 0 else owned_paths
        for path in sorted(required):
            expected = {key: graph[path][key] for key in ("path", "sha256", "bytes")}
            if not any({key: card.get(key) for key in expected} == expected for card in transported):
                raise ValueError("CI selected execution object was not retained by its owner")
            retain(path, shard)
    return list(selected.values()), owners


@contextmanager
def ci_selected_object_mapping(directories, payloads, owners, selected_objects):
    from contextlib import ExitStack
    with ExitStack() as stack:
        mappings = {}
        with ci_stage_timing("selected_object_decode", selected_owners=len(set(owners.values()) | {0})):
            shards = sorted(set(owners.values()) | {0})
            for offset in range(0, len(shards), 2):
                batch = shards[offset:offset + 2]
                expanded = []
                for shard in batch:
                    cards = payloads[shard]["object_bundle"]["objects"]
                    if (len(cards) > SHARD_OBJECT_LIMIT
                            or any(type(card.get("bytes")) is not int
                                   or not 0 < card["bytes"] <= 512 * 1024**2 for card in cards)
                            or sum(card["bytes"] for card in cards) > SHARD_OBJECT_BYTES):
                        raise ValueError("CI object batch allocation exceeds bound")
                    expanded.append(sum(card["bytes"] for card in cards))
                temporary = {shard: stack.enter_context(ci_object_directory("gz-ci-export-"))
                             for shard in batch}
                # Reserve both concurrent expansions before either starts. Earlier
                # batches remain live until coverage consumes the complete mapping.
                allocation = 2 * sum(expanded) + 8 * 1024**3 + 8 * 1024**2
                if shutil.disk_usage(temporary[batch[0]]).free < allocation:
                    raise ValueError("CI object batch initial SSD allocation is insufficient")
                retained = set()
                retained_lock = threading.Lock()
                def unpack(shard):
                    try:
                        return ci_unpack_objects(directories[shard], payloads[shard], temporary[shard])
                    except BaseException as error:
                        if getattr(error, "preserve_profile_workspace", None) == temporary[shard]:
                            with retained_lock:
                                retained.add(temporary[shard])
                        raise
                try:
                    decoded = profile_process.run_many(
                        [lambda shard=shard: unpack(shard) for shard in batch], workers=2)
                except BaseException as error:
                    # The batch joins/reaps its workers before raising one failure.
                    # Preserve every workspace still owned by a binary consumer,
                    # including a sibling whose exception is only an added note.
                    error.preserve_profile_workspaces = tuple(retained)
                    raise
                mappings.update(zip(batch, decoded))
        mapping = dict(mappings[0])
        for row in selected_objects:
            mapping[row["path"]] = mappings[owners[row["path"]]][row["original_path"]]
        yield mapping


def ci_execution_shard_origin(name, shard, proof, original, current):
    """Only the authenticated refreshed core renderer shard uses current inputs."""
    refresh = proof.get("recovery", {}).get("refresh")
    if refresh is None:
        return original
    if (proof.get("cohort") != "core" or refresh.get("profile") != "renderer"
            or type(refresh.get("shard")) is not int or refresh["shard"] != 3
            or refresh.get("role") != "verify-core-renderer (3)"
            or refresh.get("source_sha") != current["source"]["commit"]
            or refresh.get("current_tree") != current["source"]["tree"]
            or refresh.get("run_name") != current["run"]
            or refresh.get("index_sha256") != proof["index_sha256"]["renderer"]["3"]):
        raise ValueError("CI refreshed execution shard identity differs")
    return current if (name, shard) == ("renderer", 3) else original


def aggregate_ci_execution_shards(run_name, inputs, proof, *, renderer_companion=False):
    identity=ci_source_identity();current_identity=identity;sources=production_sources();plan=profile_plan(sources);load_profile_contract()
    names=["renderer"]if renderer_companion else["headless","renderer"]
    if ((identity["commit"]!=proof["source_sha"] and "recovery" not in proof)or proof.get("cohort")!=("companion"if renderer_companion else"core")
            or set(proof["index_sha256"])!=set(names)):
        raise ValueError("CI shard aggregate Source/cohort differs")
    metadata=json.loads(run(["cargo","metadata","--locked","--no-deps","--format-version=1"],capture_output=True,text=True).stdout)
    validate_test_support(metadata)
    local_release_scope.check_inventory(ROOT,metadata,set().union(*(entry[0]for entry in plan.values())))
    expected_sources={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()for paths in sources.values()for p in paths}
    expected_inputs={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()for p in coverage_inputs(metadata)}
    compiler=run(["rustc","-vV"],capture_output=True,text=True).stdout;require_toolchain(compiler,os.environ)
    sysroot=Path(run(["rustc","--print","sysroot"],capture_output=True,text=True).stdout.strip())
    host=next(line[6:]for line in compiler.splitlines()if line.startswith("host: "));llvm=sysroot/"lib/rustlib"/host/"bin"
    changed=changed_sources(sources);current_changed=changed;current_inputs=expected_inputs
    producer_origin=ci_recovery_projection(proof,current_identity,expected_inputs)
    input_run_name=run_name
    if producer_origin is not None:
        identity=producer_origin["source"];input_run_name=producer_origin["run"]
        expected_inputs=producer_origin["inputs"]
        changed={path:set(lines)for path,lines in producer_origin["changed"].items()}
    ordinary_admission=ci_ordinary_input(inputs,input_run_name,proof,identity,expected_verifier_sha=(producer_origin["inputs"]["scripts/verify.py"]if producer_origin else None))if not renderer_companion else None
    if any(set(values)!={str(i) for i in range(CI_SHARD_COUNT)}for values in proof["index_sha256"].values()):raise ValueError("CI shard index proof omitted or added a shard")
    out=ROOT/"artifacts/coverage";out.mkdir(parents=True,exist_ok=True)
    if any(path.name!="ci-resources.log"for path in out.iterdir()):raise ValueError("fresh CI aggregate outputs required")
    indexes={};reports={};zeros={};provenance={}
    for name in names:
        directories=[];payloads=[];profile_indexes=[];file_maps={};profile_out=out/run_name/name;profile_out.mkdir(parents=True)
        with ci_stage_timing("shard_authentication", profile=name):
            for shard in range(CI_SHARD_COUNT):
                origin=ci_execution_shard_origin(name,shard,proof,
                    dict(source=identity,run=input_run_name,inputs=expected_inputs,changed=changed),
                    dict(source=current_identity,run=run_name,inputs=current_inputs,changed=current_changed))
                base=inputs/name/f'shard{shard}'/"coverage";index_path=base/"profile-index.json"
                original=index_path.read_bytes();index=ci_read_json(index_path)
                if (hashlib.sha256(original).hexdigest()!=proof["index_sha256"][name][str(shard)]
                        or index.get("ci_source")!=origin["source"] or index.get("run")!=origin["run"] or index.get("profiles")!=[name]
                        or index.get("rustc")!=compiler or index.get("sources")!=expected_sources or index.get("inputs")!=origin["inputs"]
                        or index.get("changed")!={path:sorted(lines)for path,lines in origin["changed"].items()}
                        or index.get("profile_contracts")!=ci_profile_contracts({name:plan[name]})
                        or index.get("interoperability")!="wire-protocol"or index.get("source_distribution")!="local-physics"
                        or index.get(name+"_test_groups")!=list(HEADLESS_TEST_GROUPS)or index.get("ci_shard_complete")is not True
                        or index.get("ci_component_complete")is not False
                        or any(type(index.get("ci_shard",{}).get(key))is not int for key in("index","count"))
                        or index.get("ci_shard")!=dict(index=shard,count=CI_SHARD_COUNT,state="provisional_execution_only")
                        or ci_artifact_manifest(base)!=index.get("artifact_files")):
                    raise ValueError("CI provisional shard identity or complete artifact bytes differ")
                directory=base/origin["run"]/name;payload=ci_read_json(directory/"shard-execution.json")
                if (payload.get("state")!="CI_PROFILE_EXECUTION_SHARD_COMPLETE"or payload.get("provisional")is not True
                        or payload.get("qualified")is not False or payload.get("accepted")is not False
                        or any(type(payload.get(key))is not int for key in("shard","shard_count","auxiliary_owner"))
                        or(payload.get("shard"),payload.get("shard_count"),payload.get("auxiliary_owner"))!=(shard,CI_SHARD_COUNT,0)
                        or payload.get("test_profile")!=test_profile_policy()or payload.get("rustc")!=compiler
                        or payload.get("sources")!={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()for paths in plan[name][0].values()for p in paths}
                        or payload.get("groups_sha256")!=hashlib.sha256((directory/(name+"-test-groups.json")).read_bytes()).hexdigest()):
                    raise ValueError("CI execution-only shard did not close current Source/roster")
                directories.append(directory);payloads.append(payload);profile_indexes.append(index);file_maps[str(shard)]={}
                original_out=profile_out/"ci-shards"/f'shard{shard}';original_out.mkdir(parents=True)
                for relative,card in index["artifact_files"].items():
                    source=base/relative
                    if source.is_relative_to(directory)and source.name!="objects.tar.zst":
                        local=source.relative_to(directory)
                        if source.is_relative_to(directory/"raw"):
                            continue
                        if re.fullmatch(r'tests-(cli|primary|scene)-[0-9]+\.(stdout|stderr)',source.name):
                            file_maps[str(shard)][local.as_posix()]=local.as_posix();continue
                        if shard==0 and (any(part.endswith("-discovery-raw")for part in local.parts)or source.name=="pressure-prepared"):
                            file_maps[str(shard)][local.as_posix()]=local.as_posix();continue
                        target=original_out/local;ci_copy_file(source,target,card)
                        file_maps[str(shard)][local.as_posix()]=target.relative_to(profile_out).as_posix()
                (original_out/"profile-index.json").write_bytes(original)
        with ci_stage_timing("execution_graph_validation", profile=name):
            selected_objects,object_owners=ci_execution_object_selection(payloads,
                [ci_read_json(directory/(name+"-test-groups.json"),TEST_GROUP_PLAN_LIMIT) for directory in directories])
        # Canonical auxiliary/build/discovery originals come from their declared owner.
        for source in directories[0].rglob("*"):
            if source.is_file()and source.name not in("objects.tar.zst","shard-execution.json",name+"-test-groups.json","test-output.log","tests.stdout","tests.stderr")and not source.is_relative_to(directories[0]/"raw")and not re.fullmatch(r'tests-(cli|primary|scene)(?:-[0-9]+)?\.(stdout|stderr)',source.name):
                ci_copy_file(source,profile_out/source.relative_to(directories[0]))
        object_hashes=[{row["path"]:row["sha256"]for row in payload["objects"]}for payload in payloads]
        groups=ci_join_execution_groups(name,directories,profile_out,object_hashes,plan[name][1],compiler)
        raw_out=profile_out/"raw";raw_out.mkdir();raw_map={}
        for shard,directory in enumerate(directories):
            for source in sorted((directory/"raw").glob("*.profraw")):
                match=re.fullmatch(r'(.*?)([0-9]+-[0-9]+(?:_[0-9]+)?\.profraw)',source.name)
                if match is None:raise ValueError("CI RAW name cannot be namespaced safely")
                target=raw_out/(match[1]+f'shard{shard}-'+match[2]);card=ci_copy_file(source,target)
                raw_map[target.name]=dict(shard=shard,original=source.name,**card)
                file_maps[str(shard)]["raw/"+source.name]="raw/"+target.name
        final=payloads[0]["finalization"]
        if not isinstance(final,dict):raise ValueError("CI auxiliary leader did not complete")
        with ci_selected_object_mapping(directories,payloads,object_owners,selected_objects) as mapping:
            with ci_stage_timing("decoded_object_validation", profile=name):
                if any(shard_object_card(mapping[row["path"]])!=dict(path=str(mapping[row["path"]]),sha256=row["sha256"],bytes=row["bytes"])for row in selected_objects):
                    raise ValueError("CI object transport does not cover execution graph")
            artifacts=[dict(executable=row["path"],package_id=row["package_id"],target=row["target"],profile=row["profile"],features=row["features"])for row in selected_objects]
            reports[name],zeros[name]=finish_profile_coverage(name,plan[name][0],plan[name][1],profile_out,changed,llvm,compiler,
                [row["path"]for row in selected_objects],artifacts,payloads[0]["gpu_module_ownership"],final["early"],
                payloads[0]["sources"],mapping[final["facade_audit"]]if final["facade_audit"]else None,
                mapping[final["proto_audit"]]if final["proto_audit"]else None,final["proto_proof"],final["proto_evidence"],
                mapping[final["production_auditor"]]if final["production_auditor"]else None,final["auditor_source_hash"],
                final["prepared_executables"],coverage_objects=mapping,package_profiles=payloads[0]["test_package_profiles"],logical_auditors=final)
        ci_shards=dict(count=CI_SHARD_COUNT,auxiliary_owner=0,upstream=proof,raw_files=raw_map,
            input_indexes={str(i):dict(sha256=proof["index_sha256"][name][str(i)],path=f'ci-shards/shard{i}/profile-index.json')for i in range(CI_SHARD_COUNT)},
            object_bundle=payloads[0]["object_bundle"],object_bundle_retained_in_producer=True,original_file_map=file_maps,
            execution_object_owners={row["path"]:dict(shard=object_owners[row["path"]],original_path=row["original_path"],sha256=row["sha256"],bytes=row["bytes"])for row in selected_objects},
            execution_object_bundles={str(shard):payloads[shard]["object_bundle"]for shard in sorted(set(object_owners.values())-{0})},
            original_groups={str(i):f'ci-shards/shard{i}/{name}-test-groups.json'for i in range(CI_SHARD_COUNT)},
            execution_units={row["name"]:dict(roster_sha256=row["unit_roster_sha256"],owners=row["ci_shards"]["execution_owners"])for row in groups})
        evidence=ci_read_json(profile_out/"evidence.json");evidence["ci_shards"]=ci_shards;(profile_out/"evidence.json").write_text(json.dumps(evidence,indent=2)+"\n")
        provenance[name]=ci_shards;indexes[name]=profile_indexes[0]
        if name=="headless":
            for filename in("test-output.log","evidence.json","summary.json"):
                ci_copy_file(profile_out/filename,out/filename)
        # The headless owner alone carries the mandatory runtime qualifiers.
        if name=="headless":
            base=inputs/name/"shard0/coverage"
            for relative,card in indexes[name]["artifact_files"].items():
                if relative.startswith(("rapier-runtime/","python-wire-client/")):ci_copy_file(base/relative,out/relative,card)
    summaries=({"renderer":check_coverage(reports["renderer"],plan["renderer"][0],zeros["renderer"])}if renderer_companion else check_profile_reports(plan,reports,zeros))
    result=dict(indexes[names[0]],profiles=names,profile_contracts=ci_profile_contracts({name:plan[name]for name in names}),
        ci_component_complete=True,ci_shards=provenance,ci_aggregate=dict(upstream=proof,workloads_replayed=False,all_execution_units_exactly_once=True))
    result.pop("ci_shard",None);result.pop("ci_shard_complete",None)
    for name in names:result[name+"_test_groups"]=list(HEADLESS_TEST_GROUPS)
    if not renderer_companion:
        relative,files=ordinary_admission;ordinary=ROOT/"artifacts/verification/ordinary";ordinary.mkdir(parents=True)
        cards={}
        for key,(source,card)in files.items():ci_copy_file(source,ordinary/key,card);cards["verification/ordinary/"+key]=card
        result["ci_aggregate"]["ordinary"]=dict(guardian=dict(path="verification/ordinary/"+relative,**files[relative][1]),source=identity,artifact_files=cards)
    if producer_origin is not None:
        result.update(ci_source=current_identity,run=run_name,inputs=current_inputs,
                      changed={path:sorted(lines)for path,lines in current_changed.items()})
        result["ci_aggregate"]["producer_origin"]=producer_origin
    if ci_source_identity()!=current_identity:raise ValueError("CI aggregate Source changed")
    result["artifact_files"]=ci_artifact_manifest(out);(out/"profile-index.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(summaries,indent=2))

def aggregate_ci_profiles(run_name, inputs, *, renderer_companion=False):
    ci_profile_run_name(run_name)
    proof = ci_current_inputs_proof(os.environ)  # Authenticate BEFORE reading inputs.
    caller=proof.get("recovery",{}).get("current",proof)
    if run_name != f"profiles-ci-{caller['run_id']}-{caller['attempt']}":
        raise ValueError("CI run name differs from authenticated current caller")
    if any(isinstance(value, dict) for value in proof["index_sha256"].values()):
        return aggregate_ci_execution_shards(run_name, inputs, proof, renderer_companion=renderer_companion)
    if renderer_companion:
        raise ValueError("companion aggregation requires both authenticated execution shards")
    identity = ci_source_identity()
    if identity["commit"] != proof["source_sha"]:
        raise ValueError("CI aggregate Source differs from authenticated checkout")
    sources = production_sources(); plan = profile_plan(sources); load_profile_contract()
    metadata = json.loads(run(["cargo", "metadata", "--locked", "--no-deps", "--format-version=1"],
                              capture_output=True, text=True).stdout)
    validate_test_support(metadata)
    local_release_scope.check_inventory(ROOT, metadata, set().union(*(p[0] for p in plan.values())))
    expected_sources = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                        for paths in sources.values() for p in paths}
    expected_inputs = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in coverage_inputs(metadata)}
    compiler = run(["rustc", "-vV"], capture_output=True, text=True).stdout
    require_toolchain(compiler, os.environ)
    changed = {path: sorted(lines) for path, lines in changed_sources(sources).items()}
    if inputs.is_symlink() or inputs.resolve() != inputs or not inputs.is_dir():
        raise ValueError("unsafe CI input directory")
    ordinary_result, ordinary_files = ci_ordinary_input(inputs, run_name, proof, identity)
    indexes = {}; original_indexes = {}; roots = {}; combined_files = {}
    for name in ("headless", "renderer"):
        base = inputs / name / "coverage"
        path = base / "profile-index.json"
        if path.is_symlink() or path.resolve() != path or not path.is_file():
            raise ValueError("unsafe CI input profile index")
        if path.stat().st_size > 16 * 1024**2:
            raise ValueError("CI input index exceeds its metadata bound")
        original = path.read_bytes()
        if hashlib.sha256(original).hexdigest() != proof["index_sha256"][name]:
            raise ValueError("CI input index differs from authenticated producer output")
        index = json.loads(original)
        if (index.get("run") != run_name or index.get("profiles") != [name]
                or index.get("ci_component_complete") is not True
                or index.get("ci_source") != identity or index.get("sources") != expected_sources
                or index.get("inputs") != expected_inputs or index.get("rustc") != compiler
                or index.get("changed") != changed or index.get("source_distribution") != "local-physics"
                or index.get("interoperability") != "wire-protocol"
                or index.get("profile_contracts") != ci_profile_contracts({name: plan[name]})
                or index.get(name + "_test_groups") != list(HEADLESS_TEST_GROUPS)):
            raise ValueError("CI input Source/compiler/profile graph differs")
        actual_files = ci_artifact_manifest(base)
        if actual_files != index.get("artifact_files") or not actual_files:
            raise ValueError("CI input artifact bytes or complete roster differs")
        for relative, record in actual_files.items():
            if relative in combined_files:
                raise ValueError("CI profile input artifacts overlap")
            if Path(relative).parts[:2] == (run_name, "renderer" if name == "headless" else "headless"):
                raise ValueError("CI producer contains a foreign profile")
            combined_files[relative] = (base / relative, record)
        indexes[name] = index; original_indexes[name] = original; roots[name] = base / run_name / name
    out = ROOT / "artifacts/coverage"
    for path in (ROOT, ROOT / "artifacts", out):
        if path.is_symlink() or path.resolve() != path:
            raise ValueError("unsafe CI aggregate output path")
        if path.exists():
            info = path.lstat()
            if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid():
                raise ValueError("unsafe CI aggregate output directory")
        elif path == ROOT:
            raise ValueError("missing CI Source root")
        else:
            path.mkdir(mode=0o700)  # Only after each existing ancestor was admitted.
    if any(p.name != "ci-resources.log" for p in out.iterdir()):
        raise ValueError("fresh CI aggregate output required")
    ordinary_out = ROOT / "artifacts/verification/ordinary"
    verification = ordinary_out.parent
    if verification.is_symlink() or verification.resolve() != verification:
        raise ValueError("unsafe CI ordinary aggregate output")
    if verification.exists():
        info = verification.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid():
            raise ValueError("unsafe CI ordinary aggregate output")
    else:
        verification.mkdir(mode=0o700)
    if os.path.lexists(ordinary_out):
        raise ValueError("fresh CI ordinary aggregate output required")
    ordinary_out.mkdir(mode=0o700)
    ordinary_cards = {}
    for relative, (source, record) in ordinary_files.items():
        target = ordinary_out / relative; target.parent.mkdir(parents=True, exist_ok=True)
        with source.open("rb") as reader, target.open("xb") as writer:
            shutil.copyfileobj(reader, writer, 1024 * 1024)
        with target.open("rb") as stream:
            installed = hashlib.file_digest(stream, "sha256").hexdigest()
        if target.stat().st_size != record["bytes"] or installed != record["sha256"]:
            raise ValueError("ordinary CI artifact changed during byte-exact installation")
        ordinary_cards["verification/ordinary/" + relative] = record
        profile_process.remaining_budget(os.environ)
    # Install unchanged files at their ORIGINAL deterministic absolute paths.
    for relative, (source, record) in combined_files.items():
        target = out / relative; target.parent.mkdir(parents=True, exist_ok=True)
        with source.open("rb") as reader, target.open("xb") as writer:
            shutil.copyfileobj(reader, writer, 1024 * 1024)
        with target.open("rb") as stream:
            installed = hashlib.file_digest(stream, "sha256").hexdigest()
        if target.stat().st_size != record["bytes"] or installed != record["sha256"]:
            raise ValueError("CI artifact changed during byte-exact installation")
        profile_process.remaining_budget(os.environ)
    reports = {}; zeros = {}
    for name in ("headless", "renderer"):
        reports[name], zeros[name] = ci_check_profile(name, out / run_name / name, indexes[name], plan, changed)
    summaries = check_profile_reports(plan, reports, zeros)
    if ci_source_identity() != identity:
        raise ValueError("CI aggregate Source changed during validation")
    index = dict(indexes["headless"], profiles=["headless", "renderer"],
                 profile_contracts=ci_profile_contracts(plan),
                 renderer_test_groups=indexes["renderer"]["renderer_test_groups"],
                 ci_aggregate=dict(upstream=proof, workloads_replayed=False,
                                   producer_index_sha256=proof["index_sha256"],
                                   ordinary=dict(guardian=dict(path="verification/ordinary/" + ordinary_result,
                                       **ordinary_files[ordinary_result][1]), source=identity,
                                       artifact_files=ordinary_cards)))
    originals = out / "ci-input-indexes"; originals.mkdir()
    for name, original in original_indexes.items():
        (originals / (name + ".json")).write_bytes(original)
    index["artifact_files"] = ci_artifact_manifest(out)
    (out / "profile-index.json").write_text(json.dumps(index, indent=2) + "\n")
    print(json.dumps(summaries, indent=2))


def coverage_inputs(metadata):
    members = set(metadata["workspace_members"])
    manifests = [Path(package["manifest_path"]) for package in metadata["packages"]
                 if package["id"] in members]
    audit_root = ROOT / "tools/coverage-audit"
    audit_sources = [audit_root / "Cargo.toml", audit_root / "Cargo.lock",
                     *sorted((audit_root / "src").rglob("*.rs")), *sorted((audit_root / "tests").rglob("*.rs"))]
    inputs = list(dict.fromkeys([*audit_sources, ROOT / "Cargo.toml", ROOT / "Cargo.lock", ROOT / "rust-toolchain.toml",
                                 ROOT / ".cargo/config.toml",
                                 *[ROOT / name for name in WIRE_HELPER_INPUTS],
                                 *python_wire_inputs(ROOT),
                                 ROOT / "scripts/rustc-coverage.py", ROOT / "scripts/verify.py", ROOT / "scripts/profile_process.py",
                                 ROOT / "scripts/coverage-test-runner.rs", ROOT / "scripts/local_scene_courses.py",
                                 *local_scene_courses.sources(ROOT),
                                 ROOT / "crates/gz-physics-gpu/tests/hardware_qualification.rs",
                                 ROOT / "crates/gz-sim-server/tests/gpu_commanded_tool.rs",
                                 ROOT / "crates/gz-sim-server/tests/private/gpu_control.rs",
                                 ROOT / "examples/gpu_commanded_tool_world.sdf",
                                 *local_release_scope.inputs(ROOT),
                                 ROOT / "planning/coverage-profiles.json", *scene_suite_inputs(ROOT), ROOT / "scripts/proto_inputs.py",
                                 ROOT / proto_inputs.AUDITOR,
                                 ROOT / "crates/gz-sim-proto/schema-source.json",
                                 ROOT / "crates/gz-sim-proto/schemas/manifest.json",
                                 ROOT / "third_party/prost-derive-0.14.4/Cargo.toml",
                                 ROOT / "third_party/prost-derive-0.14.4/LICENSE",
                                 *sorted((ROOT / "third_party/prost-derive-0.14.4/src").rglob("*.rs")),
                                 ROOT / "third_party/rapier3d-f64-0.36.1/Cargo.toml",
                                 ROOT / "third_party/rapier3d-f64-0.36.1/LICENSE",
                                 *sorted((ROOT / "third_party/rapier3d-f64-0.36.1/src").rglob("*.rs")),
                                 *sorted((ROOT / "crates/gz-sim-proto/schemas").rglob("*.proto")),
                                 ROOT / "tests/support/render-fixtures/src/bin/source_audit.rs", *manifests]))
    return inputs


def coverage_wrapper():
    wrapper = ROOT / "scripts/rustc-coverage.py"
    digest = hashlib.sha256(wrapper.read_bytes()).hexdigest()
    wrapper_cache = build_target("wrappers")
    wrapper_cache.mkdir(parents=True, exist_ok=True)
    executable = wrapper_cache / f"rustc-coverage-{digest}"
    if not executable.exists():
        descriptor, temporary = tempfile.mkstemp(prefix=".wrapper-", dir=wrapper_cache)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(wrapper.read_bytes())
                stream.flush()
                os.fchmod(stream.fileno(), 0o755)
            # Publish complete bytes without overwriting another producer. A
            # concurrent qualifier can only observe the complete immutable file.
            try:
                os.link(temporary, executable)
            except FileExistsError:
                pass
        finally:
            os.unlink(temporary)
    if (executable.is_symlink() or executable.resolve() != executable
            or executable.read_bytes() != wrapper.read_bytes()
            or not executable.stat().st_mode & 0o111):
        raise ValueError("cached compiler wrapper differs from current Source")
    return executable


def execute_coverage_profiles(selected, execute, before_headless=None):
    def ordered(name, crates, command):
        if name == "headless" and before_headless is not None:
            before_headless()
        return execute(name, crates, command)
    return profile_process.run_many([
        lambda name=name, crates=crates, command=command: ordered(name, crates, command)
        for name, (crates, command) in selected.items()], workers=2)


def coverage(changed_file=None, *, renderer_companion=False, ci_profile=None, ci_run_name=None, before_headless=None):
    if (ci_profile not in (None, "headless", "renderer")
            or (ci_profile is not None and (renderer_companion or ci_run_name is None))):
        raise ValueError("invalid CI coverage profile selection")
    if ci_run_name is not None:
        ci_profile_run_name(ci_run_name)
    if before_headless is not None and (not callable(before_headless) or renderer_companion or ci_profile is not None):
        raise ValueError("headless prerequisite is only an internal complete-profile dependency")
    out = ROOT / "artifacts/coverage"
    out.mkdir(parents=True, exist_ok=True)
    load_profile_contract()
    metadata = json.loads(run(["cargo", "metadata", "--locked", "--no-deps", "--format-version=1"],
                              capture_output=True, text=True).stdout)
    validate_test_support(metadata)
    sources = production_sources()
    plan = profile_plan(sources)
    local_release_scope.check_inventory(ROOT, metadata, set().union(*(group[0] for group in plan.values())))
    selected = ({ci_profile: plan[ci_profile]} if ci_profile else
                {"renderer": plan["renderer"]} if renderer_companion else plan)
    ci_identity = ci_source_identity() if ci_run_name is not None else None
    check_headless_dependencies()
    changed = json.loads(Path(changed_file).read_text()) if changed_file else changed_sources(sources)
    executable = coverage_wrapper()
    sysroot = Path(run(["rustc", "--print", "sysroot"], capture_output=True, text=True).stdout.strip())
    version = run(["rustc", "-vV"], capture_output=True, text=True).stdout
    require_toolchain(version, os.environ)
    hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
              for paths in sources.values() for path in paths}
    metadata = json.loads(run(["cargo", "metadata", "--locked", "--no-deps", "--format-version=1"],
                              capture_output=True, text=True).stdout)
    audit_root = ROOT / "tools/coverage-audit"
    inputs = coverage_inputs(metadata)
    input_hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in inputs}
    host = next(line.split(": ", 1)[1] for line in version.splitlines() if line.startswith("host: "))
    llvm = sysroot / "lib/rustlib" / host / "bin"
    if ci_run_name is None:
        run_dir = Path(tempfile.mkdtemp(prefix="profiles-", dir=out))
    else:
        ci_profile_run_name(ci_run_name)
        run_dir = out / ci_run_name
        run_dir.mkdir(mode=0o700)  # Never combine with an old/partial invocation.
    index = {"run": run_dir.name, "profiles": sorted(selected), "rustc": version,
             "source_distribution": "local-physics",
             "sources": hashes, "inputs": input_hashes,
             "physics_hardware_adapter": os.environ.get("GZ_GPU_ADAPTER") or None,
             "interoperability": "wire-protocol"}
    for name, (crates, _) in selected.items():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            index[f"{name}_test_groups"] = list(HEADLESS_TEST_GROUPS)
    (out / "profile-index.json").write_text(json.dumps(index, indent=2) + "\n")
    audit_target = build_target("production-coverage-audit")
    audit_args = ["--locked", "--release", "--manifest-path", str(audit_root / "Cargo.toml"), "--target-dir", str(audit_target)]
    if (ci_execution_shard() is None or ci_execution_shard()[0] == 0):
        run(["cargo", "test", *audit_args])
        run(["cargo", "build", *audit_args])
    auditor = audit_target / "release/gz-production-coverage-audit"
    reports, zero_sources = {}, {}
    def execute_profile(name, crates, command):
        return profile_coverage(name, crates, command, run_dir / name, changed, executable, llvm, version,
                                production_auditor=auditor)
    # Profiles have separate Cargo targets, fresh RAW directories and evidence.
    # Their feature graphs never compete for the same Cargo build lock.
    results = execute_coverage_profiles(selected, execute_profile, before_headless)
    if ci_execution_shard() is not None:
        if ci_identity is None or ci_source_identity() != ci_identity:
            raise ValueError("CI shard requires unchanged authenticated checkout")
        index.update(ci_source=ci_identity, profile_contracts=ci_profile_contracts(selected),
            changed={path: sorted(lines) for path, lines in changed.items()},
            ci_shard=dict(index=ci_execution_shard()[0], count=CI_SHARD_COUNT, state="provisional_execution_only"),
            ci_component_complete=False)
        (out / "profile-index.json").write_text(json.dumps(index, indent=2)+"\n")
        print(json.dumps({"provisional_execution_only":True,"shard":ci_execution_shard()[0],"qualified":False}))
        return
    for name, (report, proof) in zip(selected, results):
        reports[name] = report
        if proof:
            zero_sources[name] = proof
    if renderer_companion or ci_profile is not None:
        selected_name = next(iter(selected))
        summaries = {selected_name: check_coverage(reports[selected_name], plan[selected_name][0],
                                                     zero_sources.get(selected_name, frozenset()))}
    else:
        summaries = check_profile_reports(plan, reports, zero_sources)
    final_hashes = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                    for paths in sources.values() for path in paths}
    final_inputs = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in inputs}
    if hashes != final_hashes or input_hashes != final_inputs:
        raise ValueError("workspace sources or verification inputs changed between profiles")
    # Keep legacy headless evidence paths intact for existing staged consumers.
    if "headless" in selected:
        for filename in ("test-output.log", "evidence.json", "summary.json"):
            (out / filename).write_bytes((run_dir / "headless" / filename).read_bytes())
    if ci_run_name is not None:
        if ci_source_identity() != ci_identity:
            raise ValueError("current CI Source changed during verification")
        index.update(ci_source=ci_identity, profile_contracts=ci_profile_contracts(selected),
                     changed={path: sorted(lines) for path, lines in changed.items()})
        (out / "profile-index.json").write_text(json.dumps(index, indent=2) + "\n")
    print(json.dumps(summaries, indent=2))


def validate_snapshot(tree, candidate, *, outputs=False):
    """Require raw staged bytes before executing the exported verifier."""
    algorithm = run(["git", "rev-parse", "--show-object-format"], capture_output=True, text=True).stdout.strip()
    expected = set()
    for entry in run(["git", "ls-tree", "-rzt", tree], capture_output=True).stdout.split(b"\0"):
        if not entry:
            continue
        metadata, name = entry.split(b"\t", 1)
        mode, kind, oid = metadata.split()
        relative = os.fsdecode(name)
        expected.add(relative)
        path = candidate / relative
        if kind == b"tree":
            if not path.is_dir() or path.is_symlink():
                raise ValueError("exported directory differs from staged tree")
            continue
        if kind != b"blob":
            raise ValueError("unsupported non-blob staged input")
        if mode == b"120000" and path.is_symlink():
            data = os.fsencode(os.readlink(path))
        elif mode in (b"100644", b"100755") and path.is_file() and not path.is_symlink():
            if bool(path.stat().st_mode & 0o100) != (mode == b"100755"):
                raise ValueError("exported executable mode differs from staged tree")
            data = path.read_bytes()
        else:
            raise ValueError("exported file type differs from staged tree")
        actual = hashlib.new(algorithm, f"blob {len(data)}\0".encode() + data).hexdigest()
        if actual != oid.decode():
            raise ValueError(f"exported blob differs from staged tree: {relative}")
    actual_paths = set()
    for base, directories, files in os.walk(candidate, followlinks=False):
        parent = Path(base)
        for name in list(directories):
            path = parent / name; relative = path.relative_to(candidate)
            if outputs and (relative.parts[0] in ("artifacts", "target") or name == "__pycache__"):
                if path.is_symlink() or path.resolve() != path or path.stat().st_uid != os.getuid():
                    raise ValueError("unsafe generated snapshot directory")
                directories.remove(name)
                continue
            actual_paths.add(str(relative))
        actual_paths.update(str((parent/name).relative_to(candidate)) for name in files)
    if actual_paths != expected:
        raise ValueError("exported paths differ from staged tree")


def export_snapshot(tree, candidate):
    candidate.mkdir()
    with tempfile.TemporaryDirectory(prefix="gz-sim-export-index-") as directory:
        env = dict(os.environ, GIT_INDEX_FILE=str(Path(directory) / "index"))
        run(["git", "read-tree", tree], env=env)
        run(["git", "checkout-index", "--all", f"--prefix={candidate}/"], env=env)
    validate_snapshot(tree, candidate)


def retain_profile_file(source, target):
    """Retain completed bytes without duplicating their same-filesystem storage."""
    import errno
    source, target = Path(source), Path(target)
    profile_process.remaining_budget(os.environ)
    if source.resolve() != source or target.parent.resolve() != target.parent or os.path.lexists(target):
        raise ValueError("unsafe or nonfresh retained profile path")
    before = source.lstat()
    if not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid() or before.st_nlink != 1:
        raise ValueError("unsafe retained profile source")
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.parent.resolve() != target.parent or not target.parent.is_dir():
        raise ValueError("unsafe retained profile directory")
    def digest(stream, writer=None):
        result = hashlib.sha256(); count = 0
        for block in iter(lambda: stream.read(1024**2), b""):
            profile_process.remaining_budget(os.environ)
            count += len(block)
            if count > before.st_size:
                raise ValueError("retained profile source grew")
            result.update(block)
            if writer is not None and writer.write(block) != len(block):
                raise ValueError("short retained profile copy")
        if count != before.st_size:
            raise ValueError("retained profile source shrank")
        return result.hexdigest()
    with os.fdopen(os.open(source, os.O_RDONLY | os.O_NOFOLLOW), "rb") as stream:
        if ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before):
            raise ValueError("retained profile descriptor changed")
        expected = digest(stream)
        if (ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before)
                or ci_file_identity(source.lstat()) != ci_file_identity(before)):
            raise ValueError("retained profile source changed")
        try:
            os.link(source, target, follow_symlinks=False)
        except OSError as error:
            if error.errno != errno.EXDEV:
                raise  # Permissions, collisions and unsupported operations fail closed.
            with os.fdopen(os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                                   stat.S_IMODE(before.st_mode)), "wb") as writer:
                stream.seek(0)
                copied = digest(stream, writer)
                writer.flush()
                os.fchmod(writer.fileno(), stat.S_IMODE(before.st_mode))
                written = os.fstat(writer.fileno())
            if (copied != expected or ci_file_identity(source.lstat()) != ci_file_identity(before)
                    or ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(before)):
                raise ValueError("retained profile source changed during cross-device copy")
            final = target.lstat()
            if (ci_file_identity(final) != ci_file_identity(written)
                    or not stat.S_ISREG(final.st_mode) or final.st_uid != os.getuid() or final.st_nlink != 1
                    or final.st_size != before.st_size or stat.S_IMODE(final.st_mode) != stat.S_IMODE(before.st_mode)):
                raise ValueError("retained profile copy changed")
        else:
            linked = os.fstat(stream.fileno())
            # This operation changes only the original inode's link count/ctime.
            unchanged = lambda value: (value.st_dev, value.st_ino, value.st_mode, value.st_uid,
                                       value.st_gid, value.st_size, value.st_mtime_ns)
            if (unchanged(linked) != unchanged(before) or linked.st_nlink != 2
                    or ci_file_identity(source.lstat()) != ci_file_identity(linked)
                    or ci_file_identity(target.lstat()) != ci_file_identity(linked)):
                raise ValueError("retained profile hard-link identity changed")
            # Rehash the linked inode: same-size writes with restored mtime during
            # link creation must not be confused with this operation's ctime change.
            stream.seek(0)
            if (digest(stream) != expected or ci_file_identity(os.fstat(stream.fileno())) != ci_file_identity(linked)
                    or ci_file_identity(source.lstat()) != ci_file_identity(linked)
                    or ci_file_identity(target.lstat()) != ci_file_identity(linked)):
                raise ValueError("retained profile hard-link bytes changed")
    profile_process.remaining_budget(os.environ)
    return expected


def retain_profile_evidence(candidate, output, hashes, missing):
    """Retain separate completed raw evidence, rejecting aliases and missing files."""
    coverage = candidate / "artifacts/coverage"
    index = coverage / "profile-index.json"
    if index.is_symlink():
        raise ValueError("unsafe profile index")
    if not index.exists():
        return  # Older staged callers can still retain their legacy evidence.
    if not index.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe profile index")
    index_bytes = index.read_bytes()
    data = json.loads(index_bytes)
    run_name = data.get("run", "")
    if not (re.fullmatch(r"profiles-[a-z0-9_]+", run_name) or re.fullmatch(r"profiles-ci-[1-9][0-9]*-[1-9][0-9]*", run_name)) or data.get("profiles") != ["headless", "renderer"]:
        raise ValueError("invalid staged profile index")
    hashes["profile-index.json"] = retain_profile_file(index, output / "profile-index.json")
    if hashes["profile-index.json"] != hashlib.sha256(index_bytes).hexdigest():
        raise ValueError("staged profile index changed during retention")
    contract_path = candidate / "planning/coverage-profiles.json"
    if contract_path.is_file():
        if contract_path.is_symlink() or not contract_path.resolve().is_relative_to(candidate.resolve()):
            raise ValueError("unsafe staged coverage contract")
        contract = json.loads(contract_path.read_text())
        if contract.get("version") == 2:
            if (contract.get("interoperability") != "wire-protocol"
                    or data.get("interoperability") != "wire-protocol"):
                missing.append("wire-protocol interoperability contract")
            if "zenoh_reference" in data:
                raise ValueError("retired C++ interoperability evidence is not a current wire profile")
    local_product = (candidate / "scripts/local_release_scope.py").is_file() or data.get("source_distribution") is not None
    if local_product:
        if (data.get("source_distribution") != "local-physics" or not contract_path.is_file()
                or contract.get("source_distribution") != "local-physics"):
            raise ValueError("staged local source distribution or its index differs")
        for filename in ["scripts/local_release_scope.py", local_release_scope.CASE_FILE,
                         local_release_scope.GPU_REFERENCE, *local_release_scope.PORT_INPUTS]:
            if data.get("inputs", {}).get(filename) != local_release_scope.digest(candidate / filename):
                raise ValueError(f"staged local input differs: {filename}")
    for source in ("scripts/profile_process.py", "scripts/coverage-test-runner.rs", "scripts/local_scene_courses.py",
                   *WIRE_HELPER_INPUTS, *[str(path.relative_to(candidate)) for path in python_wire_inputs(candidate)]):
        helper = candidate / source
        required_wire = (source in WIRE_HELPER_INPUTS and contract_path.is_file()
                         and contract.get("interoperability") == "wire-protocol")
        if source not in data.get("inputs", {}) and not os.path.lexists(helper) and not required_wire:
            continue
        if (helper.is_symlink() or not helper.is_file()
                or not helper.resolve().is_relative_to(candidate.resolve())):
            missing.append(f"{helper.stem} source input")
        elif data.get("inputs", {}).get(source) != hashlib.sha256(helper.read_bytes()).hexdigest():
            missing.append(f"{helper.stem} input binding")
    grouped_sources = {Path(path).parts[1] for path in data.get("sources", {})
                       if path.startswith("crates/") and len(Path(path).parts) > 2}
    require_groups = {"gz-sim-cli", "gz-sim-scene"} <= grouped_sources
    for profile in data["profiles"]:
        base = coverage / run_name / profile
        required = ["test-output.log", "coverage.json", "coverage.lcov", "summary.json",
                    "evidence.json", "merged.profdata", "proto-generated.json",
                    "proto-facade-audit.json", "proto-facade-audit-output.log", "proto-generated.rs", "proto-descriptor.pb", "proto-coverage.json", "coverage-unfiltered.lcov"]
        if (contract_path.is_file()
                and "package_opt_levels" in contract.get("test_profile", {})):
            required.append("cargo-metadata.json")
        if local_product:
            required.extend(local_release_scope.receipt_files(candidate, base, profile))
        early_files = ["early-pressure.json", "pressure-prepared",
                       f"{profile}-pressure-build.stdout", f"{profile}-pressure-build.stderr"]
        if any(os.path.lexists(base / filename) for filename in early_files):
            required.extend(early_files)
        group_key = f"{profile}_test_groups"
        if require_groups and group_key not in data:
            missing.append(f"{run_name}/{profile}/{group_key} index")
        if group_key in data:
            if data[group_key] != list(HEADLESS_TEST_GROUPS):
                raise ValueError(f"unexpected staged {profile} test groups")
            required.append(f"{profile}-test-groups.json")
            required.extend(f"tests-{name}.{stream}" for name in HEADLESS_TEST_GROUPS
                            for stream in ("stdout", "stderr"))
            required.extend(("tests.stdout", "tests.stderr"))
        plan_file = base / f"{profile}-test-groups.json"
        if plan_file.is_file() and not plan_file.is_symlink():
            if plan_file.stat().st_size > TEST_GROUP_PLAN_LIMIT:
                raise ValueError("staged test-group plan exceeds 8 MiB")
            groups = json.loads(plan_file.read_text())
            for group in groups:
                if group.get("execution_kind") != "prepared-binaries":
                    continue
                if group.get("name") not in ("cli", "primary"):
                    raise ValueError("unsupported prepared binary execution group")
                group_name = group["name"]
                required.extend(["coverage-test-runner", f"tests-{group_name}-discovery.stdout", f"tests-{group_name}-discovery.stderr"])
                for proof in group.get("suite_discovery", {}).values():
                    for variant in ("all", "ignored"):
                        for channel in ("stdout", "stderr"):
                            filename = proof.get(variant + "_" + channel)
                            if (not isinstance(filename, str) or re.fullmatch(r"tests-primary-suite-[0-9]{3}-(all|ignored)\.(stdout|stderr)", filename) is None):
                                raise ValueError("unsafe scene suite discovery channel")
                            required.append(filename)
                for proof in group.get("case_discovery", {}).values():
                    for variant in ("all", "ignored"):
                        for channel in ("stdout", "stderr"):
                            filename = proof.get(variant + "_" + channel)
                            if (not isinstance(filename, str) or re.fullmatch(r"tests-cli-cases-[0-9]{3}-(all|ignored)\.(stdout|stderr)", filename) is None):
                                raise ValueError("unsafe CLI case discovery channel")
                            required.append(filename)
                for row in group.get("executions", []):
                    for channel in ("stdout", "stderr"):
                        name = row.get(channel)
                        match = re.fullmatch(rf"tests-{group_name}-([0-9]{{3,4}})\." + channel, name) if isinstance(name, str) else None
                        if (match is None or not 0 <= int(match[1]) < 1024
                                or name != f"tests-{group_name}-{int(match[1]):03d}.{channel}"):
                            raise ValueError("unsafe prepared CLI channel")
                        required.append(name)
                # Failed listing/roster admission can stop before a proof enters
                # the plan. Keep those original diagnostic channels as well.
                listing_paths = [*base.glob("tests-cli-cases-*"), *base.glob("tests-primary-suite-*")]
                if len(listing_paths) > 4096:
                    raise ValueError("partial runtime listing channel bound exceeded")
                for path in sorted(listing_paths):
                    if re.fullmatch(r"tests-(cli-cases|primary-suite)-[0-9]{3}-(all|ignored)\.(stdout|stderr)", path.name) is None:
                        raise ValueError("unsafe partial runtime listing channel")
                    required.append(path.name)
                for raw_file in sorted((base / f"{group_name}-discovery-raw").glob("*.profraw")):
                    required.append(str(raw_file.relative_to(base)))
        for diagnostic in ("tests.stdout", "tests.stderr", f"{profile}-build.stdout", f"{profile}-build.stderr"):
            if diagnostic not in required and (base / diagnostic).is_file():
                required.append(diagnostic)
        if (contract_path.is_file() and contract.get("gpu_module_roots")
                and any(path.startswith("crates/gz-sim-scene/src/gpu_scene") for path in data.get("sources", {}))):
            required.append("gpu-module-ownership.json")
        if profile == "headless" and (base / "headless-build-output.log").is_file():
            required.append("headless-build-output.log")
        if profile == "renderer":
            if "crates/gz-physics-gpu/tests/hardware_qualification.rs" in data.get("inputs", {}):
                required.extend(["gpu-software.json", "gpu-software-artifacts.json"])
                if data.get("physics_hardware_adapter"):
                    required.extend(["gpu-hardware.json", "gpu-hardware-artifacts.json"])
                required.extend(path.name for path in sorted(base.glob("gpu-*.std*")))
            required.append("facade-audit.json")
            if contract_path.is_file() and RGB_FEATURE in contract["profiles"]["renderer"].get("features", []):
                required.append("renderer-build-output.log")
        raw = base / "raw"
        if (not raw.is_dir() or raw.is_symlink()
                or not raw.resolve().is_relative_to(candidate.resolve())):
            missing.append(f"{run_name}/{profile}/raw")
            raw_files = []
        else:
            raw_files = sorted(raw.glob("*.profraw"))
            if not raw_files:
                missing.append(f"{run_name}/{profile}/raw/*.profraw")
        entries = [base / name for name in required] + raw_files
        for source in dict.fromkeys(entries):
            name = str(source.relative_to(coverage))
            if (not source.is_file() or source.is_symlink()
                    or not source.resolve().is_relative_to(candidate.resolve())):
                missing.append(name)
                continue
            target = output / name
            if source.name == "pressure-prepared" and source.stat().st_size > 512*1024**2:
                raise ValueError("retained early pressure copy exceeds bound")
            if source.name == "pressure-prepared" and stat.S_IMODE(source.stat().st_mode) != 0o500:
                raise ValueError("retained early pressure mode differs")
            hashes[name] = retain_profile_file(source, target)
        if require_groups and group_key in data:
            plan_name = f"{run_name}/{profile}/{profile}-test-groups.json"
            evidence_name = f"{run_name}/{profile}/evidence.json"
            if plan_name in hashes and evidence_name in hashes:
                try:
                    evidence = json.loads((output / evidence_name).read_text())
                except (ValueError, UnicodeError):
                    evidence = None
                if (not isinstance(evidence, dict)
                        or evidence.get(f"{profile}_test_groups_sha256") != hashes[plan_name]):
                    missing.append(f"{run_name}/{profile}/{group_key} proof")


def retain_rapier_evidence(candidate, output, hashes, missing):
    """Retain the additional native-off proof, without its disposable target."""
    marker = candidate / "scripts/qualify-rapier-runtime.py"
    if not marker.exists():
        return  # Legacy retention fixtures have no additional configuration.
    if marker.is_symlink() or not marker.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe native-off qualifier source")
    spec = importlib.util.spec_from_file_location(
        "retained_rapier_qualifier", marker)
    qualifier = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(qualifier)
    directory = candidate / "artifacts/coverage/rapier-runtime"
    report = None
    try:
        report = qualifier.validate_evidence(candidate, directory)
    except (ValueError, FileNotFoundError) as error:
        missing.append("rapier-runtime: " + str(error))
    if not directory.exists():
        return
    if directory.is_symlink() or not directory.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe native-off evidence directory")
    expected = ({**report["artifacts_sha256"],
                 "result.json": hashlib.sha256((directory / "result.json").read_bytes()).hexdigest()}
                if report is not None else None)
    copied = set()
    for source in sorted(directory.rglob("*")):
        if source.is_symlink() or not source.resolve().is_relative_to(directory.resolve()):
            raise ValueError("unsafe native-off artifact during retention")
        if source.is_file():
            relative = str(source.relative_to(directory))
            blob = source.read_bytes()
            if expected is not None and hashlib.sha256(blob).hexdigest() != expected.get(relative):
                raise ValueError("native-off artifact changed during retention")
            name = "rapier-runtime/" + relative
            target = output / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(blob)
            target.chmod(source.stat().st_mode & 0o777)
            hashes[name] = hashlib.sha256(blob).hexdigest()
            copied.add(relative)
    if expected is not None and copied != set(expected):
        raise ValueError("native-off artifact disappeared during retention")


def retain_python_wire_evidence(candidate, output, hashes, missing):
    """Retain ordinary R9 proof, including failures, without its live venv."""
    marker = candidate / "scripts/python_wire_client_evidence.py"
    if not marker.exists():
        return  # Legacy fixtures do not claim this component.
    if marker.is_symlink() or not marker.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe Python wire-client reader Source")
    spec = importlib.util.spec_from_file_location("retained_python_wire_reader", marker)
    reader = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reader)
    directory = candidate / "artifacts/coverage/python-wire-client"
    report = None
    try:
        report = reader.validate_evidence(candidate, directory)
    except (ValueError, FileNotFoundError) as error:
        missing.append("python-wire-client: " + str(error))
    if not directory.exists():
        return
    if directory.is_symlink() or not directory.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe Python wire-client evidence directory")
    expected = report["artifacts_sha256"] if report is not None else None
    pending, copied, total = [directory], set(), 0
    while pending:
        parent = pending.pop()
        for source in sorted(parent.iterdir()):
            relative = source.relative_to(directory).as_posix()
            if relative in {"prefix", "prepare-work", "cwd", "tmp", "cache"}:
                continue  # Closed full originals survive in runtime-environment.tar.gz.
            if source.is_symlink() or not source.resolve().is_relative_to(directory.resolve()):
                raise ValueError("unsafe Python wire-client artifact during retention")
            if source.is_dir():
                pending.append(source)
                continue
            if not source.is_file():
                raise ValueError("nonregular Python wire-client artifact")
            total += source.stat().st_size
            if total > 2 * 1024**3 or len(copied) >= 50000:
                raise ValueError("Python wire-client retained proof exceeds bound")
            blob = source.read_bytes()
            digest = hashlib.sha256(blob).hexdigest()
            if expected is not None and digest != expected.get(relative):
                raise ValueError("Python wire-client artifact changed during retention")
            name = "python-wire-client/" + relative
            target = output / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(blob)
            target.chmod(source.stat().st_mode & 0o777)
            hashes[name] = digest
            copied.add(relative)
    if expected is not None and copied != set(expected):
        raise ValueError("Python wire-client artifact disappeared during retention")


def retain_staged_evidence(tree, candidate, state):
    directory = ROOT / "artifacts/staged"
    directory.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix=tree + "-", dir=directory))
    hashes, missing = {}, []
    for name in ("test-output.log", "evidence.json", "summary.json"):
        source = candidate / "artifacts/coverage" / name
        if (source.is_file() and not source.is_symlink()
                and source.resolve().is_relative_to(candidate.resolve())):
            data = source.read_bytes()
            (output / name).write_bytes(data)
            hashes[name] = hashlib.sha256(data).hexdigest()
        else:
            missing.append(name)
    profile_missing_at = len(missing)
    profile_contract = candidate / "planning/coverage-profiles.json"
    if profile_contract.is_file() and not (candidate / "artifacts/coverage/profile-index.json").is_file():
        missing.append("profile-index.json")
    retain_profile_evidence(candidate, output, hashes, missing)
    retain_rapier_evidence(candidate, output, hashes, missing)
    retain_python_wire_evidence(candidate, output, hashes, missing)
    profile_missing = missing[profile_missing_at:]
    (output / "stage-result.json").write_text(json.dumps({
        "tree": tree, "checks_state": state,
        "evidence_state": "partial" if missing else "complete",
        "artifacts_sha256": hashes,
        "missing_artifacts": missing,
    }, indent=2) + "\n")
    print("Staged evidence:", output, flush=True)
    if state == "passed" and profile_missing:
        raise ValueError(f"missing retained profile evidence: {profile_missing}")


def python_wire_input_directory(value):
    """Select only an explicit ordinary directory; never recover by acquisition."""
    path = Path(value)
    try:
        if (not path.is_absolute() or not path.is_dir() or path.is_symlink()
                or path.resolve(strict=True) != path
                or any(parent.is_symlink() for parent in path.parents)):
            raise ValueError("not an ordinary canonical absolute directory")
    except (OSError, ValueError) as error:
        raise argparse.ArgumentTypeError("invalid Python wire-client originals directory: " + str(path)) from error
    return path


def _locked_staged_cache(cache, owner):
    """Check the existing guardian's actual exclusive cache lock, not an env switch."""
    profile_process.remaining_budget(os.environ, 10)
    cache = Path(cache)
    if (not cache.is_absolute() or cache.resolve() != cache or not re.fullmatch('[0-9a-f]{64}', cache.name)
            or type(owner) is not int or owner not in (os.getpid(), os.getppid())):
        raise ValueError("unowned staged compiler cache")
    for directory in (cache.parent, cache):
        info = directory.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o022:
            raise ValueError("unsafe staged compiler cache")
    lock = cache.parent/".lock"; info = lock.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_nlink != 1
            or info.st_mode & 0o022 or lock.resolve() != lock):
        raise ValueError("unsafe staged compiler lock")
    descriptors = list((Path('/proc')/str(owner)/'fd').iterdir())
    if len(descriptors) > 256:
        raise ValueError("staged guardian descriptor bound exceeded")
    for descriptor in descriptors:
        try:
            opened = descriptor.stat()
            if (opened.st_dev, opened.st_ino) != (info.st_dev, info.st_ino):
                continue
            details = (descriptor.parent.parent/'fdinfo'/descriptor.name).read_text()
        except FileNotFoundError:
            continue
        if len(details) > 16384:
            raise ValueError("staged lock descriptor metadata exceeds bound")
        for line in details.splitlines():
            fields = line.split()
            if (len(fields) == 9 and fields[0] == 'lock:' and fields[2:5] == ['FLOCK', 'ADVISORY', 'WRITE']
                    and fields[5] == str(owner) and fields[6].rsplit(':', 1)[-1] == str(info.st_ino)
                    and fields[7:] == ['0', 'EOF']):
                return cache
    raise ValueError("staged export requires its actual guardian-held cache lock")


@contextmanager
def staged_workspace(tree):
    """A fresh exact index export at one lock-owned, disposable compiler input path."""
    if STAGED_CACHE_ROOT is None:
        with tempfile.TemporaryDirectory(prefix="gz-sim-index-") as temporary:
            directory = Path(temporary); candidate = directory/'repo'
            try:
                export_snapshot(tree, candidate)
            except BaseException:
                retain_staged_evidence(tree, candidate, 'export_failed')
                raise
            yield candidate, directory, dict(child_started=False, child_returned=False, retained=False)
        return
    cache = _locked_staged_cache(STAGED_CACHE_ROOT, STAGED_CACHE_OWNER)
    directory = cache/'staged-source'
    directory.mkdir(mode=0o700)  # Any leftover, including an unknown symlink, refuses reuse.
    original = directory.lstat()
    identity = lambda value: (value.st_dev, value.st_ino, value.st_uid, value.st_mode)
    candidate = directory/'repo'; cached = cache/'.local-source-times.json'; pending = directory/'input-times.json'
    lifecycle = dict(child_started=False, child_returned=False, retained=False)
    publication = None
    original_candidate = None
    yielded = False
    def deadline():
        profile_process.remaining_budget(os.environ, 10)
        return min(time.monotonic()+30, float(os.environ[profile_process.DEADLINE_ENV])-10)
    try:
        algorithm = run(['git', 'rev-parse', '--show-object-format'], capture_output=True, text=True).stdout.strip()
        entries = []
        for record in run(['git', 'ls-tree', '-rz', tree], capture_output=True).stdout.split(b'\0'):
            if record:
                metadata, name = record.split(b'\t', 1); mode, kind, blob = metadata.split()
                if kind != b'blob' or mode not in (b'100644', b'100755'):
                    raise ValueError('unsupported staged timestamp input')
                entries.append(mode+b' '+blob+b' 0\t'+name+b'\0')
        roster = b''.join(entries)
        def inventory(root, until):
            validate_snapshot(tree, root, outputs=lifecycle['child_started'])
            return timestamps.source_time_inventory(root, until, entries=roster, algorithm=algorithm)
        export_snapshot(tree, candidate)
        candidate.chmod(0o700)
        original_candidate = identity(candidate.lstat())
        # checkout-index honors umask. Normalize only this new private export to
        # Git file modes and safe directory modes before any input guard observes it.
        parents = {parent for record in entries for parent in (candidate/os.fsdecode(record.rstrip(b'\0').split(b'\t', 1)[1])).parents
                   if parent != candidate and parent.is_relative_to(candidate)}
        for path in sorted(parents):
            before = path.lstat()
            if (path.resolve() != path or not stat.S_ISDIR(before.st_mode) or before.st_uid != os.getuid()
                    or stat.S_IMODE(before.st_mode) & 0o7002):
                raise ValueError('unsafe fresh export directory')
            descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
            try:
                if ci_file_identity(os.fstat(descriptor)) != ci_file_identity(before):
                    raise ValueError('fresh export directory descriptor changed')
                os.fchmod(descriptor, 0o755)
                if (path.lstat().st_dev, path.lstat().st_ino) != (before.st_dev, before.st_ino):
                    raise ValueError('fresh export directory path changed')
            finally:
                os.close(descriptor)
            profile_process.remaining_budget(os.environ, 10)
        for record in entries:
            metadata, name = record.rstrip(b'\0').split(b'\t', 1)
            mode = int(metadata.split()[0], 8) & 0o777
            path = candidate/os.fsdecode(name); before = path.lstat()
            if (path.resolve() != path or not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid()
                    or before.st_nlink != 1 or stat.S_IMODE(before.st_mode) & 0o7002):
                raise ValueError('unsafe fresh export mode')
            with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as descriptor:
                if ci_file_identity(os.fstat(descriptor.fileno())) != ci_file_identity(before):
                    raise ValueError('fresh export descriptor changed')
                os.fchmod(descriptor.fileno(), mode)
                if (path.lstat().st_dev, path.lstat().st_ino) != (before.st_dev, before.st_ino):
                    raise ValueError('fresh export path changed')
            profile_process.remaining_budget(os.environ, 10)
        helper_path = candidate/'scripts/ci_qualification_reuse.py'
        spec = importlib.util.spec_from_file_location('local_staged_source_times', helper_path)
        timestamps = importlib.util.module_from_spec(spec)
        # Execute authenticated index bytes without creating an untracked pyc
        # inside the pristine export or importing the caller's unstaged helper.
        exec(compile(helper_path.read_bytes(), str(helper_path), 'exec'), timestamps.__dict__)
        timestamps._restore_source_times(candidate, cached, pending, deadline(), inventory)
        yielded = True
        yield candidate, directory, lifecycle
        if lifecycle['child_returned'] and lifecycle['retained']:
            publication = timestamps._source_times_after_build(candidate, pending, deadline(), inventory)
    except BaseException as error:
        if not yielded:
            try:
                retain_staged_evidence(tree, candidate, 'export_failed')
            except BaseException as retention_error:
                error.add_note('Could not retain export failure: '+repr(retention_error))
        if lifecycle['child_returned'] and lifecycle['retained']:
            try:
                publication = timestamps._source_times_after_build(candidate, pending, deadline(), inventory)
            except BaseException as context_error:
                error.add_note('Compiler input time publication refused: '+repr(context_error))
        raise
    finally:
        if lifecycle['child_started'] and not lifecycle['child_returned']:
            raise ValueError('unreturned staged child; owned export retained for inspection')
        _locked_staged_cache(cache, STAGED_CACHE_OWNER)
        if identity(directory.lstat()) != identity(original) or directory.resolve() != directory:
            raise ValueError('staged export identity changed; cleanup refused')
        for path in directory.iterdir():
            if path.name not in ('repo', 'input-times.json', 'changed-lines.json') or path.is_symlink() or path.stat().st_uid != os.getuid():
                raise ValueError('unknown staged export member; cleanup refused')
        if candidate.exists():
            if original_candidate is None:
                original_candidate = identity(candidate.lstat())
            if (identity(candidate.lstat()) != original_candidate or candidate.resolve() != candidate
                    or not candidate.is_dir() or candidate.stat().st_uid != os.getuid()):
                raise ValueError('staged Source identity changed; cleanup refused')
            profile_process.remaining_budget(os.environ, 10)
            shutil.rmtree(candidate)
            profile_process.remaining_budget(os.environ, 10)
        for path in directory.iterdir():
            info = path.lstat()
            if (not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or stat.S_IMODE(info.st_mode) != 0o600
                    or info.st_size > 16*1024**2):
                raise ValueError('unsafe staged control member; cleanup refused')
            path.unlink()
        directory.rmdir()
        if publication is not None:
            profile_process.remaining_budget(os.environ, 10)
            publication['published_ns'] = time.time_ns()
            timestamps.source_time_write(cached, publication, exclusive=False)


def staged_reuse_read(path, *, expected=None, limit=32*1024**2):
    """Read one Root-selected original; preserve its actual mode and custody."""
    profile_process.remaining_budget(os.environ, 10)
    path = Path(path)
    if (not path.is_absolute() or path.resolve() != path
            or any(p.is_symlink() for p in path.parents)):
        raise ValueError('unsafe staged reuse original path')
    before = path.lstat()
    identity = lambda s: (s.st_dev, s.st_ino, s.st_uid, s.st_gid, s.st_mode,
                          s.st_nlink, s.st_size, s.st_mtime_ns, s.st_ctime_ns)
    if (not stat.S_ISREG(before.st_mode) or before.st_uid != os.getuid()
            or not 0 < before.st_size <= limit):
        raise ValueError('unsafe staged reuse original')
    with os.fdopen(os.open(path, os.O_RDONLY | os.O_NOFOLLOW), 'rb') as source:
        if identity(os.fstat(source.fileno())) != identity(before):
            raise ValueError('staged reuse original replaced')
        body = source.read(limit + 1)
        if len(body) != before.st_size or identity(os.fstat(source.fileno())) != identity(before):
            raise ValueError('staged reuse original changed')
    card = dict(path=str(path), sha256=hashlib.sha256(body).hexdigest(),
                bytes=len(body), mode=stat.S_IMODE(before.st_mode))
    if identity(path.lstat()) != identity(before) or (expected is not None and card != expected):
        raise ValueError('staged reuse original card differs')
    return body, card, identity(before)


def staged_reuse_tree(tree):
    rows = {}
    for entry in run(['git', 'ls-tree', '-rz', tree], capture_output=True).stdout.split(b'\0'):
        if not entry:
            continue
        metadata, name = entry.split(b'\t', 1)
        mode, kind, blob = metadata.decode().split()
        name = name.decode()
        if (kind != 'blob' or mode not in ('100644', '100755')
                or name in rows or Path(name).is_absolute() or '..' in Path(name).parts):
            raise ValueError('unsupported staged reuse Git input')
        rows[name] = [mode, blob]
    return rows


def staged_reuse_policy(baseline, current):
    """Authenticate the reviewed tooling correction; all other gates stay identical."""
    # This correction keeps every product gate exact and reviews only the named
    # release-admission adapters; historical reuse projections remain unchanged.
    if hashlib.sha256(baseline.encode() if isinstance(baseline, str) else baseline).hexdigest() == 'bf8be695a2cc0306d78de9c142b57465c0556ad08a1bc50faf5059bc65cbd512':
        import ci_qualification_reuse
        return ci_qualification_reuse.release_admission_adapter_policy(baseline, current, 'scripts/verify.py')
    # R21 observation-only projection: authenticate each complete instrumented
    # kernel before unwrapping, then require the exact original AST afterward.
    # The historical reviewed kernel hashes below remain unchanged.
    timing_functions = {'finish_profile_coverage': ('efb35695ed934a93732e65d72d354fe0479b03cc3aa212a58881c70e51e7059c', 'e8f86e8882396b013f833f4182b29c21722a5f729f86f26b78cebf3348304fe7'), 'ci_unpack_objects': ('0362372c1aa029e86213f7a5b34da4d1704073bb8ce5989edfcfec034d6eae4d', '95b0f9f34f3c2a22b8cb3e8f3ee6cda86cc0832e2fb3363d2ad0c4b41d5396fa'), 'ci_selected_object_mapping': ('d874926141397dc884c0838049d22a185d1704488fed72c3a27cf0007096396f', '141965b43e27abcd9416c91b3f4176ee0999a1205f9c12697ce798ad01f2db51'), 'aggregate_ci_execution_shards': ('4b5818e027b680c090eb447b04060f69ae8828bea3af817dce452ab76ad81cc5', 'fc090ac841bd6f0a6191c159e9cc00068f61f2957445a9c33d88df8032bb9401')}
    timing_support = {'ci_stage_timing': '9c2c4dbca3a6d7a695ce48de70e12fe70ee9f2f66d38096ba1b15730ccd22069', 'CI_TIMING_STAGES': '4ceb6a3240eae5e2fb7741507872af07ba43d8da41184d4a45f04c90c77810eb'}
    # R22 admits only these complete reviewed streaming kernels. This is not
    # an exemption for process-owner Source or a reuse-path expansion: changed
    # profile_process.py still requires normal verification. Historical decoder
    # bodies remain baseline-only, with every other gate compared below.
    streaming_functions = {'ci_object_guard': ('b413740ea6a353794c8c61d726f61bb4f5157604cf77cab3e353e746499e0718', '7315ad296da89080ceced9f9063abc1ce8db4c0c1bfc308aed92b7e99027bf86'), 'ci_object_directory': ('ce71751458db6945eb9ef6c3d8b119ae10ef274c6e747693e191cbf91df72a84', '820ba066b46cb087561a6f8f94b91c37d69717146c691e7963b39ae94870df52'), 'ci_unpack_objects': ('95b0f9f34f3c2a22b8cb3e8f3ee6cda86cc0832e2fb3363d2ad0c4b41d5396fa', 'c0ac7fb692a104850af72c42a8a8672764e279c9321753e893eaa222f137f4ae'), 'CiTarReader': ('9c7dac37de16e761c396f5e535dff0f1bc5f19d50222f84efcabce3b0dd19ab1', None), 'CiStreamTarInfo': (None, '3f381a71125142f5a7c958092be53027931b441252d4be793f35871c5b923a17')}
    streaming_uninstrumented = '0362372c1aa029e86213f7a5b34da4d1704073bb8ce5989edfcfec034d6eae4d'
    previous_timing_stages = '9a6b639b4265ea277f06ef77d3bc40435c8c819f66cd55de2f64d7ad6619ca01'
    def untimed(node):
        before, after = timing_functions[node.name]
        if hashlib.sha256(ast.dump(node).encode()).hexdigest() != after:
            return node, False  # Historical/unrecognized bodies face the old gates.
        class RemoveTiming(ast.NodeTransformer):
            def visit_With(self, value):
                value = self.generic_visit(value)
                if (len(value.items) == 1 and isinstance(value.items[0].context_expr, ast.Call)
                        and isinstance(value.items[0].context_expr.func, ast.Name)
                        and value.items[0].context_expr.func.id == 'ci_stage_timing'):
                    return value.body
                return value
        restored = RemoveTiming().visit(copy.deepcopy(node))
        if hashlib.sha256(ast.dump(restored).encode()).hexdigest() != before:
            raise ValueError('reviewed timing projection changed a verification gate')
        return restored, True
    reviewed_functions = {
        'write_execution_shard': ('e8f075ef6a0402f528a7fef0d8dc404ad01730a2aea6baf10cf4bfdc7e690e1a', 'bf2402e53cca62a78c99f156777a0beb9adac4265d4e3772b99676cce85dd552'),
        'ci_join_execution_groups': ('0df02d4db5871acce1cffed6246d8ffc9f28bb6758ee799b2b1e63d9f11a0681', '856db2cc32a7da8c7a750f73d6d4c825b51b58edab48c3ac70943fceb8ff363a'),
        'aggregate_ci_execution_shards': ('94fec5197bff23fcd9ea964058a6c2fd3124de08ea61d2b66dff0e1fc565ebe4', '4b5818e027b680c090eb447b04060f69ae8828bea3af817dce452ab76ad81cc5'),
        'ci_execution_object_selection': (None, '54f86ac372d6c05643d61406b74019fa79d3a587279a6c35485e4357eb931fe6'),
        'ci_selected_object_mapping': (None, 'd874926141397dc884c0838049d22a185d1704488fed72c3a27cf0007096396f'),
        'ci_execution_shard_origin': (None, '83c944b387bfaa7e19325e6c6fba7a641e02c73a3b628bf0438e408212cfd0a9'),
        'profile_coverage': ('104b2005a346653daa2a86d5227a9aaa8adb0e4d4d8b87281f95f5e8434671ae', 'a1f610bda44fc8703dec6b45a441d70d5bf3bd186560a22f6f2559d7a8928969'),
        'ci_runtime_object_cards': (None, '66313763a31958af981f2ee29a6e1e80c5baa81435b810b4066d1bc929774955'),
    }
    # Exact prior qualified R15 kernels remain recognized as baseline-only Source.
    previous_functions = {'write_execution_shard': '07ffa764eb51d3aba130c33addbd2e54f4420cb1d83c7f45e38a0671851d2b09', 'ci_join_execution_groups': 'f5c44cc838182cba3335f6822b0d96cd0be5f0bb534405919885a5af4c0107f0', 'aggregate_ci_execution_shards': '36f6728a556b460de76835f8ebe4488e24a6e90235b5c150d54f3751bbc46cdd', 'ci_execution_object_selection': '0e159f105d56ca1d483981f7af123a0ddde293fb38436e2a04c9ed7330283c6d', 'ci_selected_object_mapping': '480162f1136523b8f0e5f6f94f2df4f1c9f6b057f6d08d35450441fed5b11e09'}
    helpers = {'staged_reuse_read', 'staged_reuse_tree', 'staged_reuse_policy',
               'staged_reuse_data', 'staged_reuse_package', 'staged_reuse_source_baseline', 'ci_recovery_projection',
               'validate_staged_reuse', 'retain_staged_reuse', 'staged_reuse'}
    prefix = ast.parse("if ('GZ_VERIFY_STAGED_REUSE_PROOF' in os.environ or "
                       "'GZ_VERIFY_STAGED_REUSE_SHA256' in os.environ):\n"
                       "    return staged_reuse(wire_inputs)\n").body[0]
    # Reverse only the reviewed origin-projection edits, then compare every
    # existing gate's complete AST. Unknown branches/flags/coverage edits remain.
    def recovery(node):
        node = copy.deepcopy(node)
        def expression(code):
            return ast.parse(code, mode='eval').body
        def statement(code):
            return ast.parse(code).body[0]
        pairs, remove = [], []
        if node.name == 'aggregate_ci_execution_shards':
            pairs = [
                ('identity["commit"]!=proof["source_sha"] and "recovery" not in proof', 'identity["commit"]!=proof["source_sha"]'),
                ('index.get("run")!=input_run_name', 'index.get("run")!=run_name'),
                ('ci_source_identity()!=current_identity', 'ci_source_identity()!=identity')]
            remove = [statement(code) for code in [
                'current_identity=identity', 'current_changed=changed', 'current_inputs=expected_inputs',
                'producer_origin=ci_recovery_projection(proof,current_identity,expected_inputs)',
                'input_run_name=run_name',
                'if producer_origin is not None:\n identity=producer_origin["source"]\n input_run_name=producer_origin["run"]\n expected_inputs=producer_origin["inputs"]\n changed={path:set(lines)for path,lines in producer_origin["changed"].items()}',
                'if producer_origin is not None:\n result.update(ci_source=current_identity,run=run_name,inputs=current_inputs,changed={path:sorted(lines)for path,lines in current_changed.items()})\n result["ci_aggregate"]["producer_origin"]=producer_origin']]
            statements = [
                ('ordinary_admission=ci_ordinary_input(inputs,input_run_name,proof,identity,expected_verifier_sha=(producer_origin["inputs"]["scripts/verify.py"]if producer_origin else None))if not renderer_companion else None',
                 'ordinary_admission=ci_ordinary_input(inputs,run_name,proof,identity)if not renderer_companion else None'),
                ('directory=base/input_run_name/name;payload=ci_read_json(directory/"shard-execution.json")',
                 'directory=base/run_name/name;payload=ci_read_json(directory/"shard-execution.json")')]
        elif node.name == 'aggregate_ci_profiles':
            remove = [statement('caller=proof.get("recovery",{}).get("current",proof)')]
            statements = [
                ('if run_name != f"profiles-ci-{caller[\'run_id\']}-{caller[\'attempt\']}":\n raise ValueError("CI run name differs from authenticated current caller")',
                 'if run_name != f"profiles-ci-{proof[\'run_id\']}-{proof[\'attempt\']}":\n raise ValueError("CI run name differs from authenticated upstream roles")')]
        elif node.name == 'ci_ordinary_input':
            args = node.args
            if (len(args.kwonlyargs) == 1 and args.kwonlyargs[0].arg == 'expected_verifier_sha'
                    and ast.dump(args.kw_defaults[0]) == ast.dump(ast.Constant(value=None))):
                args.kwonlyargs = []; args.kw_defaults = []
            pairs = [('expected_verifier_sha or hashlib.sha256((ROOT / "scripts/verify.py").read_bytes()).hexdigest()',
                      'hashlib.sha256((ROOT / "scripts/verify.py").read_bytes()).hexdigest()')]
            statements = []
        else:
            return node
        replacements = {ast.dump(expression(a)): expression(b) for a, b in pairs}
        for a, b in statements:
            before, after = ast.parse(a).body, ast.parse(b).body
            if len(before) != len(after):
                raise ValueError('invalid maintained recovery AST projection')
            replacements.update({ast.dump(x): y for x, y in zip(before, after)})
        class Restore(ast.NodeTransformer):
            def visit(self, value):
                if isinstance(value, ast.AST) and ast.dump(value) in replacements:
                    return copy.deepcopy(replacements[ast.dump(value)])
                return super().visit(value)
        node.body = [value for value in node.body
                     if not any(ast.dump(value) == ast.dump(old) for old in remove)]
        return Restore().visit(node)
    def normalize(raw, *, selected):
        result, names, imports, dispatched, reviewed = [], [], 0, False, set()
        timing_nodes, timing_kernels, timing_seen = set(), set(), set()
        streaming_nodes = set()
        for node in ast.parse(raw).body:
            name = (node.name if isinstance(node, (ast.FunctionDef, ast.ClassDef)) else
                    node.targets[0].id if isinstance(node, ast.Assign) and len(node.targets) == 1
                    and isinstance(node.targets[0], ast.Name) else None)
            if name in streaming_functions:
                old, new = streaming_functions[name]
                digest = hashlib.sha256(ast.dump(node).encode()).hexdigest()
                allowed = {new} if selected else {old, new}
                if name == 'ci_unpack_objects' and not selected:
                    allowed.add(streaming_uninstrumented)
                if name in streaming_nodes or digest not in allowed:
                    raise ValueError('reviewed streaming gate Source differs')
                streaming_nodes.add(name)
                if name == 'ci_unpack_objects' and digest != streaming_uninstrumented:
                    timing_seen.add(name); timing_kernels.add(name)
                continue
            if name in timing_support:
                allowed = {timing_support[name]}
                if not selected and name == 'CI_TIMING_STAGES':
                    allowed.add(previous_timing_stages)
                if name in timing_nodes or hashlib.sha256(ast.dump(node).encode()).hexdigest() not in allowed:
                    raise ValueError('reviewed timing helper Source differs')
                timing_nodes.add(name)
                continue
            if isinstance(node, ast.FunctionDef) and node.name in timing_functions:
                if node.name in timing_seen:
                    raise ValueError('duplicate reviewed timing kernel')
                timing_seen.add(node.name)
                node, projected = untimed(node)
                if projected:
                    timing_kernels.add(node.name)
            if isinstance(node, ast.FunctionDef) and node.name in reviewed_functions:
                old, new = reviewed_functions[node.name]
                digest = hashlib.sha256(ast.dump(node).encode()).hexdigest()
                if node.name in reviewed or digest not in ({new} if selected else {old, new, previous_functions.get(node.name)}):
                    raise ValueError('reviewed shard provenance gate Source differs')
                reviewed.add(node.name)
                continue
            if isinstance(node, ast.Import) and ast.dump(node) == ast.dump(ast.Import(names=[ast.alias(name='ast')])):
                imports += 1
                continue
            if isinstance(node, ast.FunctionDef) and node.name in helpers:
                names.append(node.name)
                continue
            if isinstance(node, ast.FunctionDef) and node.name == 'staged':
                node = copy.deepcopy(node)
                if node.body and ast.dump(node.body[0]) == ast.dump(prefix):
                    node.body = node.body[1:]
                    dispatched = True
                elif selected:
                    raise ValueError('staged reuse dispatch differs')
            result.append(recovery(node) if isinstance(node, ast.FunctionDef) else node)
        expected_streaming = {'ci_object_guard', 'ci_object_directory', 'ci_unpack_objects'}
        if streaming_nodes not in ([expected_streaming | {'CiStreamTarInfo'}] if selected else
                                  [expected_streaming | {'CiTarReader'}, expected_streaming | {'CiStreamTarInfo'}]):
            raise ValueError('reviewed streaming projection roster differs')
        if ((selected or timing_nodes or timing_kernels)
                and (timing_nodes != set(timing_support) or timing_kernels != set(timing_functions))):
            raise ValueError('reviewed timing projection roster differs')
        if (len(names) != len(set(names)) or imports > 1
                or (selected and (set(names) != helpers or imports != 1 or not dispatched
                    or reviewed != set(reviewed_functions)))
                or not {name for name, (old, _) in reviewed_functions.items() if old is not None} <= reviewed):
            raise ValueError('existing verification gates changed outside reuse admission')
        return ast.dump(ast.Module(body=result, type_ignores=[]))
    if normalize(baseline, selected=False) != normalize(current, selected=True):
        raise ValueError('existing verification gates changed outside reuse admission')


def staged_reuse_data(local, baseline_root, baseline_stage, direct, tree, custody, *, retained_package=False):
    """Preserve the32-command audit and authenticate its exact Main-coverage extension."""
    commands = local.get('commands', [])
    groups = [row.get('group') for row in local.get('RAW_comparisons', [])]
    if groups != ['headless', 'renderer', 'rapier-runtime', 'rgb-camera']:
        raise ValueError('baseline independent DATA RAW group domain differs')
    if len(commands) == 32 and not retained_package and 'accepted_Main_baseline_coverage' not in local:
        return
    coverage = local.get('accepted_Main_baseline_coverage', {})
    base = coverage.get('base', '')
    if (len(commands) != 36 or re.fullmatch('[0-9a-f]{40}', base) is None
            or coverage.get('current_commit') != direct or coverage.get('current_tree') != tree
            or set(coverage.get('profiles', {})) != {'headless', 'renderer'}):
        raise ValueError('baseline Main coverage audit schema differs')
    run(['git', 'merge-base', '--is-ancestor', base, direct], capture_output=True)
    git = ['git', '--no-optional-locks', '-c', 'core.fsmonitor=false']
    if (commands[11].get('command') != git+['merge-base', '--is-ancestor', base, direct]
            or commands[12].get('command') != git+['diff', '--no-ext-diff', '--no-renames',
                '--unified=0', base, direct, '--', '*.rs']):
        raise ValueError('baseline Main ancestry/selection commands differ')
    original = [row for index, row in enumerate(commands) if index not in (11, 12, 13, 19)]
    if len(original) != 32:
        raise ValueError('baseline original audit command domain differs')
    for profile, index, prior in [('headless', 13, 10), ('renderer', 19, 15)]:
        row = coverage['profiles'][profile]
        if row.get('state') != 'passed' or row.get('profile') != profile:
            raise ValueError('baseline Main coverage profile did not pass')
        decoded = {}
        for key in ('selection', 'production_report'):
            card = row.get(key, {})
            if (set(card) != {'path', 'sha256', 'bytes', 'mode'}
                    or not Path(card['path']).is_relative_to(baseline_root)):
                raise ValueError('baseline Main coverage original escapes boundary')
            raw, actual, saved = staged_reuse_read(card['path'], expected=card)
            custody[card['path']] = saved
            decoded[key] = json.loads(raw)
        selection, report = decoded['selection'], decoded['production_report']
        expected = original[prior].get('command', [])
        if (not isinstance(expected, list) or len(expected) != 9
                or expected[1:4] != ['--check', '--current', str(baseline_root)]
                or expected[4] != profile
                or commands[index].get('command') != expected[:-1]+[row['selection']['path']]
                or commands[index].get('stdout') != row['production_report']
                or selection.get('profile') != profile or report.get('profile') != profile
                or report.get('workspace', {}).get('production') != row.get('production', {}).get('workspace')
                or {name: value.get('production') for name, value in report.get('crates', {}).items()}
                    != row.get('production', {}).get('crates')):
            raise ValueError('baseline Main coverage command/report joins differ')


def staged_reuse_package(originals, cards, baseline_root, direct, tree, custody):
    """Keep original package identity, including a previously audited equivalence hop."""
    package = originals['package_data']
    if package.get('state') == 'CURRENT_PACKAGE_COMPONENT_DATA_CLEAR':
        if (package.get('commit') != direct or package.get('tree') != tree
                or any(not Path(cards[k]['path']).is_relative_to(baseline_root)
                       for k in ('package_spec', 'manifest'))):
            raise ValueError('baseline directly built package differs')
        return package, direct
    if (package.get('state') != 'CURRENT_RETAINED_PACKAGE_COMPONENT_DATA_CLEAR'
            or package.get('current_candidate_commit') != direct or package.get('current_tree') != tree
            or package.get('original_failed_normal_remains_failed') is not True
            or package.get('full_Git_blob_mode_equivalence') is not True):
        raise ValueError('baseline retained package DATA differs')
    chain = package.get('retained_cards', {})
    if set(chain) != {'package_DATA', 'original_failed_window', 'spec', 'manifest'}:
        raise ValueError('baseline retained package proof chain differs')
    origin = Path(package.get('package_root', ''))
    commit, package_tree = package.get('package_commit', ''), package.get('package_tree', '')
    if (not origin.is_absolute() or origin.resolve() != origin or origin == baseline_root
            or re.fullmatch('[0-9a-f]{40}', commit) is None
            or run(['git', 'rev-parse', direct+'^'], capture_output=True, text=True).stdout.strip() != commit
            or run(['git', 'rev-parse', commit+'^{tree}'], capture_output=True, text=True).stdout.strip() != package_tree):
        raise ValueError('baseline retained package Git lineage differs')
    decoded = {}
    for key, card in chain.items():
        if (set(card) != {'path', 'sha256', 'bytes', 'mode'}
                or not Path(card['path']).is_relative_to(origin)):
            raise ValueError('baseline package chain escapes original boundary')
        raw, actual, saved = staged_reuse_read(card['path'], expected=card)
        custody[card['path']] = saved
        decoded[key] = json.loads(raw)
    old, failed, auth = decoded['package_DATA'], decoded['original_failed_window'], package.get('package_authentication', {})
    if (old.get('state') != 'CURRENT_PACKAGE_COMPONENT_DATA_CLEAR'
            or old.get('commit') != commit or old.get('tree') != package_tree
            or failed.get('state') != 'FAILED' or failed.get('tentative_unqualified_commit') != commit
            or failed.get('source_tree') != package_tree
            or auth.get('state') != 'RETAINED_PACKAGE_COMPONENT_AUTHENTICATED'
            or auth.get('current_candidate_commit') != direct or auth.get('current_source_tree') != tree
            or auth.get('package_commit') != commit or auth.get('package_tree') != package_tree
            or auth.get('package_root') != str(origin) or auth.get('current_package_build_executed') is not False
            or auth.get('original_normal_stays_failed') is not True
            or any(auth.get(k) != card for k, card in chain.items())
            or chain['spec'] != cards['package_spec'] or chain['manifest'] != cards['manifest']
            or decoded['spec'] != originals['package_spec'] or decoded['manifest'] != originals['manifest']):
        raise ValueError('baseline retained package component chain joins differ')
    allowed = {'crates/gz-sim-scene/tests/gpu_automatic.rs', 'tests/test_rapier_runtime_retention.py',
               '.github/workflows/ci.yml', 'tests/test_verification_workflow.py'}
    before, after = staged_reuse_tree(package_tree), staged_reuse_tree(tree)
    changed = {name for name in before.keys() | after.keys() if before.get(name) != after.get(name)}
    approved = auth.get('reviewed_nonproduct_sha256', {})
    if (before.keys() != after.keys() or changed != allowed or set(approved) != allowed
            or set(auth.get('changed_paths', [])) != allowed
            or package.get('exact_nonproduct_changes') != approved):
        raise ValueError('baseline package product input equivalence differs')
    for name, sha in approved.items():
        if (before[name][0] != '100644' or after[name][0] != '100644'
                or hashlib.sha256(run(['git', 'show', tree+':'+name], capture_output=True).stdout).hexdigest() != sha):
            raise ValueError('baseline package reviewed input differs')
    roles = {'simulator', 'drive_command', 'joint_command', 'camera_worker', 'control'}
    if (set(old.get('five_ELF_roles', {})) != roles
            or old['five_ELF_roles'] != package.get('retained_ELF_roles')
            or type(package.get('retained_payload_files')) is not int
            or not 0 < package['retained_payload_files'] <= 50000
            or len(originals['manifest'].get('files', {})) != package['retained_payload_files']
            or not any(row.get('files') == package['retained_payload_files']
                       for row in old.get('prefixes', []))):
        raise ValueError('baseline package payload/ELF domain differs')
    for role, row in old['five_ELF_roles'].items():
        installed = row['installed_path']; entry = originals['manifest']['files'].get(installed, {})
        if (originals['manifest']['binary_roles'][role]['path'] != installed
                or any(entry.get(key) != row['ELF'].get(key) for key in ('sha256', 'bytes', 'mode'))):
            raise ValueError('baseline package ELF/manifest differs')
    if any(type(failed.get(k, {}).get('actual_exit')) is not int or failed[k]['actual_exit'] != 0
           for k in ('package', 'assembly', 'safe_extract', 'relocated_manifest')):
        raise ValueError('baseline original package components did not pass')
    return old, commit


def staged_reuse_source_baseline(commit=None):
    """Explicit audited Source-only baselines; no package proof is implied."""
    if commit == '75ba30f8e69c0b64982e1b214e85859797da22d2':
        return dict(commit=commit, tree='611728916ffeddf88d0984ec2d468fcca6b64962',
            stage='611728916ffeddf88d0984ec2d468fcca6b64962-sfiu7dha',
            sha256=dict(normal='2a2d68215c70c1593eaa3cd556a61eb92fb77eb66a5b44c8f91d2f5fd53122b0',
                stage='cadc5a46313b95a471fcc094eb9857798eec0521fe0777efa6767e2903d23569',
                local_data='585dff7ac75d4774ce35d21ae5a13167f37ce2887b79b2897702319283546b4d',
                official_data='fd28afa7573790b2a7ec47fb31784229883e17a7b73165e7f09c6951a6dfe220'))
    return dict(commit='9dd3e4cc83db3622e46433ba860d02bb6b7e05de',
        tree='89a1404d19a50968134ec1253755d1107e1e7457',
        stage='89a1404d19a50968134ec1253755d1107e1e7457-nso4nmwv',
        sha256=dict(normal='bf07162a99077ba7de504b794a3537d9cc21d6012fcf80afd71ce7c776e8fcf7',
            stage='3e1dd6405cedd49033d30c4bb90b9ad957e9b7ec21ec7336915d6b056b15c850',
            local_data='a3765ff70b073dbfbf3ddd54e8a8d4cabea0febad39687236196a039d66a246c'))


def validate_staged_reuse(proof_path, expected_sha256, tree, *, parent=None):
    """Authenticate an explicit Root admission, never a generic skip flag."""
    if (os.environ.get('GITHUB_ACTIONS') == 'true'
            or not isinstance(expected_sha256, str)
            or re.fullmatch('[0-9a-f]{64}', expected_sha256) is None):
        raise ValueError('staged reuse requires a local Root-selected SHA-bound proof')
    raw, proof_card, stamp = staged_reuse_read(proof_path, limit=2*1024**2)
    if proof_card['sha256'] != expected_sha256:
        raise ValueError('staged reuse proof SHA differs')
    proof = json.loads(raw)
    keys = {'schema_version', 'candidate_tree', 'baseline_commit', 'baseline_tree',
            'baseline_root', 'baseline_stage', 'changes', 'artifacts'}
    if (set(proof) != keys or type(proof['schema_version']) is not int
            or proof['schema_version'] != 1 or proof['candidate_tree'] != tree
            or re.fullmatch('[0-9a-f]{40}', tree) is None):
        raise ValueError('staged reuse proof schema/tree differs')
    head = run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    head_tree = run(['git', 'rev-parse', 'HEAD^{tree}'], capture_output=True, text=True).stdout.strip()
    if head_tree == tree:
        lineage = run(['git', 'rev-list', '--parents', '-n', '1', 'HEAD'], capture_output=True, text=True).stdout.split()
        if len(lineage) != 2:
            raise ValueError('staged reuse requires one direct parent')
        direct = lineage[1]
    else:
        direct = head
    if (proof['baseline_commit'] != direct or (parent is not None and parent != direct)
            or run(['git', 'rev-parse', direct+'^{tree}'], capture_output=True, text=True).stdout.strip() != proof['baseline_tree']
            or tree == proof['baseline_tree']):
        raise ValueError('staged reuse direct parent differs')
    allowed = {'.github/workflows/ci.yml', 'tests/test_ci_ubuntu_sources.py',
               'tests/test_verification_workflow.py',
               'docs/TESTING.md', 'scripts/verify.py', 'tests/test_staged_reuse.py',
               'docs/DELIVERY_PLAN.md', 'docs/HANDOFF.md', 'planning/delivery-phases.json',
               'scripts/ci_qualification_reuse.py', 'tests/test_ci_qualification_reuse.py',
               'tests/test_ci_profile_shards.py', 'tests/test_prepared_cli_execution.py'}
    import ci_qualification_reuse
    release_only = direct == ci_qualification_reuse.RELEASE_ADMISSION_BASE
    release_equivalence = None
    if release_only:
        allowed = ci_qualification_reuse.RELEASE_ADMISSION_PATHS
        release_equivalence = ci_qualification_reuse.release_admission_source(
            ROOT, tree if head_tree != tree else head, staged=head_tree != tree)
    before, after = staged_reuse_tree(proof['baseline_tree']), staged_reuse_tree(tree)
    changes = {name: dict(before=before.get(name), after=after.get(name))
               for name in before.keys() | after.keys() if before.get(name) != after.get(name)}
    if (not changes or set(changes) - allowed or changes != proof['changes']
            or any(value['after'] is None for value in changes.values())):
        raise ValueError('staged reuse changed product/build/runtime or unreviewed inputs')
    old_source = run(['git', 'show', direct+':scripts/verify.py'], capture_output=True).stdout
    new_source = run(['git', 'show', tree+':scripts/verify.py'], capture_output=True).stdout
    if Path(__file__).read_bytes() != new_source:
        raise ValueError('executing verifier differs from the selected index')
    staged_reuse_policy(old_source, new_source)
    baseline_root, baseline_stage = Path(proof['baseline_root']), Path(proof['baseline_stage'])
    if (not baseline_root.is_absolute() or baseline_root.resolve() != baseline_root
            or baseline_root == ROOT or not baseline_stage.is_relative_to(baseline_root/'artifacts/staged')
            or baseline_stage.resolve() != baseline_stage):
        raise ValueError('unsafe staged reuse baseline boundary')
    labels = {'normal', 'stage', 'local_data', 'package_data', 'application_data',
              'package_spec', 'manifest', 'application_result'}
    source_only = set(proof['artifacts']) == ({'normal', 'stage', 'local_data', 'official_data'} if release_only else {'normal', 'stage', 'local_data'})
    if release_only and not source_only:
        raise ValueError('release admission requires all four original audit records')
    if source_only:
        pinned = staged_reuse_source_baseline(direct)
        if (direct != pinned['commit'] or proof['baseline_tree'] != pinned['tree']
                or baseline_stage.name != pinned['stage']
                or any(proof['artifacts'][label].get('sha256') != digest
                       for label, digest in pinned['sha256'].items())):
            raise ValueError('Source-only reuse differs from exact audited baseline')
    elif set(proof['artifacts']) != labels:
        raise ValueError('staged reuse original proof set differs')
    originals, cards = {}, {}
    custody = {str(proof_path): stamp}
    for label, card in proof['artifacts'].items():
        if (set(card) != {'path', 'sha256', 'bytes', 'mode'}
                or type(card['bytes']) is not int or type(card['mode']) is not int
                or (label not in ('package_spec', 'manifest')
                    and not Path(card['path']).is_relative_to(baseline_root))):
            raise ValueError('staged reuse original escapes baseline')
        body, actual, saved = staged_reuse_read(card['path'], expected=card)
        originals[label], cards[label] = json.loads(body), actual
        custody[card['path']] = saved
    normal, stage, local = (originals[k] for k in ('normal', 'stage', 'local_data'))
    zero = lambda value: type(value) is int and value == 0
    if (normal.get('passed') is not True or not zero(normal.get('actual_exit_code'))
            or normal.get('invocation_returned') is not True or normal.get('child_reaped') is not True
            or normal.get('faults') != [] or normal.get('commit') != direct
            or normal.get('tree') != proof['baseline_tree'] or 'error' in normal):
        raise ValueError('baseline normal did not actually pass/reap')
    if (cards['stage']['path'] != str(baseline_stage/'stage-result.json')
            or stage.get('tree') != proof['baseline_tree'] or stage.get('checks_state') != 'passed'
            or stage.get('evidence_state') != 'complete' or stage.get('missing_artifacts') != []):
        raise ValueError('baseline staged evidence is incomplete')
    baseline_lineage = run(['git', 'rev-list', '--parents', '-n', '1', direct], capture_output=True, text=True).stdout.split()
    if release_only:
        if baseline_lineage != [direct, '7bcd9c863136924e936b421d8531f21b061f438b', '3ba53e63f9086146bb459c7d0769b690ba2067c6']:
            raise ValueError('release admission accepted merge parents differ')
        official = originals['official_data']
        if (official.get('state') != 'INDEPENDENT_EXACT_REVIEW_HEAD_OFFICIAL_DATA_CLEAR'
                or official.get('commit') != direct or official.get('tree') != proof['baseline_tree']
                or official.get('errors') != [] or official.get('signal') is not None
                or official.get('post_RAW_full_custody') is not True
                or official.get('run') != ci_qualification_reuse.RELEASE_ADMISSION_RUN
                or official.get('attempt') != 1
                or not all(row.get('invocation_returned') is True and row.get('reaped') is True
                           and zero(row.get('actual_exit_code')) for row in official['commands'])):
            raise ValueError('release admission official audit did not pass')
        if os.path.lexists(Path(cards['official_data']['path']).with_suffix('.stopped.json')):
            raise ValueError('baseline official DATA has a late stop marker')
    elif len(baseline_lineage) != 2:
        raise ValueError('baseline qualification requires one Git parent')
    if (local.get('state') != 'NEXT_MAJOR_INTEGRATED_PRODUCTION_RETAINED_AUDIT_CLEAR'
            or local.get('errors') != [] or local.get('signal') is not None
            or local.get('post_RAW_Source_index_evidence_target_resource_closure') is not True
            or local.get('Source_state', {}).get('tree') != proof['baseline_tree']
            or local.get('normal', {}).get('result') != cards['normal']
            or local.get('parent') != baseline_lineage[1]
            or local.get('normal', {}).get('parent') != baseline_lineage[1]
            or local.get('normal', {}).get('commit') != direct
            or local.get('normal', {}).get('tree') != proof['baseline_tree']
            or local.get('commit') != direct or local.get('tree') != proof['baseline_tree']
            or local.get('packet') != str(baseline_stage)
            or len(local.get('RAW_comparisons', [])) != 4
            or not all(row.get('byte_exact') is True for row in local['RAW_comparisons'])
            or not all(row.get('invocation_returned') is True and row.get('reaped') is True
                       and zero(row.get('actual_exit_code')) for row in local['commands'])):
        raise ValueError('baseline independent DATA did not clear exact normal')
    if release_only:
        if len(local.get('commands', [])) != 35 or local.get('merge_parent') != baseline_lineage[2]:
            raise ValueError('accepted merge local audit differs')
    else:
        staged_reuse_data(local, baseline_root, baseline_stage, direct, proof['baseline_tree'], custody,
            retained_package=not source_only and originals['package_data'].get('state') == 'CURRENT_RETAINED_PACKAGE_COMPONENT_DATA_CLEAR')
    marker = Path(cards['local_data']['path']).with_suffix('.stopped.json')
    if os.path.lexists(marker):
        raise ValueError('baseline DATA has a late stop marker')
    if not source_only:
        package, package_commit = staged_reuse_package(originals, cards, baseline_root, direct, proof['baseline_tree'], custody)
        app, app_result = (originals[k] for k in ('application_data', 'application_result'))
        if (app.get('state') != 'CURRENT_APPLICATION_COMPONENT_DATA_CLEAR'
                or app.get('commit') != direct or app.get('tree') != proof['baseline_tree']
                or (package_commit != direct and (app.get('package_commit') != package_commit
                    or app_result.get('package_commit') != package_commit
                    or app.get('package_component') != cards['package_data']))):
            raise ValueError('baseline application/package identities differ')
        zero = lambda value: type(value) is int and value == 0
        manifest_cards = [package.get('manifest'), *[row.get('manifest') for row in package.get('prefixes', [])]]
        if (set(package.get('actual_component_exits', {})) != {'package', 'assembly', 'safe_extract', 'relocated_manifest'}
                or not all(zero(v) for v in package['actual_component_exits'].values())
                or package.get('spec') != cards['package_spec'] or cards['manifest'] not in manifest_cards
                or originals['package_spec'].get('repositories', {}).get('gz-sim-rs') != package_commit
                or originals['manifest'].get('repositories', {}).get('gz-sim-rs') != package_commit
                or not zero(app.get('actual_exit')) or app.get('returned_reaped') is not True
                or app.get('caller_guards_passed') is not True or app.get('faults') != []
                or app.get('cards', {}).get(cards['application_result']['path']) != cards['application_result']
                or app_result.get('commit') != direct or not zero(app_result.get('actual_exit'))
                or app_result.get('invocation_returned') is not True or app_result.get('child_reaped') is not True
                or app_result.get('caller_guards_passed') is not True or app_result.get('faults') != []):
            raise ValueError('baseline package/application proof failed or has different bindings')
    # Original RAW remains in its original packet. Check its bounded catalogue's
    # availability/type only; do not repeat hashing, merge/export or audit.
    catalogue = stage.get('artifacts_sha256', {})
    if not catalogue or len(catalogue) > 200000:
        raise ValueError('baseline staged catalogue is absent or excessive')
    for name, digest in catalogue.items():
        profile_process.remaining_budget(os.environ, 10)
        relative = Path(name)
        if (relative.is_absolute() or '..' in relative.parts or not isinstance(digest, str)
                or re.fullmatch('[0-9a-f]{64}', digest) is None):
            raise ValueError('unsafe baseline staged catalogue')
        path = baseline_stage/relative
        if path.resolve() != path or not path.is_file() or path.is_symlink():
            raise ValueError('original staged evidence is no longer available')
    return dict(proof=proof, proof_card=proof_card, artifact_cards=cards,
                original_results=originals, custody=custody,
                source_equivalence=release_equivalence or dict(baseline_commit=direct, baseline_tree=proof['baseline_tree'],
                    candidate_tree=tree, changes=changes, unchanged_git_entries=len(after)-len(changes),
                    verifier_ast_unchanged=False, reviewed_shard_provenance_correction=True,
                    unchanged_product_checks=True, source_only_baseline=source_only))


def retain_staged_reuse(tree, candidate, admission, state, commands):
    directory = ROOT/'artifacts/staged'
    directory.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix=tree+'-', dir=directory))
    hashes = {}
    fresh = candidate/'artifacts/staged-reuse'
    for path in sorted(fresh.glob('*')):
        if not path.is_file() or path.is_symlink():
            raise ValueError('unsafe fresh staged reuse channel')
        target = output/'staged-reuse'/path.name
        hashes['staged-reuse/'+path.name] = retain_profile_file(path, target)
    proof = admission['proof']
    receipt = dict(schema_version=1, state=state, tree=tree,
        current_direct_parent=proof['baseline_commit'], proof_sha256=admission['proof_card']['sha256'],
        baseline=dict(commit=proof['baseline_commit'], tree=proof['baseline_tree'],
                      stage=proof['baseline_stage'], artifact_cards=admission['artifact_cards']),
        source_equivalence=admission['source_equivalence'], fresh_commands=commands,
        inherited_checks='Only the unchanged checks of the explicitly identified baseline normal/packet/DATA.',
        fresh_Python_scope='Direct early owned-Python syntax admission, then six actual APT/workflow/reuse/cache-reuse/shard/prepared-CLI unittest commands; old Python counts are not new executions.',
        hosted_reused=False, Rust_or_RAW_replayed=False)
    if admission['source_equivalence'].get('release_admission_only'):
        receipt['fresh_Python_scope'] = 'Owned Python syntax and release guard, staged reuse, CI reuse regressions; product checks remain at accepted Main.'
    if admission['source_equivalence']['source_only_baseline']:
        receipt.update(qualification_scope='source-only', package_or_application_reused=False)
    for name, body in (('staged-reuse.json', json.dumps(receipt, indent=2).encode()+b'\n'),
                       ('staged-reuse-proof.json', Path(admission['proof_card']['path']).read_bytes())):
        (output/name).write_bytes(body)
        hashes[name] = hashlib.sha256(body).hexdigest()
    (output/'stage-result.json').write_text(json.dumps(dict(tree=tree, checks_state=state,
        evidence_state='complete' if state == 'passed' else 'partial', artifacts_sha256=hashes,
        missing_artifacts=[], qualification_mode='authenticated-check-reuse',
        derived_from=receipt['baseline']), indent=2)+'\n')
    print('Staged evidence:', output, flush=True)


def staged_reuse(wire_inputs=None):
    path = os.environ.get('GZ_VERIFY_STAGED_REUSE_PROOF')
    digest = os.environ.get('GZ_VERIFY_STAGED_REUSE_SHA256')
    if path is None or digest is None:
        raise ValueError('staged reuse requires both explicit Root proof inputs')
    if wire_inputs is not None:
        python_wire_input_directory(wire_inputs)
    tree = run(['git', 'write-tree'], capture_output=True, text=True).stdout.strip()
    admission = validate_staged_reuse(path, digest, tree)
    with staged_workspace(tree) as (candidate, directory, lifecycle):
        state, commands = 'checks_failed', []
        fresh = candidate/'artifacts/staged-reuse'
        fresh.mkdir(parents=True)
        env = os.environ.copy()
        for key in run(['git', 'rev-parse', '--local-env-vars'], capture_output=True, text=True).stdout.splitlines():
            env.pop(key, None)
        env.pop('GZ_VERIFY_STAGED_REUSE_PROOF', None)
        env.pop('GZ_VERIFY_STAGED_REUSE_SHA256', None)
        deadline = float(env[profile_process.DEADLINE_ENV])
        env[profile_process.DEADLINE_ENV] = str(deadline-90)
        try:
            admit_python_syntax(candidate, env=env)
            selected = [('python-apt', 'test_ci_ubuntu_sources.py'),
                        ('python-workflow', 'test_verification_workflow.py'),
                        ('python-reuse', 'test_staged_reuse.py'),
                        ('python-cache-reuse', 'test_ci_qualification_reuse.py'),
                        ('python-ci-shards', 'test_ci_profile_shards.py'),
                        ('python-prepared-cli', 'test_prepared_cli_execution.py')]
            if admission['source_equivalence'].get('release_admission_only'):
                selected = [('python-release-guard', 'test_release_guard.py'),
                            ('python-reuse', 'test_staged_reuse.py'),
                            ('python-cache-reuse', 'test_ci_qualification_reuse.py')]
            planned = [(label, [sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-p', name])
                       for label, name in selected]
            for label, command in planned:
                profile_process.remaining_budget(env, 30)
                lifecycle['child_started'] = True
                lifecycle['child_returned'] = False
                result = profile_process.run(command, cwd=candidate, env=env, directory=fresh,
                    label=label, timeout=min(300, profile_process.remaining_budget(env, 30)),
                    termination_grace=15, output_limit=16*1024**2)
                lifecycle['child_returned'] = True
                commands.append(dict(argv=command, cwd=str(candidate), actual_exit_code=result.returncode,
                    invocation_returned=True, child_reaped=True,
                    stdout='staged-reuse/'+label+'.stdout', stderr='staged-reuse/'+label+'.stderr',
                    stdout_sha256=hashlib.sha256((fresh/(label+'.stdout')).read_bytes()).hexdigest(),
                    stderr_sha256=hashlib.sha256((fresh/(label+'.stderr')).read_bytes()).hexdigest()))
            failed = [row for row in commands if type(row['actual_exit_code']) is not int or row['actual_exit_code'] != 0]
            if failed:
                raise ValueError('fresh staged reuse checks failed: '+repr([row['argv'] for row in failed]))
            validate_snapshot(tree, candidate, outputs=True)
            if run(['git', 'write-tree'], capture_output=True, text=True).stdout.strip() != tree:
                raise ValueError('index changed during staged reuse')
            for original, saved in admission['custody'].items():
                s = Path(original).lstat()
                if (s.st_dev, s.st_ino, s.st_uid, s.st_gid, s.st_mode, s.st_nlink,
                        s.st_size, s.st_mtime_ns, s.st_ctime_ns) != saved:
                    raise ValueError('staged reuse original changed during fresh checks')
            state = 'passed'
        finally:
            retain_staged_reuse(tree, candidate, admission, state, commands)
            lifecycle['retained'] = True


def staged(wire_inputs=None):
    if ('GZ_VERIFY_STAGED_REUSE_PROOF' in os.environ or 'GZ_VERIFY_STAGED_REUSE_SHA256' in os.environ):
        return staged_reuse(wire_inputs)
    if wire_inputs is not None:
        wire_inputs = python_wire_input_directory(wire_inputs)
    tree = run(["git", "write-tree"], capture_output=True, text=True).stdout.strip()
    with staged_workspace(tree) as (candidate, directory, lifecycle):
        state = "export_failed"
        failure = None
        try:
            changed = changed_sources({}, index=True)
            manifest = Path(directory) / "changed-lines.json"
            manifest.write_text(json.dumps({path: sorted(lines) for path, lines in changed.items()}))
            manifest.chmod(0o600)
            # Child Git commands must not inherit the caller's worktree or index.
            env = os.environ.copy()
            keys = run(["git", "rev-parse", "--local-env-vars"], capture_output=True, text=True).stdout.splitlines()
            for key in keys:
                env.pop(key, None)
            state = "checks_failed"
            command = [sys.executable, str(candidate / "scripts/verify.py"), "--changed-lines", str(manifest)]
            if wire_inputs is not None:
                command += ["--python-wire-inputs", str(wire_inputs)]
            deadline = env.get(profile_process.DEADLINE_ENV)
            if deadline is not None:
                deadline = float(deadline)
                env[profile_process.DEADLINE_ENV] = str(deadline - 90)
            env["GZ_VERIFY_BUDGET_CHILD"] = str(os.getpid())
            lifecycle['child_started'] = True
            try:
                profile_process.call(command, cwd=candidate, env=env, check=True,
                                     termination_grace=60, supervisor_deadline=deadline)
                lifecycle['child_returned'] = True
            except subprocess.CalledProcessError:
                lifecycle['child_returned'] = True
                raise
            state = "index_changed"
            if run(["git", "write-tree"], capture_output=True, text=True).stdout.strip() != tree:
                raise ValueError("index changed during verification")
            state = "passed"
        except BaseException as error:
            failure = error
            raise
        finally:
            try:
                retain_staged_evidence(tree, candidate, state)
                lifecycle['retained'] = True
            except Exception as error:
                if failure is None:
                    raise
                print(f"Could not retain staged evidence: {error}", file=sys.stderr)


PYTHON_SYNTAX_MAX_ENTRIES = 4096
PYTHON_SYNTAX_MAX_FILES = 1024
PYTHON_SYNTAX_MAX_FILE_BYTES = 4 * 1024**2
PYTHON_SYNTAX_MAX_TOTAL_BYTES = 32 * 1024**2
PYTHON_SYNTAX_MAX_DEPTH = 32


def admit_python_syntax(root=None, *, env=None):
    """Compile bounded owned Source bytes without importing or writing bytecode."""
    root = ROOT if root is None else Path(root)
    env = os.environ if env is None else env
    entries = files = total = 0
    def budget():
        profile_process.check_budget(env, 10)
    def identity(value):
        return ci_file_identity(value)
    def visit(parent_fd, name, relative, depth):
        nonlocal entries, files, total
        budget()
        if depth > PYTHON_SYNTAX_MAX_DEPTH or len(relative) > 1024:
            raise ValueError('owned Python syntax roster exceeds bounds')
        before = os.stat(name, dir_fd=parent_fd, follow_symlinks=False)
        if not stat.S_ISDIR(before.st_mode):
            raise ValueError('owned Python syntax directory is not a real directory')
        descriptor = os.open(name, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=parent_fd)
        try:
            if identity(os.fstat(descriptor)) != identity(before):
                raise ValueError('owned Python syntax directory changed')
            names = []
            with os.scandir(descriptor) as children:
                for child in children:
                    budget()
                    entries += 1
                    if entries > PYTHON_SYNTAX_MAX_ENTRIES:
                        raise ValueError('owned Python syntax roster exceeds bounds')
                    names.append(child.name)
            for child in sorted(names):
                budget()
                path = relative+'/'+child
                if len(path) > 1024:
                    raise ValueError('owned Python syntax path exceeds bounds')
                before_file = os.stat(child, dir_fd=descriptor, follow_symlinks=False)
                if stat.S_ISDIR(before_file.st_mode):
                    if child != '__pycache__':
                        visit(descriptor, child, path, depth+1)
                    continue
                if not stat.S_ISREG(before_file.st_mode):
                    raise ValueError('owned Python syntax entry is not regular Source')
                if not child.endswith('.py'):
                    continue
                files += 1
                total += before_file.st_size
                if (files > PYTHON_SYNTAX_MAX_FILES or before_file.st_size > PYTHON_SYNTAX_MAX_FILE_BYTES
                        or total > PYTHON_SYNTAX_MAX_TOTAL_BYTES):
                    raise ValueError('owned Python syntax input exceeds bounds')
                with os.fdopen(os.open(child, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK,
                                       dir_fd=descriptor), 'rb') as stream:
                    if identity(os.fstat(stream.fileno())) != identity(before_file):
                        raise ValueError('owned Python syntax file changed')
                    raw = stream.read(before_file.st_size+1)
                    budget()
                    if (len(raw) != before_file.st_size
                            or identity(os.fstat(stream.fileno())) != identity(before_file)
                            or identity(os.stat(child, dir_fd=descriptor, follow_symlinks=False)) != identity(before_file)):
                        raise ValueError('owned Python syntax file changed')
                try:
                    compile(raw, path, 'exec', dont_inherit=True)
                except (SyntaxError, ValueError, RecursionError) as error:
                    line = error.lineno if isinstance(error, SyntaxError) and type(error.lineno) is int else 0
                    raise ValueError(f'owned Python syntax invalid: {path!r}:{line}') from None
                budget()
                if identity(os.stat(child, dir_fd=descriptor, follow_symlinks=False)) != identity(before_file):
                    raise ValueError('owned Python syntax file changed')
            if (identity(os.fstat(descriptor)) != identity(before)
                    or identity(os.stat(name, dir_fd=parent_fd, follow_symlinks=False)) != identity(before)):
                raise ValueError('owned Python syntax directory changed')
        finally:
            os.close(descriptor)
    budget()
    before_root = root.lstat()
    if root.resolve() != root or not stat.S_ISDIR(before_root.st_mode):
        raise ValueError('owned Python syntax root is not canonical')
    descriptor = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        if identity(os.fstat(descriptor)) != identity(before_root):
            raise ValueError('owned Python syntax root changed')
        for name in ('scripts', 'tests'):
            visit(descriptor, name, name, 0)
        if (identity(os.fstat(descriptor)) != identity(before_root)
                or identity(root.lstat()) != identity(before_root)):
            raise ValueError('owned Python syntax root changed')
    finally:
        os.close(descriptor)
    budget()


def ensure_runtime_inputs():
    # The offline qualifiers must not race coverage's first dependency fetch.
    # Cargo honors the inherited offline policy; no lock repair or fallback.
    run(["cargo", "fetch", "--locked"])


def main():
    global ACTIVE_CI_SHARD
    os.environ["RUSTUP_TOOLCHAIN"] = "1.97.1"
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--staged", action="store_true")
    parser.add_argument("--coverage-only", action="store_true")
    modes.add_argument("--renderer-companion", action="store_true",
                       help="run the complete independent renderer profile on a second runner")
    modes.add_argument("--ci-ordinary-core", action="store_true",
                       help="CI producer: complete fmt/clippy/docs/Python/ordinary GPU rejection checks")
    modes.add_argument("--ci-headless-core", action="store_true",
                       help="CI producer: complete headless profile and Rapier/R9 qualifiers")
    modes.add_argument("--ci-renderer-core", action="store_true",
                       help="CI producer: the complete core renderer profile")
    modes.add_argument("--ci-aggregate-core", action="store_true",
                       help="authenticate and validate both completed core profile artifacts")
    modes.add_argument("--ci-aggregate-renderer", action="store_true",
                       help="join both independent renderer execution shards and apply full strict coverage")
    parser.add_argument("--ci-shard-index", type=int)
    parser.add_argument("--ci-shard-count", type=int)
    parser.add_argument("--ci-run-name", type=ci_profile_run_name)
    parser.add_argument("--ci-inputs", type=Path)
    parser.add_argument("--changed-lines", help=argparse.SUPPRESS)
    parser.add_argument("--python-wire-inputs", type=python_wire_input_directory,
                        default=os.environ.get("GZ_PYTHON_WIRE_INPUTS"),
                        help="exact retained Python client originals directory (default: GZ_PYTHON_WIRE_INPUTS)")
    args = parser.parse_args()
    ci_mode = args.ci_ordinary_core or args.ci_headless_core or args.ci_renderer_core or args.ci_aggregate_core or args.ci_aggregate_renderer
    if ci_mode and (args.ci_run_name is None or args.coverage_only or args.changed_lines is not None):
        parser.error("CI modes require --ci-run-name and cannot override the complete checks/diff")
    if args.ci_run_name is not None and args.changed_lines is not None:
        parser.error("CI components cannot override the current changed-line selection")
    if args.ci_run_name is not None and not (ci_mode or args.renderer_companion):
        parser.error("--ci-run-name is only a CI component parameter")
    if (args.ci_inputs is not None) != (args.ci_aggregate_core or args.ci_aggregate_renderer):
        parser.error("--ci-inputs is required only by a CI aggregate")
    if (args.ci_shard_index is None) != (args.ci_shard_count is None):
        parser.error("both shard parameters are required")
    if args.ci_shard_index is not None:
        if (args.ci_shard_count != CI_SHARD_COUNT or args.ci_shard_index not in range(CI_SHARD_COUNT) or args.ci_run_name is None
                or not (args.ci_headless_core or args.ci_renderer_core or args.renderer_companion)):
            parser.error("four execution shards are allowed only for a CI coverage producer")
        for key, value in (("GZ_VERIFY_CI_SHARD_INDEX", args.ci_shard_index), ("GZ_VERIFY_CI_SHARD_COUNT", CI_SHARD_COUNT)):
            if key in os.environ and os.environ[key] != str(value):
                parser.error("CI shard differs from workflow context")
        ACTIVE_CI_SHARD = (args.ci_shard_index, CI_SHARD_COUNT)
        profile_process.MAX_OWNED_COMMANDS = 4
    elif any(key in os.environ for key in ("GZ_VERIFY_CI_SHARD_INDEX", "GZ_VERIFY_CI_SHARD_COUNT")):
        parser.error("ambient shard context cannot activate a partial verifier")
    if args.ci_run_name is not None:
        if os.environ.get("GZ_CI_RUN_NAME", args.ci_run_name) != args.ci_run_name:
            parser.error("CI run name differs from workflow context")
        os.environ["GZ_CI_RUN_NAME"] = args.ci_run_name
    # The staged parent exports first; the child admits the exact staged bytes.
    if not args.staged:
        admit_python_syntax()
    # A staged child is a plain source export. Its Git parent checks upstream before export.
    if not args.changed_lines or (ROOT / ".git").exists():
        local_release_scope.check_upstream_port_history(ROOT)
    if args.renderer_companion:
        if args.staged:
            parser.error("a staged release check requires both profiles")
        coverage(args.changed_lines, renderer_companion=True, ci_run_name=args.ci_run_name)
        if args.ci_run_name is not None:
            finalize_ci_artifact_index(args.ci_run_name)
        return
    if args.ci_aggregate_core or args.ci_aggregate_renderer:
        aggregate_ci_profiles(args.ci_run_name, args.ci_inputs if args.ci_inputs.is_absolute()
                              else ROOT / args.ci_inputs, renderer_companion=args.ci_aggregate_renderer)
        return
    if args.ci_renderer_core:
        coverage(ci_profile="renderer", ci_run_name=args.ci_run_name)
        finalize_ci_artifact_index(args.ci_run_name)
        return
    if args.staged:
        staged(args.python_wire_inputs)
        return
    def ordinary_checks():
        if not args.coverage_only:
            run(["cargo", "fmt", "--all", "--", "--check"])
            run(["cargo", "clippy", "--locked", "--workspace", "--all-targets", "--keep-going", "--", "-D", "warnings"])
            render_packages = sorted(RENDER_PACKAGES | RENDER_SHARED_PACKAGES)
            selected = sum((["--package", name] for name in [*render_packages, TEST_SUPPORT_PACKAGE]), [])
            run(["cargo", "clippy", "--locked", "--all-targets", "--keep-going", *selected,
                 "--features", ",".join(RENDER_FEATURES), "--", "-D", "warnings"])
            doc_packages = sorted((RENDER_PACKAGES - {"gz-render-worker"}) | {"gz-sim-core", "gz-sim-scene"})
            doc_selected = sum((["--package", name] for name in doc_packages), [])
            run(["cargo", "test", "--locked", "--doc", *doc_selected, "--features", "gz-renderer/gpu"])
            run([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"])
            run(["cargo", "test", "--locked", "--workspace", "--doc"])
            # Check the independent ordinary Cargo library, with the same explicit
            # test selector that will subsequently work only in the coverage graph.
            run(["cargo", "test", "--locked", "-p", "gz-physics-gpu", "--test", "hardware_qualification",
                 "--", "--ignored", "--exact", "ordinary_build_rejects_the_software_qualification_selector"],
                env=dict(os.environ, GZ_GPU_TEST_SOFTWARE="llvmpipe", RUSTC_WORKSPACE_WRAPPER=""))
    def runtime_checks():
        run([sys.executable, "scripts/qualify-rapier-runtime.py"])
        client_command = [sys.executable, "scripts/qualify-python-wire-client.py"]
        if args.python_wire_inputs is not None:
            client_command += ["--offline-inputs", str(args.python_wire_inputs)]
        # The qualifier owns a separate-session server and its pidfd; let its
        # existing finite cleanup finish before the outer group is retired.
        run(client_command, termination_grace=40)
    if args.ci_ordinary_core:
        ordinary_checks()
        return
    def runtime_and_coverage():
        if (ci_execution_shard() is None or ci_execution_shard()[0] == 0):
            runtime_checks()
        coverage(args.changed_lines, ci_profile="headless" if args.ci_headless_core else None,
                 ci_run_name=args.ci_run_name)
    ensure_runtime_inputs()
    # The fixed-deadline live wire course needs CPU time, not competition with
    # an entire coverage build and nested physics workers on a four-core VM.
    # Its optimized, reusable auxiliary build runs before the headless profile;
    # ordinary and both renderer producers still run on independent VMs.
    if args.ci_headless_core:
        runtime_and_coverage()
    else:
        # Runtime qualifiers and headless share compiler products, so ALL their
        # build/execution/copy phases are ordered. Ordinary owns a separate lane.
        profile_process.run_many([ordinary_checks, lambda: coverage(
            args.changed_lines, before_headless=runtime_checks)], workers=2)
    if args.ci_headless_core:
        finalize_ci_artifact_index(args.ci_run_name)


def budgeted_main():
    """Bound the complete invocation, including export, cleanup and retention."""
    global STAGED_CACHE_ROOT, STAGED_CACHE_OWNER
    started = time.monotonic()
    os.environ["RUSTUP_TOOLCHAIN"] = "1.97.1"
    environment = os.environ.copy()
    child_marker = environment.get("GZ_VERIFY_BUDGET_CHILD")
    if child_marker is not None:
        # This is an inherited relationship, not a user-facing skip switch.
        parent = Path("/proc") / str(os.getppid())
        argv = (parent / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
        candidates = []
        for value in argv:
            path = Path(os.fsdecode(value))
            if path.parts[-2:] == ("scripts", "verify.py"):
                candidates.append(path if path.is_absolute() else Path(os.readlink(parent / "cwd")) / path)
        if (child_marker != str(os.getppid()) or profile_process.DEADLINE_ENV not in environment
                or os.readlink(parent / "exe") != os.readlink("/proc/self/exe")
                or len(candidates) != 1 or candidates[0].is_symlink()
                or candidates[0].read_bytes() != Path(__file__).read_bytes()):
            raise ValueError("unowned verification child context")
    deadline = profile_process.start_budget(environment)
    os.environ[profile_process.DEADLINE_ENV] = str(deadline)
    if child_marker is not None:
        os.environ[profile_process.DEADLINE_ENV] = str(deadline)
        if '--staged' in sys.argv:
            STAGED_CACHE_OWNER = os.getppid()
            STAGED_CACHE_ROOT = _locked_staged_cache(Path(environment['GZ_VERIFY_BUILD_CACHE']), STAGED_CACHE_OWNER)
        main()
        return
    # Match the already-qualified CI debug-info settings; do not spend the
    # delivery budget producing large unused DWARF files in disposable exports.
    os.environ.setdefault("CARGO_PROFILE_DEV_DEBUG", "0")
    os.environ.setdefault("CARGO_PROFILE_TEST_DEBUG", "0")
    os.environ.setdefault("CARGO_INCREMENTAL", "0")
    cpu_environment_defaults(os.environ)
    with build_cache():
        supervise_budget(os.environ.copy(), deadline, started=started)


def supervise_budget(environment, deadline, *, started=None):
    output = ROOT / "artifacts/verification"
    output.mkdir(parents=True, exist_ok=True)
    ordinary = "--ci-ordinary-core" in sys.argv[1:]
    if ordinary and any(path.name != "ci-resources.log" for path in output.iterdir()):
        raise ValueError("fresh ordinary CI verification output required")
    directory = Path(tempfile.mkdtemp(prefix="run-", dir=output))
    # Nested command owners stop before this supervisor. In particular, the
    # wire-client qualifier needs time to reap its separately owned server.
    # CI producers also leave 30 seconds for original evidence upload before
    # optional compiler-cache admission, whose >120-second guard stays intact.
    ci_cache_role = "--ci-run-name" in sys.argv[1:] and any(mode in sys.argv[1:] for mode in (
        "--ci-ordinary-core", "--ci-headless-core", "--ci-renderer-core", "--renderer-companion"))
    child_reserve = 150 if ci_cache_role else 120
    child = dict(environment, GZ_VERIFY_BUDGET_CHILD=str(os.getpid()),
                 GZ_VERIFY_DEADLINE=str(deadline - child_reserve))
    command = [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]]
    if started is None:
        started = time.monotonic()
    state = {"state": "failed", "passed": False, "deadline": deadline,
             "budget_seconds": profile_process.VERIFICATION_SECONDS,
             "command": command,
             "verifier_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
             "build_cache_namespace": environment.get("GZ_VERIFY_BUILD_CACHE"),
             "actual_exit_code": None, "invocation_returned": False,
             "child_reaped": None, "error": None}
    try:
        if ordinary:
            position = sys.argv.index("--ci-run-name")
            name = ci_profile_run_name(sys.argv[position + 1])
            state["ci_ordinary"] = dict(run=name, source_before=ci_source_identity(),
                                        source_after=None, artifact_files=None)
        result = profile_process.run(command, cwd=ROOT, env=child, directory=directory,
                                     label="verification", timeout=profile_process.VERIFICATION_SECONDS,
                                     output_limit=128 * 1024**2, termination_grace=90,
                                     supervisor_deadline=deadline)
        sys.stdout.write(result.stdout)
        sys.stderr.write(result.stderr)
        state["actual_exit_code"] = result.returncode
        state.update(invocation_returned=True, child_reaped=True)
        result.check_returncode()
        if ordinary:
            state["ci_ordinary"]["source_after"] = ci_source_identity()
            if state["ci_ordinary"]["source_before"] != state["ci_ordinary"]["source_after"]:
                raise ValueError("ordinary CI Source changed during checks")
        profile_process.remaining_budget(environment)
        state.update(state="passed", passed=True)
    except BaseException as error:
        state["error"] = repr(error)
        state["notes"] = list(getattr(error, "__notes__", []))
        print(f"Verification failed within the shared budget; partial output: {directory}", file=sys.stderr)
        raise
    finally:
        state["elapsed_seconds"] = time.monotonic() - started
        result_file = directory / "result.json"
        if ordinary and "ci_ordinary" in state:
            try:
                files = ci_artifact_manifest(output,
                    excluded_files=(str(result_file.relative_to(output)), "ci-resources.log"), prune_r9=False)
                if any(not key.startswith(directory.relative_to(output).as_posix() + "/") for key in files):
                    raise ValueError("ordinary CI original file escaped its guardian run")
                state["ci_ordinary"]["artifact_files"] = files
            except BaseException as error:
                if state["passed"]:
                    state.update(state="failed", passed=False, error=repr(error))
                    result_file.write_text(json.dumps(state, indent=2) + "\n")
                    raise
                state.setdefault("notes", []).append("ordinary artifact custody failed: " + repr(error))
        result_file.write_text(json.dumps(state, indent=2) + "\n")


if __name__ == "__main__":
    try:
        budgeted_main()
    except (ValueError, subprocess.CalledProcessError, subprocess.TimeoutExpired,
            profile_process.CommandInterrupted) as error:
        print(error, file=sys.stderr)
        for note in getattr(error, "__notes__", []):
            print(note, file=sys.stderr)
        if isinstance(error, subprocess.CalledProcessError):
            print(error.stdout or "", file=sys.stderr)
            print(error.stderr or "", file=sys.stderr)
        raise SystemExit(1)
