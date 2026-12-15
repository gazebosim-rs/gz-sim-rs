#!/usr/bin/env python3
# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Verify the current tree or an isolated copy of the Git index."""

import argparse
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
import time

# Keep the source-bound proto proof independent of renderer test support.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import local_release_scope
import local_scene_courses
import proto_inputs
import profile_process

ROOT = Path(__file__).resolve().parents[1]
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


@contextmanager
def build_cache():
    """Cache compiler products only; every invocation still runs fresh checks."""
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
                    "inputs": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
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
        try:
            os.environ["GZ_VERIFY_BUILD_CACHE"] = str(cache)
            os.environ["CARGO_TARGET_DIR"] = str(build_target("ordinary"))
            yield cache
        finally:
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


def load_profile_contract():
    path = ROOT / "planning/coverage-profiles.json"
    if path.is_symlink() or not path.is_file() or not path.resolve().is_relative_to(ROOT.resolve()):
        raise ValueError("missing or unsafe coverage profile contract")
    contract = json.loads(path.read_text())
    expected = {
        "version": 2,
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
    if contract != expected:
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


HEADLESS_TEST_GROUPS = ("primary", "cli", "scene")


def headless_test_groups(prepared):
    """Split only Cargo targets that the full feature-aware cold build selected."""
    roots = [row for row in prepared if row["profile"]["test"] and row.get("executable")]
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
                            if kind == "test" and packages == {package})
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


def headless_test_execution(command, prepared_output, directory, env, *, profile="headless"):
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
    (directory / f"{profile}-test-groups.json").write_text(json.dumps(plan, indent=2) + "\n")
    results = profile_process.run_many([
        dict(command=item["command"], cwd=ROOT, env=env, directory=directory,
             label="tests-" + item["name"]) for item in plan], workers=3)
    for item, result in zip(plan, results):
        if result.returncode:
            # --no-fail-fast applies across these Cargo commands as well.
            continue
        rows = cargo_build_rows(result.stdout)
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


def qualify_profile_workloads(name, crates, command, directory, env, artifacts, library_builds):
    def courses():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            return local_scene_courses.qualify(ROOT, directory, env, command, artifacts, name)
        return []

    def qualifications():
        raw_dir = directory / "raw"
        module_proof = check_gpu_module_dependencies(name, library_builds, Path(env["CARGO_TARGET_DIR"]))
        if module_proof:
            (directory / "gpu-module-ownership.json").write_text(json.dumps(module_proof, indent=2) + "\n")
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
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            local_release_scope.pressure_cases(ROOT, directory, env, artifacts)
        return module_proof

    def registered():
        if {"gz-sim-cli", "gz-sim-scene"} <= crates.keys():
            local_release_scope.registered_cases(ROOT, directory, env, artifacts, name)

    proof, examples, _registered = profile_process.run_many([qualifications, courses, registered], workers=3)
    return examples, proof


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
    env["RUSTFLAGS"] = ""
    env.pop("CARGO_ENCODED_RUSTFLAGS", None)
    env["RUSTC_WORKSPACE_WRAPPER"] = str(wrapper)
    cpu_environment_defaults(env)
    # An individual mapping per PID keeps counters from workers killed during
    # recovery. The paired relocation flag lives in rustc-coverage.py.
    profile_name = "%p-%m%c.profraw" if sys.platform == "linux" else "%p-%m.profraw"
    env["LLVM_PROFILE_FILE"] = str(raw_dir / profile_name)
    for key in ("GZ_RENDER_CLI_PATH", "GZ_RENDER_WORKER_PATH", "GZ_RENDER_EXECUTABLES_JSON"):
        env.pop(key, None)
    prepared_executables = None
    if name == "renderer":
        # Worker integration tests pass this exact path as the child's LLVM_PROFILE_FILE.
        env["GZ_RENDER_WORKER_PROFILE"] = str(raw_dir / f"worker-{profile_name}")
    if "gz-sim-cli" in crates:
        # Build the complete, identically instrumented target set before the
        # bounded execution. A cold workspace build took 13m22s on hosted CI.
        label = f"{name}-build"
        preparation = profile_process.run([*command, "--no-run", "--message-format=json"],
                                          cwd=ROOT, env=env, directory=directory, label=label)
        (directory / f"{label}-output.log").write_text(preparation.stdout + preparation.stderr)
        if preparation.returncode:
            raise subprocess.CalledProcessError(preparation.returncode, preparation.args,
                                                preparation.stdout, preparation.stderr)
        if name == "renderer":
            prepared_executables = renderer_executables(preparation.stdout, env["CARGO_TARGET_DIR"])
            env["GZ_RENDER_CLI_PATH"] = prepared_executables["gz-sim-rs"]["cargo_artifact"]["executable"]
            env["GZ_RENDER_WORKER_PATH"] = prepared_executables["gz-render-worker"]["cargo_artifact"]["executable"]
            env["GZ_RENDER_EXECUTABLES_JSON"] = json.dumps(prepared_executables)
    test_command = [*command, "--message-format=json"]
    host = next((line[6:] for line in version.splitlines() if line.startswith("host: ")), "")
    if name in ("headless", "renderer") and "gz-sim-cli" in crates and "-linux-" in host:
        # Isolate LLVM counters for the long robot example. Cargo supplies every
        # executable and its arguments; the runner execs other targets unchanged.
        runner = (directory / "coverage-test-runner").resolve()
        run(["rustc", "--edition=2024", "-O", str(ROOT / "scripts/coverage-test-runner.rs"),
             "-o", str(runner)])
        test_command += ["--config", f"target.{host}.runner=" + json.dumps([str(runner)])]
    if name == "renderer":
        # Preserve adapter identity in evidence, including for successful tests.
        test_command += ["--", "--nocapture"]
    grouped = name in ("headless", "renderer") and {"gz-sim-cli", "gz-sim-scene"} <= crates.keys()
    def execute_tests():
        if grouped:
            result = headless_test_execution(test_command, preparation.stdout, directory, env, profile=name)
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
    contract_path = ROOT / "planning/coverage-profiles.json"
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
    work = lambda: qualify_profile_workloads(name, crates, command, directory, env,
                                             artifacts, library_builds)
    if grouped:
        # Start the long pressure/replay course while the independent ordinary
        # test groups run, rather than appending it to their critical path.
        (courses, module_proof), result = profile_process.run_many([work, execute_tests], workers=2)
    else:
        courses, module_proof = work()
    artifacts.extend(courses)
    objects.extend(item["executable"] for item in courses)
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
    run([str(llvm / "llvm-profdata"), "merge", "-sparse", "--failure-mode=any",
         "--input-files=" + str(raw_inputs), "-o", str(merged)])
    export = [str(llvm / "llvm-cov"), "export", "--fatal-warnings", "-instr-profile=" + str(merged)]
    for binary in dict.fromkeys(objects):
        export += ["-object", binary]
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
        with (directory / "production-coverage.json").open("w") as output, (directory / "production-check.log").open("w") as errors:
            production_check = profile_process.call([
                str(production_auditor), "--check", "--current", str(ROOT), name,
                str(directory / "proto-coverage.json"), str(directory / "coverage.json"),
                str(directory / "coverage.lcov"), str(selection_file),
            ], cwd=ROOT, stdout=output, stderr=errors)
        if production_check.returncode:
            print((directory / "production-check.log").read_text(), file=sys.stderr)
    summary = check_coverage(report, crates, zero_executable)
    counts = {Path(file["filename"]).resolve(): file["summary"]["lines"]["count"]
              for data in report["data"] for file in data["files"]}
    changed_totals = check_changed_coverage(lcov, changed, crates, counts, zero_executable)
    object_evidence = []
    for artifact in artifacts:
        path = Path(artifact["executable"])
        with path.open("rb") as executable:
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
                    "auditor": str(proto_audit if path == (ROOT / proto_inputs.FACADE).resolve() else facade_audit)} for path in zero_executable},
                "objects": object_evidence}
    evidence["gpu_module_ownership"] = module_proof
    evidence["test_profile"] = {"opt_level": 1, "debug_assertions": True, "overflow_checks": True}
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


def cpu_environment_defaults(environment):
    processors = os.cpu_count() or 1
    if hasattr(os, "sched_getaffinity"):
        try:
            processors = min(processors, len(os.sched_getaffinity(0)))
        except OSError:
            pass
    processors = max(1, processors)
    # Keep an explicit legacy request before installing our libtest default.
    environment.setdefault("GZ_COVERAGE_CASE_WORKERS", environment.get(
        "RUST_TEST_THREADS", str(max(1, min(4, processors // 2)))))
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


def ci_artifact_manifest(directory):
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
            if len(relative.parts) == 2 and relative.parts[0] == "python-wire-client" and name in excluded:
                directories.remove(name)
                continue
            if path.is_symlink() or path.resolve() != path or not path.is_dir():
                raise ValueError("unsafe CI artifact member")
        for name in sorted(files):
            path = parent / name; relative = path.relative_to(directory)
            if path.is_symlink() or path.resolve() != path or not path.is_file():
                raise ValueError("unsafe CI artifact member")
            if relative.as_posix() in ("profile-index.json", "ci-resources.log"):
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
    # The headless producer calls this only AFTER ordinary checks AND coverage
    # join successfully, so R9/runtime files cannot be hashed mid-production.
    out = ROOT / "artifacts/coverage"
    path = out / "profile-index.json"
    index = json.loads(path.read_text())
    if index.get("run") != run_name or index.get("ci_source") != ci_source_identity():
        raise ValueError("CI component Source/index changed before completion")
    index.update(artifact_files=ci_artifact_manifest(out), ci_component_complete=True)
    path.write_text(json.dumps(index, indent=2) + "\n")


def ci_current_inputs_proof(environment):
    # This maintained helper authenticates the actual current upstream jobs and
    # immutable needs-output index digests; no local JSON is an authority.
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
            or evidence.get("test_profile") != dict(opt_level=1, debug_assertions=True, overflow_checks=True)):
        raise ValueError("CI profile Source/compiler/test graph differs")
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


def aggregate_ci_profiles(run_name, inputs):
    ci_profile_run_name(run_name)
    proof = ci_current_inputs_proof(os.environ)  # Authenticate BEFORE reading inputs.
    if run_name != f"profiles-ci-{proof['run_id']}-{proof['attempt']}":
        raise ValueError("CI run name differs from authenticated upstream roles")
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
                                   producer_index_sha256=proof["index_sha256"]))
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
                                 ROOT / "planning/coverage-profiles.json", ROOT / "scripts/proto_inputs.py",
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


def coverage(changed_file=None, *, renderer_companion=False, ci_profile=None, ci_run_name=None):
    if (ci_profile not in (None, "headless", "renderer")
            or (ci_profile is not None and (renderer_companion or ci_run_name is None))):
        raise ValueError("invalid CI coverage profile selection")
    if ci_run_name is not None:
        ci_profile_run_name(ci_run_name)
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
    wrapper = ROOT / "scripts/rustc-coverage.py"
    digest = hashlib.sha256(wrapper.read_bytes()).hexdigest()
    wrapper_cache = build_target("wrappers")
    wrapper_cache.mkdir(parents=True, exist_ok=True)
    executable = wrapper_cache / f"rustc-coverage-{digest}"
    if not executable.exists():
        with executable.open("xb") as stream:
            stream.write(wrapper.read_bytes())
        executable.chmod(0o755)
    if (executable.is_symlink() or executable.resolve() != executable
            or executable.read_bytes() != wrapper.read_bytes()
            or not executable.stat().st_mode & 0o111):
        raise ValueError("cached compiler wrapper differs from current Source")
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
    run(["cargo", "test", *audit_args])
    run(["cargo", "build", *audit_args])
    auditor = audit_target / "release/gz-production-coverage-audit"
    reports, zero_sources = {}, {}
    jobs = [lambda name=name, crates=crates, command=command: profile_coverage(
                name, crates, command, run_dir / name, changed, executable, llvm, version,
                production_auditor=auditor)
            for name, (crates, command) in selected.items()]
    # Profiles have separate Cargo targets, fresh RAW directories and evidence.
    # Their feature graphs never compete for the same Cargo build lock.
    results = profile_process.run_many(jobs, workers=2)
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


def validate_snapshot(tree, candidate):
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
    actual_paths = {str(path.relative_to(candidate)) for path in candidate.rglob("*")}
    if actual_paths != expected:
        raise ValueError("exported paths differ from staged tree")


def export_snapshot(tree, candidate):
    candidate.mkdir()
    with tempfile.TemporaryDirectory(prefix="gz-sim-export-index-") as directory:
        env = dict(os.environ, GIT_INDEX_FILE=str(Path(directory) / "index"))
        run(["git", "read-tree", tree], env=env)
        run(["git", "checkout-index", "--all", f"--prefix={candidate}/"], env=env)
    validate_snapshot(tree, candidate)


def retain_profile_evidence(candidate, output, hashes, missing):
    """Copy separate raw evidence, rejecting symlinks and incomplete profiles."""
    coverage = candidate / "artifacts/coverage"
    index = coverage / "profile-index.json"
    if index.is_symlink():
        raise ValueError("unsafe profile index")
    if not index.exists():
        return  # Older staged callers can still retain their legacy evidence.
    if not index.resolve().is_relative_to(candidate.resolve()):
        raise ValueError("unsafe profile index")
    data = json.loads(index.read_text())
    run_name = data.get("run", "")
    if not (re.fullmatch(r"profiles-[a-z0-9_]+", run_name) or re.fullmatch(r"profiles-ci-[1-9][0-9]*-[1-9][0-9]*", run_name)) or data.get("profiles") != ["headless", "renderer"]:
        raise ValueError("invalid staged profile index")
    (output / "profile-index.json").write_bytes(index.read_bytes())
    hashes["profile-index.json"] = hashlib.sha256(index.read_bytes()).hexdigest()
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
        if local_product:
            required.extend(local_release_scope.receipt_files(candidate, base, profile))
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
        for source in entries:
            name = str(source.relative_to(coverage))
            if (not source.is_file() or source.is_symlink()
                    or not source.resolve().is_relative_to(candidate.resolve())):
                missing.append(name)
                continue
            target = output / name
            target.parent.mkdir(parents=True, exist_ok=True)
            blob = source.read_bytes()
            target.write_bytes(blob)
            hashes[name] = hashlib.sha256(blob).hexdigest()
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


def staged(wire_inputs=None):
    if wire_inputs is not None:
        wire_inputs = python_wire_input_directory(wire_inputs)
    tree = run(["git", "write-tree"], capture_output=True, text=True).stdout.strip()
    with tempfile.TemporaryDirectory(prefix="gz-sim-index-") as directory:
        candidate = Path(directory) / "repo"
        state = "export_failed"
        failure = None
        try:
            export_snapshot(tree, candidate)
            changed = changed_sources({}, index=True)
            manifest = Path(directory) / "changed-lines.json"
            manifest.write_text(json.dumps({path: sorted(lines) for path, lines in changed.items()}))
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
            profile_process.call(command, cwd=candidate, env=env, check=True,
                                 termination_grace=60, supervisor_deadline=deadline)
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
            except Exception as error:
                if failure is None:
                    raise
                print(f"Could not retain staged evidence: {error}", file=sys.stderr)


def main():
    os.environ["RUSTUP_TOOLCHAIN"] = "1.97.1"
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--staged", action="store_true")
    parser.add_argument("--coverage-only", action="store_true")
    modes.add_argument("--renderer-companion", action="store_true",
                       help="run the complete independent renderer profile on a second runner")
    modes.add_argument("--ci-headless-core", action="store_true",
                       help="CI producer: all ordinary checks plus the complete headless profile")
    modes.add_argument("--ci-renderer-core", action="store_true",
                       help="CI producer: the complete core renderer profile")
    modes.add_argument("--ci-aggregate-core", action="store_true",
                       help="authenticate and validate both completed core profile artifacts")
    parser.add_argument("--ci-run-name", type=ci_profile_run_name)
    parser.add_argument("--ci-inputs", type=Path)
    parser.add_argument("--changed-lines", help=argparse.SUPPRESS)
    parser.add_argument("--python-wire-inputs", type=python_wire_input_directory,
                        default=os.environ.get("GZ_PYTHON_WIRE_INPUTS"),
                        help="exact retained Python client originals directory (default: GZ_PYTHON_WIRE_INPUTS)")
    args = parser.parse_args()
    ci_mode = args.ci_headless_core or args.ci_renderer_core or args.ci_aggregate_core
    if ci_mode and (args.ci_run_name is None or args.coverage_only or args.changed_lines is not None):
        parser.error("CI modes require --ci-run-name and cannot override the complete checks/diff")
    if args.ci_run_name is not None and args.changed_lines is not None:
        parser.error("CI components cannot override the current changed-line selection")
    if args.ci_run_name is not None and not (ci_mode or args.renderer_companion):
        parser.error("--ci-run-name is only a CI component parameter")
    if (args.ci_inputs is not None) != args.ci_aggregate_core:
        parser.error("--ci-inputs is required only by --ci-aggregate-core")
    if args.ci_run_name is not None:
        if os.environ.get("GZ_CI_RUN_NAME", args.ci_run_name) != args.ci_run_name:
            parser.error("CI run name differs from workflow context")
        os.environ["GZ_CI_RUN_NAME"] = args.ci_run_name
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
    if args.ci_aggregate_core:
        aggregate_ci_profiles(args.ci_run_name, args.ci_inputs if args.ci_inputs.is_absolute()
                              else ROOT / args.ci_inputs)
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
        run([sys.executable, "scripts/qualify-rapier-runtime.py"])
        client_command = [sys.executable, "scripts/qualify-python-wire-client.py"]
        if args.python_wire_inputs is not None:
            client_command += ["--offline-inputs", str(args.python_wire_inputs)]
        # The qualifier owns a separate-session server and its pidfd; let its
        # existing finite cleanup finish before the outer group is retired.
        run(client_command, termination_grace=40)
    # Independent lint/docs/wire/runtime checks overlap coverage preparation.
    # Their output namespaces and Cargo build lanes stay separate.
    profile_process.run_many([ordinary_checks, lambda: coverage(
        args.changed_lines, ci_profile="headless" if args.ci_headless_core else None,
        ci_run_name=args.ci_run_name)], workers=2)
    if args.ci_headless_core:
        finalize_ci_artifact_index(args.ci_run_name)


def budgeted_main():
    """Bound the complete invocation, including export, cleanup and retention."""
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
    directory = Path(tempfile.mkdtemp(prefix="run-", dir=output))
    # Nested command owners stop before this supervisor. In particular, the
    # wire-client qualifier needs time to reap its separately owned server.
    child = dict(environment, GZ_VERIFY_BUDGET_CHILD=str(os.getpid()),
                 GZ_VERIFY_DEADLINE=str(deadline - 120))
    command = [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]]
    if started is None:
        started = time.monotonic()
    state = {"state": "failed", "passed": False, "deadline": deadline,
             "budget_seconds": profile_process.VERIFICATION_SECONDS,
             "command": command,
             "verifier_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
             "actual_exit_code": None, "invocation_returned": False,
             "child_reaped": None, "error": None}
    try:
        result = profile_process.run(command, cwd=ROOT, env=child, directory=directory,
                                     label="verification", timeout=profile_process.VERIFICATION_SECONDS,
                                     output_limit=128 * 1024**2, termination_grace=90,
                                     supervisor_deadline=deadline)
        sys.stdout.write(result.stdout)
        sys.stderr.write(result.stderr)
        state["actual_exit_code"] = result.returncode
        state.update(invocation_returned=True, child_reaped=True)
        result.check_returncode()
        profile_process.remaining_budget(environment)
        state.update(state="passed", passed=True)
    except BaseException as error:
        state["error"] = repr(error)
        state["notes"] = list(getattr(error, "__notes__", []))
        print(f"Verification failed within the shared budget; partial output: {directory}", file=sys.stderr)
        raise
    finally:
        state["elapsed_seconds"] = time.monotonic() - started
        (directory / "result.json").write_text(json.dumps(state, indent=2) + "\n")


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
