# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Additional release checks for a checkout that physically ships local physics."""
import hashlib
import json
import math
import os
import stat
from pathlib import Path
import re
import subprocess
import tomllib
import time

import profile_process

UPSTREAM = frozenset("""
gz-assets gz-camera-output gz-mcap gz-physics gz-physics-rapier gz-physics-tpe gz-ros-bridge
gz-render-client gz-render-frame gz-render-protocol gz-render-scene gz-render-worker
gz-renderer gz-sensors gz-sim-cli gz-sim-core gz-sim-proto gz-sim-scene gz-sim-server
""".split())
LOCAL = frozenset({"gz-physics-multifidelity", "gz-physics-xpbd", "gz-physics-gpu"})
TEST_SUPPORT = "gz-render-test-support"
WORKER = "gz-physics-distributed"
GPU_REFERENCE = "docs/measurements/local-manipulation/physics-mvp-216a6e1-platform.json"
GPU_REFERENCE_SHA256 = "f058cfbe8b955964d0882b44f1959f37411b86a3f97c93d1d180d52ad7c7dcbe"
SERIAL = "crates/gz-sim-cli/examples/serial_transfer.rs"
# Complete fixed matrix: five half-ms and four historical friction/load cells.
# Every cell retains observe/direct/guarded plus the original cold/reset equality.
PRESSURE_CELLS = (
    ("half_ms_mu028_n0", 500, 2, 6201, 64, 0.28, 0),
    ("half_ms_mu028_n6", 500, 2, 6201, 64, 0.28, 6),
    ("half_ms_mu028_n8", 500, 2, 6201, 64, 0.28, 8),
    ("half_ms_mu028_n12", 500, 2, 6201, 64, 0.28, 12),
    ("half_ms_mu035_n8", 500, 2, 6201, 64, 0.35, 8),
    ("historical_mu028_n0", 1000, 1, 6200, 65, 0.28, 0),
    ("historical_mu028_n6", 1000, 1, 6200, 65, 0.28, 6),
    ("historical_mu028_n8", 1000, 1, 6200, 65, 0.28, 8),
    ("historical_mu028_n12", 1000, 1, 6200, 65, 0.28, 12),
)
PRESSURE = tuple("carry::tests::pressure_tests::serial_pressure_" + row[0]
                 for row in PRESSURE_CELLS)


def pressure_cell_roster():
    return [dict(case=case, physics_us=us, control_ms=control, pull_start_ms=start,
                 pull_duration_ms=duration, friction=mu, pull_force_n=force,
                 modes=["observe", "direct", "guarded"])
            for case, (_, us, control, start, duration, mu, force) in zip(PRESSURE, PRESSURE_CELLS)]


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_inventory(root, metadata, covered_packages):
    """Refuse to treat Cargo filters or default features as a source distribution."""
    root = root.resolve()
    source = root / "crates"
    check_distributed_definitions(root)
    require(not (source / WORKER).exists() and not (source / WORKER).is_symlink(),
            "distributed physics source is present")
    ids = set(metadata["workspace_members"])
    workspace = [p for p in metadata["packages"] if p["id"] in ids]
    names = {p["name"] for p in workspace}
    require(len(names) == len(workspace) == len(ids), "duplicate or absent Cargo workspace member")
    require((UPSTREAM | LOCAL | {TEST_SUPPORT}) <= names,
            f"missing required packages: {sorted((UPSTREAM | LOCAL | {TEST_SUPPORT}) - names)}")
    registered = {Path(p["manifest_path"]).resolve() for p in workspace}
    for manifest in source.rglob("Cargo.toml"):
        require(manifest.resolve() in registered, f"unregistered physical crate {manifest}")
    locked = tomllib.loads((root / "Cargo.lock").read_text())
    require(not any(p["name"] == WORKER for p in locked["package"]), "worker in Cargo.lock")
    for package in workspace:
        manifest = Path(package["manifest_path"])
        require(manifest == manifest.resolve() and manifest.is_relative_to(root),
                f"manifest outside the local checkout: {manifest}")
        require(package["name"] != WORKER and
                not any(d["name"] == WORKER for d in package["dependencies"]) and
                "distributed-physics" not in package["features"] and
                not any(t["name"] == "physics_worker" for t in package["targets"]),
                f"worker target, feature or dependency in {manifest}")
    gpu = next(p for p in workspace if p["name"] == "gz-physics-gpu")
    child = source / "gz-physics-gpu/src/bin/gz_pair_worker.rs"
    require(child.is_file() and child == child.resolve()
            and any(t["name"] == "gz_pair_worker" and t["kind"] == ["bin"]
                    and Path(t["src_path"]) == child for t in gpu["targets"]),
            "local GPU subprocess is missing from the shipped Cargo graph")
    require(set(covered_packages) == names - {TEST_SUPPORT},
            "profile production package union differs from the shipped Cargo workspace")


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def require_cases(stdout, names):
    summaries = [line for line in stdout.splitlines() if line.startswith("test result:")]
    require(summaries and summaries[-1].startswith(
        f"test result: ok. {len(names)} passed; 0 failed; 0 ignored;"),
        "local case summary is incomplete")
    passes = re.findall(r"^test (.+) \.\.\. ok$", stdout, re.MULTILINE)
    require(sorted(passes) == sorted(names), "local case identity differs from the required names")


def pressure_cases(root, directory, env, artifacts, *, prepared=None, on_reaped=None):
    """Run every unchanged pressure cell once within two existing process slots."""
    require(on_reaped is None or callable(on_reaped), "pressure reap observer must be callable")
    source = root / SERIAL
    target = Path(env["CARGO_TARGET_DIR"]).resolve()
    matches = [a for a in artifacts if a["profile"]["test"] is True and
               a["target"]["src_path"] == str(source) and a["target"]["kind"] == ["example"]]
    require(len(matches) == 1, "missing or ambiguous serial-transfer example test program")
    exe = Path(matches[0]["executable"])
    require(exe == exe.resolve() and exe.is_file() and exe.is_relative_to(target)
            and str(exe) in matches[0]["filenames"], "unbound serial-transfer test executable")
    before = digest(exe)
    if prepared is not None:
        info = prepared.lstat()
        require(prepared == directory / "pressure-prepared" and prepared.resolve() == prepared
                and stat.S_ISREG(info.st_mode) and info.st_uid == os.getuid()
                and info.st_nlink == 1 and stat.S_IMODE(info.st_mode) == 0o500
                and digest(prepared) == before, "unbound early pressure executable copy")
        exe = prepared
    raw = Path(env["LLVM_PROFILE_FILE"])
    jobs = []
    for index, case in enumerate(PRESSURE):
        label = f"local-pressure-{index}"
        local_env = dict(env, LLVM_PROFILE_FILE=str(raw.with_name(label + "-" + raw.name)))
        jobs.append(dict(command=[str(exe), "--ignored", "--exact", "--test-threads=1", case],
                         cwd=root, env=local_env, directory=directory, label=label))
    # Separate processes isolate cells while retaining only TWO worker slots.
    # Cargo's two leases belong to this whole batch, not each of its nine cells.
    # A normal batch return (even with a nonzero child) means all owners reaped;
    # any exception/unconfirmed cleanup retains the leases for batch failure.
    # Observational wall time only: a faulty clock cannot qualify or invalidate
    # the original process results, and overlapping child times are never summed.
    try:
        started = time.monotonic()
    except Exception:
        started = None
    results = profile_process.run_many(jobs, workers=2)
    try:
        elapsed = time.monotonic() - started if type(started) in (int, float) else None
        if elapsed is not None and (not math.isfinite(elapsed) or elapsed < 0):
            elapsed = None
    except Exception:
        elapsed = None
    require(len(results) == len(PRESSURE), "pressure process result roster changed")
    if on_reaped is not None:
        on_reaped(0)
        on_reaped(1)
    for channel in ("stdout", "stderr"):
        # Preserve original transcripts in stable case order; never invent an
        # aggregate libtest summary for the independent one-cell processes.
        (directory / ("local-pressure." + channel)).write_text(
            "".join(getattr(result, channel) for result in results))
    processes = []
    for case, job, result in zip(PRESSURE, jobs, results):
        result.check_returncode()
        require_cases(result.stdout, [case])
        require(any(p.stat().st_size for p in raw.parent.glob(job["label"] + "-*.profraw")),
                f"local pressure case produced no counters: {case}")
        processes.append(dict(case=case, command=job["command"], returncode=result.returncode,
                              stdout=job["label"] + ".stdout", stderr=job["label"] + ".stderr",
                              stdout_sha256=digest(directory / (job["label"] + ".stdout")),
                              stderr_sha256=digest(directory / (job["label"] + ".stderr"))))
    require(before == digest(exe), "serial-transfer test executable changed")
    receipt = {"source": SERIAL, "cases": list(PRESSURE), "cells": pressure_cell_roster(),
               "workers": 2, "scenario_count": 27, "source_sha256": digest(source),
               "target_sha256": before, "stdout_sha256": digest(directory / "local-pressure.stdout"),
               "stderr_sha256": digest(directory / "local-pressure.stderr"), "processes": processes}
    if elapsed is not None:
        receipt["batch_elapsed_seconds"] = elapsed
    (directory / "local-pressure.json").write_text(json.dumps(receipt, indent=2) + "\n")


def check_pressure_receipt(directory, pressure):
    """Validate the exact complete matrix, original cell channels and combined view."""
    require(pressure.get("cases") == list(PRESSURE)
            and json.dumps(pressure.get("cells"), sort_keys=True) == json.dumps(pressure_cell_roster(), sort_keys=True)
            and type(pressure.get("workers")) is int and pressure["workers"] == 2
            and type(pressure.get("scenario_count")) is int and pressure["scenario_count"] == 27,
            "staged pressure cell roster changed")
    processes = pressure.get("processes", [])
    require(len(processes) == len(PRESSURE), "staged pressure process roster changed")
    combined = {"stdout": [], "stderr": []}
    for index, (case, row) in enumerate(zip(PRESSURE, processes)):
        label = f"local-pressure-{index}"
        require(row.get("case") == case and type(row.get("returncode")) is int
                and row["returncode"] == 0, "staged pressure case did not pass")
        command = row.get("command", [])
        require(len(command) == 5 and command[1:] == ["--ignored", "--exact", "--test-threads=1", case],
                "staged pressure case arguments changed")
        for channel in combined:
            filename = label + "." + channel
            path = directory / filename
            require(row.get(channel) == filename and digest(path) == row.get(channel + "_sha256"),
                    "staged pressure original channel changed")
            combined[channel].append(path.read_text())
        require_cases(combined["stdout"][-1], [case])
    for channel, bodies in combined.items():
        path = directory / ("local-pressure." + channel)
        require(path.read_text() == "".join(bodies)
                and digest(path) == pressure.get(channel + "_sha256"),
                "staged pressure combined channel changed")

def check_gpu_roster(root, receipt):
    """Prevent a shrinking ignored-test list from passing a software or hardware run."""
    reference = root / GPU_REFERENCE
    require(digest(reference) == GPU_REFERENCE_SHA256, "GPU baseline differs")
    required = {r["source"]: set(r["tests"])
                for r in json.loads(reference.read_text())["hardware_targets"]}
    require(len(required) == 16 and sum(map(len, required.values())) == 92,
            "invalid GPU baseline inventory")
    observed = {}
    for row in receipt["targets"]:
        names = row["passed"]
        require(isinstance(names, list) and all(isinstance(n, str) for n in names)
                and len(set(names)) == len(names) and row["source"] not in observed,
                "duplicate or invalid GPU result")
        observed[row["source"]] = set(names)
    for target, names in required.items():
        missing = names - observed.get(target, set())
        require(not missing, f"{target}: missing Vulkan cases {sorted(missing)}")


CASE_FILE = "planning/local-physics-cases.json"
CASE_SHA256 = "a8780777979e4afd9530ffbfab4569d2f6a769a4b4afec160dbe0e2462e251f5"


PORT_PROOF = "planning/local-port-baseline"
PORT_INPUTS = tuple(f"{PORT_PROOF}/{name}" for name in
                    ("ownership.json", "summary.json", "software.json", "scene.stdout"))
OWNERSHIP_SHA256 = "b0ed2096105591d045794847439798aad0737f7d23bf2a3e91d6e303d77582d6"
INTEGRATION_RECEIPT_SHA256 = "eeab4a808f45f66dd47bd9361fb1b56b250114e44849bd2ee091848ccb9ebd84"
SCENE_LIB = "crates/gz-sim-scene/src/lib.rs"
DISTRIBUTED_CASES = (
    "deformable::plane_readout::tests::worker_cannot_accept_local_only_sensor_and_publish_zero",
    "distributed_hinge::backend::tree::dispatch_tests::neighboring_worlds_cannot_select_a_different_physics_profile",
)


# Historical qualified harness occurrences, not a discovery-based name filter.
WIRE_PORT_RENAMES = (
    ("crates/gz-sim-server/tests/native.rs",
     "cpp_client_observes_light_pose_groups_owned_ids_and_loaded_reset",
     "wire_client_observes_light_pose_groups_owned_ids_and_loaded_reset",
     "crates/gz-sim-server/tests/native.rs"),
    ("crates/gz-sim-server/src/lib.rs",
     "tests::native_force_tests::real_cpp_publisher_controls_loaded_joint_force_on_all_dynamic_engines",
     "tests::native_force_tests::real_wire_publisher_controls_loaded_joint_force_on_all_dynamic_engines",
     "crates/gz-sim-server/tests/private/native_forces.rs"),
    ("crates/gz-sim-server/src/lib.rs",
     "tests::native_force_tests::unread_native_force_queue_is_discarded_when_subscriptions_restart",
     "tests::native_force_tests::unread_wire_force_queue_is_discarded_when_subscriptions_restart",
     "crates/gz-sim-server/tests/private/native_forces.rs"),
)
WIRE_PORT_CANCELLATIONS = (
    ("crates/gz-sim-server/tests/native.rs",
     "cpp_client_controls_a_real_sdf_world_and_observes_exact_clock_time",
     "crates/gz-sim-server/tests/native.rs"),
    ("crates/gz-sim-server/tests/native.rs",
     "zenoh_peer::tests::mismatched_or_unusable_selected_metadata_is_rejected",
     "tests/support/zenoh_peer.rs"),
    ("crates/gz-sim-server/tests/native.rs",
     "zenoh_peer::tests::selected_metadata_controls_runtime_without_overwriting_case_config",
     "tests/support/zenoh_peer.rs"),
    ("crates/gz-sim-server/src/lib.rs",
     "tests::native_force_tests::zenoh_peer::tests::mismatched_or_unusable_selected_metadata_is_rejected",
     "tests/support/zenoh_peer.rs"),
    ("crates/gz-sim-server/src/lib.rs",
     "tests::native_force_tests::zenoh_peer::tests::selected_metadata_controls_runtime_without_overwriting_case_config",
     "tests/support/zenoh_peer.rs"),
)


def wire_port_definition_count(root, source, name):
    """Check only the exact reviewed definition leaf, never infer runnable names."""
    path = root / source
    require(not path.is_symlink() and path.resolve().is_relative_to(root),
            f"unsafe wire port definition source: {source}")
    if not path.exists():
        return 0
    require(path.is_file() and path == path.resolve(),
            f"nonordinary wire port definition source: {source}")
    leaf = re.escape(name.rsplit("::", 1)[-1])
    return len(re.findall(r"(?m)^\s*(?:pub(?:\([^)]*\))?\s+)?(?:async\s+)?fn\s+" +
                          leaf + r"\s*\(", path.read_text()))


def current_wire_port_cases(root, ports):
    """Apply the closed owner-reviewed D34 overlay to the unchanged 1085 history."""
    root = root.resolve()
    require(isinstance(ports, dict) and all(isinstance(names, list) and
            all(isinstance(name, str) and name for name in names) and
            len(names) == len(set(names)) for names in ports.values()),
            "duplicate or invalid historical wire port selection")
    require(sum(map(len, ports.values())) == 1085,
            "historical local wire port selection differs")
    changes = [(source, old) for source, old, *_ in WIRE_PORT_RENAMES]
    changes.extend((source, old) for source, old, _ in WIRE_PORT_CANCELLATIONS)
    require(len(WIRE_PORT_RENAMES) == 3 and len(WIRE_PORT_CANCELLATIONS) == 5
            and len(changes) == len(set(changes)) == 8,
            "duplicate or invalid closed wire port overlay")
    require(len({(definition, old.rsplit("::", 1)[-1])
                 for _, old, definition in WIRE_PORT_CANCELLATIONS}) == 3,
            "wire cancellation body inventory differs")
    projected = {source: names[:] for source, names in ports.items()}
    for source, old in changes:
        require(source in projected and projected[source].count(old) == 1,
                f"missing historical wire port identity: {source}: {old}")
    for source, old, new, definition in WIRE_PORT_RENAMES:
        require(new not in projected[source], f"wire port identity collision: {source}: {new}")
        require(wire_port_definition_count(root, definition, old) == 0,
                f"stale wire port definition: {definition}: {old}")
        require(wire_port_definition_count(root, definition, new) == 1,
                f"missing or duplicate current wire port definition: {definition}: {new}")
        projected[source][projected[source].index(old)] = new
    for source, old, definition in WIRE_PORT_CANCELLATIONS:
        require(wire_port_definition_count(root, definition, old) == 0,
                f"cancelled wire port definition returned: {definition}: {old}")
        projected[source].remove(old)
    require(sum(map(len, projected.values())) == 1080 and
            all(len(names) == len(set(names)) for names in projected.values()),
            "current wire port selection differs")
    return projected


def check_distributed_definitions(root):
    names = [name.rsplit("::", 1)[1].encode() for name in DISTRIBUTED_CASES]
    for source in (root / "crates").rglob("*.rs"):
        data = source.read_bytes()
        require(not any(name in data for name in names),
                f"distributed case definition returned to the local source: {source}")


def check_upstream_port_history(root):
    """Inspect the pinned upstream commit before verification or an index export."""
    proof = port_ownership(root)
    base = proof["upstream"]
    tree = subprocess.check_output(["git", "rev-parse", "--verify", base + "^{tree}"],
                                   cwd=root, text=True).strip()
    require(tree == proof["upstream_tree"], "upstream port tree differs")
    definitions = [name.rsplit("::", 1)[1] for name in DISTRIBUTED_CASES]
    args = [argument for name in definitions for argument in ("-e", name)]
    result = subprocess.run(["git", "grep", "-F", *args, base, "--", "*.rs"],
                            cwd=root, capture_output=True)
    require(result.returncode == 1, "distributed definition present or upstream search failed")


def port_ownership(root):
    path = root / PORT_PROOF / "ownership.json"
    require(digest(path) == OWNERSHIP_SHA256, "distributed case ownership record differs")
    proof = json.loads(path.read_text())
    require(proof["target"] == SCENE_LIB and set(proof["cases"]) == set(DISTRIBUTED_CASES),
            "invalid distributed case disposition")
    for name, method in proof["cases"].items():
        require(hashlib.sha256(method["definition"].encode()).hexdigest() == method["method_sha256"]
                and f'fn {name.rsplit("::", 1)[1]}(' in method["definition"],
                "distributed method definition differs")
    return proof


def retained_port_cases(root, ports):
    """Partition the intact integrated inventory using immutable, named execution evidence."""
    proof = port_ownership(root)
    original = root / PORT_PROOF
    summary = original / "summary.json"
    require(digest(summary) == INTEGRATION_RECEIPT_SHA256, "full integration receipt differs")
    receipt = json.loads(summary.read_text())
    require(receipt["source_commit"] == proof["integration_confirmed"]
            and receipt["upstream_port_ancestor"] == proof["upstream"]
            and receipt["reused_test_inventory_from"] == proof["integration_baseline"]
            and receipt["tests"]["upstream_inventory_passed"] == 1087,
            "full integration source or inventory differs")
    software = original / "software.json"
    require(digest(software) == receipt["detail_receipts"]["software.json"],
            "full integration software receipt differs")
    rows = json.loads(software.read_text())
    scene = next(row for row in rows if "crates/" + row["source"] == SCENE_LIB)
    log = original / "scene.stdout"
    require(digest(log) == scene["log_sha256"], "full integration scene output differs")
    successes = re.findall(r"^test (.+) \.\.\. ok$", log.read_text(), re.MULTILINE)
    require(len(successes) == scene["passed"] and set(successes) == set(ports[SCENE_LIB]),
            "full integration scene cases differ")
    retained = dict(ports)
    require(all(ports[SCENE_LIB].count(name) == 1 for name in DISTRIBUTED_CASES),
            "distributed case missing or duplicated in integration inventory")
    retained[SCENE_LIB] = [name for name in ports[SCENE_LIB] if name not in DISTRIBUTED_CASES]
    require(sum(map(len, retained.values())) == 1085, "local port case inventory differs")
    return retained


def case_roster(root, profile):
    require(profile in {"headless", "renderer"}, "invalid local execution profile")
    source = root / CASE_FILE
    require(digest(source) == CASE_SHA256, "local and upstream case inventory differs")
    cases = json.loads(source.read_text())
    require(cases["version"] == 1 and sum(map(len, cases["ports"].values())) == 1087,
            "invalid upstream port case inventory")
    selection = cases["local"].copy()
    if profile == "renderer":
        require(selection.keys().isdisjoint(cases["ports"]), "duplicate registered suite")
        selection.update(current_wire_port_cases(root, retained_port_cases(root, cases["ports"])))
    return selection


def inputs(root):
    """Bind the ordinary programs, physical fixture data and checks to the candidate snapshot."""
    mandatory = [CASE_FILE, GPU_REFERENCE, *PORT_INPUTS, "scripts/local_release_scope.py", SERIAL,
                 *case_roster(root, "renderer")]
    directories = [root / "examples", root / "tests/support",
                   *sorted((root / "crates").glob("*/examples")),
                   *sorted((root / "crates").glob("*/tests"))]
    # The isolated staging export has no .git directory. Walk the shipped
    # sources directly and include helpers, shaders and authored model data.
    paths = [root / name for name in mandatory]
    for directory in directories:
        paths.extend(path for path in sorted(directory.rglob("*"))
                     if path.is_file() and "__pycache__" not in path.parts)
    for path in dict.fromkeys(paths):
        require(path.is_file() and path == path.resolve() and path.is_relative_to(root),
                f"missing or external physical qualification input {path}")
        yield path


def suite_label(source):
    return "registered-" + source.removeprefix("crates/").removesuffix(".rs").replace("/", "-")


def registered_cases(root, directory, env, artifacts, profile):
    raw = Path(env["LLVM_PROFILE_FILE"])
    owned = Path(env["CARGO_TARGET_DIR"]).resolve()
    rows = {}
    for source, names in case_roster(root, profile).items():
        matches = [a for a in artifacts if a["profile"]["test"] is True
                   and a["target"]["src_path"] == str(root / source)]
        require(len(matches) == 1, f"missing or ambiguous registered test harness {source}")
        exe = Path(matches[0]["executable"])
        require(exe == exe.resolve() and exe.is_file() and exe.is_relative_to(owned)
                and str(exe) in matches[0]["filenames"], f"unbound registered harness {source}")
        before = digest(exe)
        label = suite_label(source)
        # Native helpers resolve resources relative to their Cargo package directory.
        cwd = root / "crates" / Path(source).parts[1]
        case_env = dict(env, LLVM_PROFILE_FILE=str(raw.with_name(label + "-" + raw.name)))
        run = profile_process.run([str(exe), "--exact", "--test-threads=4", *names], cwd=cwd,
                                  env=case_env, directory=directory, label=label)
        run.check_returncode()
        require_cases(run.stdout, names)
        require(before == digest(exe), f"registered harness changed {source}")
        require(any(p.stat().st_size for p in raw.parent.glob(label + "-*.profraw")),
                f"registered physical cases emitted no counters: {source}")
        rows[source] = {"cases": names, "target_sha256": before,
                        "stdout_sha256": digest(directory / (label + ".stdout"))}
    (directory / "registered-local-cases.json").write_text(json.dumps(rows, indent=2) + "\n")
    if profile == "renderer":
        (directory / "port-case-accounting.json").write_text(json.dumps(port_accounting(root), indent=2) + "\n")


def port_accounting(root):
    proof = port_ownership(root)
    # Called after all current registered runs; receipt_files rechecks their exact proof.
    cases = json.loads((root / CASE_FILE).read_text())
    require(digest(root / CASE_FILE) == CASE_SHA256, "local and upstream case inventory differs")
    current = current_wire_port_cases(root, retained_port_cases(root, cases["ports"]))
    return {"full_integration_registered": 1087, "local_registered_passed": sum(map(len, current.values())),
            "historical_local_registered_passed": 1085,
            "wire_renames": [list(row[:3]) for row in WIRE_PORT_RENAMES],
            "cancelled_cpp_qualified_occurrences": [list(row[:2]) for row in WIRE_PORT_CANCELLATIONS],
            "cancelled_cpp_physical_bodies": 3, "cancelled_work_counted_as_passed": False,
            "distributed_only": list(DISTRIBUTED_CASES),
            "distributed_confirmed_on": proof["integration_confirmed"],
            "full_execution_receipt_sha256": INTEGRATION_RECEIPT_SHA256}


def receipt_files(root, directory, profile):
    """Recheck named runs and their input-bound stdout before retaining staged evidence."""
    files = ["local-pressure.json", "local-pressure.stdout", "local-pressure.stderr",
             "registered-local-cases.json", "production-selection.json", "production-coverage.json",
             "production-check.log", "local-scene-build.stdout", "local-scene-build.stderr",
             "local-scene-results.stdout", "local-scene-results.stderr",
             "local-scene-courses/verified-replays.json"]
    files.extend(f"local-pressure-{index}.{channel}" for index in range(len(PRESSURE))
                 for channel in ("stdout", "stderr"))
    if profile == "headless":
        files.append("local-scene-courses/verified-foot-contacts.json")
    selection = case_roster(root, profile)
    for source in selection:
        label = suite_label(source)
        files.extend([label + ".stdout", label + ".stderr"])
    if profile == "renderer":
        files.extend(["port-case-accounting.json", "gpu-software.json"])
        if (directory / "gpu-hardware.json").exists():
            files.append("gpu-hardware.json")
    # A failed staged run can stop before producing these files. Return the
    # complete expectation to the normal retention path, which preserves what
    # exists and refuses to mark a successful stage complete with anything missing.
    for name in files:
        path = directory / name
        if path.is_symlink() or not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError(f"unsafe staged local result {name}")
    if any(not (directory / name).is_file() for name in files):
        return files
    rows = json.loads((directory / "registered-local-cases.json").read_text())
    require(rows.keys() == selection.keys(), "staged local qualification suite inventory changed")
    pressure = json.loads((directory / "local-pressure.json").read_text())
    require(pressure["cases"] == list(PRESSURE) and pressure["source"] == SERIAL
            and pressure["source_sha256"] == digest(root / SERIAL),
            "staged pressure qualification differs")
    check_pressure_receipt(directory, pressure)
    for source, names in selection.items():
        row = rows[source]
        label = suite_label(source)
        stdout = directory / (label + ".stdout")
        require(row["cases"] == names and digest(stdout) == row["stdout_sha256"],
                f"staged registered local cases differ: {source}")
        require_cases(stdout.read_text(), names)
    if profile == "renderer":
        require(json.loads((directory / "port-case-accounting.json").read_text()) == port_accounting(root),
                "staged local and distributed case accounting differs")
        check_gpu_roster(root, json.loads((directory / "gpu-software.json").read_text()))
        hardware = directory / "gpu-hardware.json"
        if hardware.is_file():
            check_gpu_roster(root, json.loads(hardware.read_text()))
    return files
