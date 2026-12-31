# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import importlib.util
import json
import os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import threading
import tempfile
import tomllib
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("rapier_retention_qualifier", ROOT / "scripts/qualify-rapier-runtime.py")
QUALIFIER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(QUALIFIER)
SPEC = importlib.util.spec_from_file_location("rapier_retention_verify", ROOT / "scripts/verify.py")
VERIFY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(VERIFY)


class RuntimeCompilerCache(unittest.TestCase):
    def test_shared_lane_persists_and_busy_or_symlinked_lock_refuses(self):
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary) / ("a" * 64)
            base.mkdir(mode=0o700)
            with patch.dict(os.environ, {"GZ_VERIFY_BUILD_CACHE": str(base)}):
                with QUALIFIER.runtime_targets() as targets:
                    self.assertEqual(set(targets), {"rapier-runtime", "rapier-rgb"})
                    self.assertEqual(targets["rapier-runtime"], targets["rapier-rgb"])
                    artifact = targets["rapier-runtime"] / "compiler-product"
                    artifact.write_bytes(b"compiler bytes, never a test result")
                    with self.assertRaisesRegex(ValueError, "busy"):
                        with QUALIFIER.runtime_targets():
                            self.fail("overlapping qualifier acquired live lanes")
                with QUALIFIER.runtime_targets() as reused:
                    self.assertEqual(reused, targets)
                    self.assertEqual(artifact.read_bytes(), b"compiler bytes, never a test result")
                lock = targets["rapier-rgb"] / ".qualification-lock"
                lock.unlink()
                lock.symlink_to(artifact)
                with self.assertRaises(OSError):
                    with QUALIFIER.runtime_targets():
                        self.fail("symlinked lock admitted")
                self.assertEqual(artifact.read_bytes(), b"compiler bytes, never a test result")

    def test_wrapper_is_published_complete_to_concurrent_qualifiers(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "scripts").mkdir()
            content = b"#!/usr/bin/python3\n# complete instrumentation wrapper\n"
            (root / "scripts/rustc-coverage.py").write_bytes(content)
            cache = root / "wrappers"
            barrier = threading.Barrier(2)
            native_link = os.link
            def publish(source, destination):
                barrier.wait(timeout=5)
                native_link(source, destination)
            with patch.object(VERIFY, "ROOT", root), patch.object(VERIFY, "build_target", return_value=cache), \
                    patch.object(VERIFY.os, "link", side_effect=publish), ThreadPoolExecutor(2) as executor:
                futures = [executor.submit(VERIFY.coverage_wrapper) for _ in range(2)]
                outputs = [future.result(timeout=10) for future in futures]
            self.assertEqual(outputs[0], outputs[1])
            self.assertEqual(outputs[0].read_bytes(), content)
            self.assertEqual(outputs[0].stat().st_mode & 0o777, 0o755)
            self.assertEqual(list(cache.iterdir()), [outputs[0]])

    def test_retained_policy_cannot_claim_removal_or_change_profile_wrapper_or_lane(self):
        with tempfile.TemporaryDirectory() as temporary:
            source = ROOT
            target = Path(temporary) / ("b" * 64) / "coverage-headless"
            sha = QUALIFIER.digest(ROOT / "scripts/rustc-coverage.py")
            record = {"target_root": str(target), **QUALIFIER.target_policy(target, True)}
            self.assertEqual(QUALIFIER.validate_target_policy(record, source, "rapier-runtime", sha), target)
            for name, value in (("private_target_removed", True), ("build_target_policy", "unknown"),
                                ("build_cache_namespace", str(target.parent.parent)), ("test_profile", {}),
                                ("instrumentation_wrapper", {}), ("target_root", str(target / "../escape"))):
                with self.subTest(name=name), self.assertRaises(ValueError):
                    QUALIFIER.validate_target_policy(dict(record, **{name: value}), source, "rapier-runtime", sha)
            wrong_lane = dict(record, target_root=str(target.parent / "ordinary"))
            with self.assertRaises(ValueError):
                QUALIFIER.validate_target_policy(wrong_lane, source, "rapier-runtime", sha)
            with self.assertRaises(ValueError):
                QUALIFIER.validate_target_policy(record, source, "rapier-runtime", "f" * 64)

    def test_runtime_profile_enforces_safety_and_named_optimization(self):
        version = tomllib.loads((ROOT / "Cargo.toml").read_text())["workspace"]["package"]["version"]
        for package, optimization in (("gz-sim-cli", "1"), ("gz-physics-rapier", "2")):
            identity = f"path+file:///fixture#{package}@{version}"
            manifest = str(ROOT / "crates" / package / "Cargo.toml")
            metadata = {"packages": [{"id": identity, "name": package, "version": version, "manifest_path": manifest}]}
            event = {"reason": "compiler-artifact", "executable": "/fixture/program",
                     "manifest_path": manifest, "package_id": identity,
                     "target": {"kind": ["test"]},
                     "profile": {"opt_level": optimization, "debug_assertions": True, "overflow_checks": True}}
            QUALIFIER.check_runtime_profiles([event], metadata)
            for key, value in (("opt_level", "0"), ("debug_assertions", False), ("overflow_checks", False)):
                changed = dict(event, profile=dict(event["profile"], **{key: value}))
                with self.subTest(package=package, key=key), self.assertRaisesRegex(ValueError, "safety policy"):
                    QUALIFIER.check_runtime_profiles([changed], metadata)
            for key, value in (("package_id", None), ("package_id", "other"), ("manifest_path", "/wrong/Cargo.toml")):
                with self.subTest(package=package, key=key), self.assertRaises(ValueError):
                    QUALIFIER.check_runtime_profiles([dict(event, **{key: value})], metadata)
            if package == "gz-physics-rapier":
                other_version = {"packages": [dict(metadata["packages"][0], version="1.4.1")]}
                with self.assertRaisesRegex(ValueError, "safety policy"):
                    QUALIFIER.check_runtime_profiles([event], other_version)
        env = QUALIFIER.runtime_environment(Path("/target"), Path("/wrapper"), Path("/fresh-raw"))
        self.assertEqual(env["CARGO_PROFILE_TEST_OPT_LEVEL"], "1")
        self.assertEqual(env["CARGO_PROFILE_TEST_DEBUG_ASSERTIONS"], "true")
        self.assertEqual(env["CARGO_PROFILE_TEST_OVERFLOW_CHECKS"], "true")
        self.assertEqual(env["LLVM_PROFILE_FILE"], "/fresh-raw/%p-%m.profraw")
        self.assertEqual(env["RUSTC_WORKSPACE_WRAPPER"], "/wrapper")


class AuxiliaryRetention(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / "source"
        self.directory = self.root / "artifacts/coverage/rapier-runtime"
        self.directory.mkdir(parents=True)
        for name in ["Cargo.toml", "Cargo.lock", "rust-toolchain.toml", ".cargo/config.toml",
                     "scripts/rustc-coverage.py", "scripts/verify.py", "scripts/qualify-rapier-runtime.py",
                     "scripts/check-rapier-runtime.py", "crates/gz-sim-cli/tests/empty.sdf",
                     "crates/gz-sim-cli/src/live.rs",
                     "crates/gz-camera-output/tests/fixtures/m5-rgb.sdf",
                     "crates/gz-camera-output/tests/fixtures/m6-depth.sdf", *QUALIFIER.NOISY_EXAMPLES, *QUALIFIER.NOISY_ASSETS,
                     "crates/gz-sim-proto/schema-source.json", "crates/gz-sim-proto/schemas/manifest.json",
                     "third_party/prost-derive-0.14.4/Cargo.toml", "third_party/prost-derive-0.14.4/LICENSE",
                     "third_party/prost-derive-0.14.4/src/lib.rs",
                     "third_party/rapier3d-f64-0.36.1/Cargo.toml", "third_party/rapier3d-f64-0.36.1/LICENSE",
                     "third_party/rapier3d-f64-0.36.1/src/dynamics/solver/staged_island_solver/travel.rs",
                     *QUALIFIER.EXECUTABLE_SOURCES.values(), *QUALIFIER.RGB_CARGO_SOURCES.values()]:
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("fixture input\n")
            # Pin fixture permissions so 0600 tampering stays distinct under any umask.
            path.chmod(0o644)
        (self.root / "scripts/qualify-rapier-runtime.py").write_bytes(
            (ROOT / "scripts/qualify-rapier-runtime.py").read_bytes())
        (self.root / "scripts/check-rapier-runtime.py").write_bytes(
            (ROOT / "scripts/check-rapier-runtime.py").read_bytes())
        (self.root / QUALIFIER.SCENE).parent.mkdir(parents=True, exist_ok=True)
        (self.root / QUALIFIER.SCENE).write_text("// synthetic retained Scene source\n")
        for name in ["commands.json", "rustc-coverage.py", "closure.stdout", "closure.stderr", "merged.profdata",
                     "raw/case.profraw", *[test + "." + stream for test, _ in QUALIFIER.TARGETS.values()
                                         for stream in ["stdout", "stderr"]]]:
            self.write(name, b"fixture evidence\n")
        events, objects = [], []
        for name, path in QUALIFIER.EXECUTABLE_SOURCES.items():
            original = self.root / "target/rapier-runtime-fixture" / name
            artifact = {"reason": "compiler-artifact", "executable": str(original), "features": [],
                        "profile": {"test": name != "gz-sim-rs"},
                        "target": {"name": name, "src_path": str(self.root / path),
                                   "kind": ["bin" if name == "gz-sim-rs" else "test"]}}
            events.append(artifact)
            saved = "objects/" + name
            self.write(saved, ("synthetic object for metadata control: " + name).encode())
            if name == "gz-sim-rs":
                (self.directory / saved).chmod(0o755)
            objects.append({"original_path": str(original), "retained_path": saved,
                            "sha256": QUALIFIER.digest(self.directory / saved), "cargo_artifact": artifact})
        self.cpu_companions = [
            {"reason": "compiler-artifact", "features": [], "profile": {"test": False},
             "executable": str(self.root / "target/rapier-runtime-fixture" / name),
             "target": {"name": name, "kind": ["bin"], "src_path": str(self.root / source)}}
            for name, source in QUALIFIER.CPU_COMPANIONS.items()]
        events.extend(self.cpu_companions)
        self.write_json("cargo-events.json", events)
        self.write_json("objects.json", objects)
        report = {"data": [{"functions": [{"filenames": [str(self.root / QUALIFIER.SCENE)],
                                            "regions": [[1, 1, 1, 20, 2, 0, 0, 0]]}]}]}
        lcov = f"SF:{self.root / QUALIFIER.SCENE}\nDA:1,2\nend_of_record\n"
        self.write_json("coverage.json", report)
        self.write("coverage.lcov", lcov.encode())
        inputs = QUALIFIER.inputs(self.root)
        self.write_json("inputs.json", inputs)
        self.report = {"state": "passed", "private_target_removed": True,
                       "source_root": str(self.root), "target_root": str(self.root / "target/rapier-runtime-fixture"),
                       "sources_and_inputs": inputs, "objects_bound_after_execution": objects}
        # Synthetic metadata only: these records exercise the independent RGB
        # validator, not a compiler, executable, renderer, or coverage workload.
        for name in ["stderr", "merged.profdata", "raw/rgb.profraw", "closure.stderr"]:
            self.write("rgb-camera/" + name, b"synthetic RGB evidence\n")
        self.write_json("rgb-camera/inputs.json", inputs)
        self.write_json("rgb-camera/command.json", QUALIFIER.rgb_command())
        self.write("rgb-camera/stdout", ("\n".join("test " + name + " ... ok" for name in QUALIFIER.RGB_TESTS)
                   + f"\ntest result: ok. {len(QUALIFIER.RGB_TESTS)} passed; 0 failed; 0 ignored;\n").encode())
        rgb_sources = [str(self.root / name) for name in ["crates/gz-sim-cli/src/main.rs", "crates/gz-sim-cli/src/live.rs"]]
        self.write_json("rgb-camera/coverage.json", {"data": [{"files": [{"filename": name} for name in rgb_sources]}]})
        self.write("rgb-camera/coverage.lcov", "".join(f"SF:{name}\nend_of_record\n" for name in rgb_sources).encode())
        rgb_events, rgb_objects = [], []
        for name, path in QUALIFIER.RGB_CARGO_SOURCES.items():
            original = self.root / "target/rapier-rgb-fixture" / name
            event = {"reason": "compiler-artifact", "executable": str(original), "features": ["rgb-camera"],
                     "profile": {"test": name == "rgb_camera"},
                     "target": {"name": name, "src_path": str(self.root / path),
                                "kind": ["test" if name == "rgb_camera" else "bin"]}}
            rgb_events.append(event)
            if name not in QUALIFIER.RGB_SOURCES:
                continue
            saved = "rgb-camera/objects/" + name
            self.write(saved, ("synthetic RGB object: " + name).encode())
            rgb_objects.append({"original_path": str(original), "retained_path": saved,
                                "sha256": QUALIFIER.digest(self.directory / saved), "cargo_artifact": event})
        self.write_json("rgb-camera/cargo-events.json", rgb_events)
        self.write_json("rgb-camera/objects.json", rgb_objects)
        packages = ["gz-sim-cli", "gz-sim-server", "gz-sim-scene", "gz-physics-rapier", "gz-physics-tpe",
                    "gz-camera-output", "gz-render-client", "gz-render-protocol", "gz-render-scene", "gz-render-frame"]
        self.write_json("rgb-camera/closure.stdout", {"binary": str(self.root / "target/rapier-rgb-fixture/gz-sim-rs"),
                        "packages": packages, "libraries": "libc.so.6 => /lib/libc.so.6 (0x1)\n",
                        "cargo_command": ["cargo", "tree", "--locked", "--offline", "-p", "gz-sim-cli", "--no-default-features",
                                          "--edges", "normal,build", "--prefix", "none", "--format", "{p}", "--features", "rgb-camera"]})
        self.report["rgb_camera"] = {"state": "passed", "features": ["rgb-camera"],
                                     "target_root": str(self.root / "target/rapier-rgb-fixture"),
                                     "private_target_removed": True, "objects_bound_after_execution": rgb_objects}
        # Synthetic receipts exercise validation only, never claim actual CLI runs.
        cli = next(item for item in objects if item["cargo_artifact"]["target"]["name"] == "gz-sim-rs")
        noisy = {"schema_version": 1, "source_directory": str(self.directory),
                 "binary": {"retained_path": cli["retained_path"], "sha256": cli["sha256"], "mode": 0o755}, "runs": []}
        for source in QUALIFIER.NOISY_EXAMPLES:
            saved = "examples/" + Path(source).name
            self.write(saved, (self.root / source).read_bytes())
            (self.directory / saved).chmod((self.root / source).stat().st_mode & 0o777)
            noisy["runs"].append({"source": source, "retained_fixture": saved,
                                  "fixture_sha256": QUALIFIER.digest(self.root / source),
                                  "fixture_mode": (self.root / source).stat().st_mode & 0o777,
                                  "argv": QUALIFIER.noisy_command(self.directory / cli["retained_path"], self.directory / saved),
                                  "actual_exit_code": 0, "stdout": (QUALIFIER.NOISY_OUTPUT + "".join(
                                      name + " " + " ".join(map(str, xyz if xyz is not None else (0, 0, 0))) + "\n"
                                      for name, xyz in sorted(QUALIFIER.NOISY_LINKS[source].items()))), "stderr": ""})
        for source in QUALIFIER.NOISY_ASSETS:
            self.write(source, (self.root / source).read_bytes())
            (self.directory / source).chmod(0o644)
        noisy["assets"] = QUALIFIER.noisy_asset_bindings(self.root, self.directory)
        self.report["noisy_examples"] = noisy
        self.write_json("noisy-examples.json", noisy)
        self.finish_manifest()

    def write(self, name, data):
        path = self.directory / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)

    def write_json(self, name, value):
        self.write(name, (json.dumps(value) + "\n").encode())

    def finish_manifest(self):
        self.report["artifacts_sha256"] = {str(p.relative_to(self.directory)): QUALIFIER.digest(p)
                                           for p in self.directory.rglob("*")
                                           if p.is_file() and p.name != "result.json"}
        self.write_json("result.json", self.report)

    def test_retains_objects_reports_and_raw_after_only_private_target_is_gone(self):
        output = Path(self.temporary.name) / "retained"
        output.mkdir()
        hashes, missing = {}, []
        VERIFY.retain_rapier_evidence(self.root, output, hashes, missing)
        self.assertEqual(missing, [])
        self.assertFalse((self.directory / "target").exists())
        self.assertTrue("rapier-runtime/result.json" in hashes)
        for name, digest in hashes.items():
            self.assertEqual(QUALIFIER.digest(output / name), digest)
        self.assertEqual(len(list((output / "rapier-runtime/objects").iterdir())), 3)
        self.assertEqual(len(list((output / "rapier-runtime/rgb-camera/objects").iterdir())), 2)

    def test_original_features_off_proof_does_not_replace_the_rgb_proof(self):
        del self.report["rgb_camera"]
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "incomplete native-free RGB"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rgb_raw_and_object_bytes_are_required_independently(self):
        for name in ["rgb-camera/raw/rgb.profraw", "rgb-camera/objects/rgb_camera"]:
            path = self.directory / name
            original = path.read_bytes()
            path.unlink()
            self.finish_manifest()
            with self.assertRaises(ValueError):
                QUALIFIER.validate_evidence(self.root, self.directory)
            path.write_bytes(original)
        self.finish_manifest()
        self.write("rgb-camera/objects/gz-sim-rs", b"tampered RGB binary")
        with self.assertRaisesRegex(ValueError, "tampered native-off artifact"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_camera_receipts_cannot_omit_fail_or_skip_listener_only_case(self):
        case = "listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker"
        old = "\n".join("test " + name + " ... ok" for name in QUALIFIER.RGB_TESTS[:14]) + "\n"
        complement = "\n".join("test " + name + " ... ok"
                               for name in QUALIFIER.RGB_TESTS if name != case) + "\n"
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        self.write("rgb-camera/stdout", (complement + "test " + case + " ... ok\n" + summary).encode())
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)
        current_bad = [
            complement + "test result: ok. 16 passed; 0 failed; 0 ignored;\n",
            complement + summary,
            complement + "test " + case + " ... FAILED\n"
            + "test result: FAILED. 16 passed; 1 failed; 0 ignored;\n",
            complement + "test " + case + " ... ignored\n"
            + "test result: ok. 16 passed; 0 failed; 1 ignored;\n",
            complement + "test unexpected_case ... ok\n" + summary,
            complement + "test " + QUALIFIER.RGB_TESTS[0] + " ... ok\n" + summary,
        ]
        for stdout in [
            old + "test result: ok. 14 passed; 0 failed; 0 ignored;\n",
            old + "test result: ok. 15 passed; 0 failed; 0 ignored;\n",
            old + "test " + case + " ... FAILED\n"
            + "test result: FAILED. 14 passed; 1 failed; 0 ignored;\n",
            old + "test " + case + " ... ignored\n"
            + "test result: ok. 14 passed; 0 failed; 1 ignored;\n",
        ] + current_bad:
            with self.subTest(stdout=stdout):
                self.write("rgb-camera/stdout", stdout.encode())
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "missing/failed/skipped native-free RGB"):
                    QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_camera_receipts_require_the_r14_case_and_every_original_case(self):
        case = "synchronized_rgbd_cli_runs_both_modes_lazily_and_rejects_invalid_families_before_io"
        self.assertEqual(QUALIFIER.RGB_TESTS[24:25], [case])
        rows = ["test " + name + " ... ok\n" for name in QUALIFIER.RGB_TESTS]
        old = "".join(rows[:24] + rows[25:])
        selected = rows[24]
        summary = "test result: ok. 28 passed; 0 failed; 0 ignored;\n"
        self.write("rgb-camera/stdout", (old + selected + summary).encode())
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)
        for stdout in [
            old + "test result: ok. 27 passed; 0 failed; 0 ignored;\n",
            old + summary,
            old + selected.replace(" ... ok", " ... FAILED") + summary,
            old + selected.replace(" ... ok", " ... ignored") + summary,
            old + selected + selected + summary,
            old + "test unexpected_case ... ok\n" + summary,
            "".join(rows[1:]) + selected + summary,
        ]:
            with self.subTest(stdout=stdout):
                self.write("rgb-camera/stdout", stdout.encode())
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "missing/failed/skipped native-free RGB"):
                    QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_rgb_feature_or_gpu_closure_claim_is_not_accepted(self):
        path = self.directory / "rgb-camera/cargo-events.json"
        baseline = path.read_bytes()
        for features in [[], ["native-backends", "rgb-camera"]]:
            events = json.loads(baseline)
            events[0]["features"] = features
            path.write_text(json.dumps(events))
            self.finish_manifest()
            with self.assertRaises(ValueError):
                QUALIFIER.validate_evidence(self.root, self.directory)
        path.write_bytes(baseline)
        closure = json.loads((self.directory / "rgb-camera/closure.stdout").read_text())
        closure["packages"].append("wgpu-core")
        self.write_json("rgb-camera/closure.stdout", closure)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "RGB closure"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_rgb_command_and_report_attribution_cannot_change(self):
        command = QUALIFIER.rgb_command()
        command.remove("--no-default-features")
        self.write_json("rgb-camera/command.json", command)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "RGB command differs"):
            QUALIFIER.validate_evidence(self.root, self.directory)
        self.write_json("rgb-camera/command.json", QUALIFIER.rgb_command())
        self.write_json("rgb-camera/coverage.json", {"data": [{"files": [{"filename": "/different/source.rs"}]}]})
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "reports lack their actual CLI source"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_missing_raw_or_result_prevents_complete_retention(self):
        (self.directory / "raw/case.profraw").unlink()
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)
        output = Path(self.temporary.name) / "retained"
        output.mkdir()
        missing = []
        VERIFY.retain_rapier_evidence(self.root, output, {}, missing)
        self.assertTrue(missing)
        (self.directory / "result.json").unlink()
        with self.assertRaises(FileNotFoundError):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_passed_staged_checks_cannot_accept_missing_auxiliary_proof(self):
        (self.directory / "raw/case.profraw").unlink()
        with patch.object(VERIFY, "ROOT", Path(self.temporary.name) / "outer"):
            with self.assertRaises(ValueError):
                VERIFY.retain_staged_evidence("a" * 40, self.root, "passed")
            result = next((VERIFY.ROOT / "artifacts/staged").glob("*/stage-result.json"))
            report = json.loads(result.read_text())
            self.assertEqual(report["evidence_state"], "partial")
            self.assertTrue(any("rapier-runtime" in name for name in report["missing_artifacts"]))

    def test_tampered_retained_object_is_not_a_valid_proof(self):
        self.write("objects/gz-sim-rs", b"different bytes")
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_report_cannot_omit_the_scene_runtime_test_object(self):
        objects = [item for item in self.report["objects_bound_after_execution"]
                   if item["cargo_artifact"]["target"]["name"] != "no_native_backends"]
        self.report["objects_bound_after_execution"] = objects
        self.write_json("objects.json", objects)
        self.write_json("cargo-events.json", [*self.cpu_companions, *(item["cargo_artifact"] for item in objects)])
        (self.directory / "objects/no_native_backends").unlink()
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "missing retained CLI or targeted test object"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_source_or_build_input_change_invalidates_evidence(self):
        for name in ["Cargo.lock", QUALIFIER.SCENE, "third_party/prost-derive-0.14.4/Cargo.toml",
                     "third_party/prost-derive-0.14.4/LICENSE", "third_party/prost-derive-0.14.4/src/lib.rs",
                     "third_party/rapier3d-f64-0.36.1/Cargo.toml", "third_party/rapier3d-f64-0.36.1/LICENSE",
                     "third_party/rapier3d-f64-0.36.1/src/dynamics/solver/staged_island_solver/travel.rs",
                     *QUALIFIER.NOISY_EXAMPLES, *QUALIFIER.NOISY_ASSETS]:
            path = self.root / name
            old = path.read_bytes()
            path.write_bytes(old + b"changed\n")
            with self.assertRaises(ValueError):
                QUALIFIER.validate_evidence(self.root, self.directory)
            path.write_bytes(old)

    def test_retainer_uses_the_exported_validator_source(self):
        marker = self.root / "scripts/qualify-rapier-runtime.py"
        marker.write_text(marker.read_text() +
                          '\ndef validate_evidence(root, directory, report=None):\n'
                          '    raise ValueError("candidate-validator-witness")\n')
        output = Path(self.temporary.name) / "retained"
        output.mkdir()
        missing = []
        VERIFY.retain_rapier_evidence(self.root, output, {}, missing)
        self.assertTrue(any("candidate-validator-witness" in item for item in missing))

    def test_rehashed_original_object_paths_cannot_escape_or_use_noncanonical_spelling(self):
        baseline = (self.directory / "objects.json").read_text()
        target = self.report["target_root"]
        for original in [target + "/../outside", "target/rapier-runtime-fixture/gz-sim-rs",
                         target + "/./gz-sim-rs"]:
            objects = json.loads(baseline)
            objects[0]["original_path"] = original
            objects[0]["cargo_artifact"]["executable"] = str(Path(original))
            self.report["objects_bound_after_execution"] = objects
            self.write_json("objects.json", objects)
            self.write_json("cargo-events.json", [*self.cpu_companions, *(item["cargo_artifact"] for item in objects)])
            self.finish_manifest()
            with self.assertRaises(ValueError):
                QUALIFIER.validate_evidence(self.root, self.directory)

    def test_symlink_artifact_or_parent_is_rejected_before_copying(self):
        outside = Path(self.temporary.name) / "outside"
        outside.write_bytes(b"not owned evidence")
        path = self.directory / "objects/gz-sim-rs"
        path.unlink()
        path.symlink_to(outside)
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)
        self.assertEqual(outside.read_bytes(), b"not owned evidence")
        path.unlink()
        moved = Path(self.temporary.name) / "moved-objects"
        (self.directory / "objects").rename(moved)
        (self.directory / "objects").symlink_to(moved, target_is_directory=True)
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_manifest_escape_and_reintroduced_target_cache_are_rejected(self):
        self.report["artifacts_sha256"]["../escape"] = "0" * 64
        self.write_json("result.json", self.report)
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)
        self.finish_manifest()
        (self.directory / "target").mkdir()
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_but_wrong_cargo_source_or_enabled_feature_is_refused(self):
        events = json.loads((self.directory / "cargo-events.json").read_text())
        events.append({"reason": "compiler-artifact", "features": ["native-backends"],
                       "target": {"name": "gz_sim_scene"}})
        self.write_json("cargo-events.json", events)
        self.finish_manifest()
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)
        events.pop()
        objects = json.loads((self.directory / "objects.json").read_text())
        objects[0]["cargo_artifact"]["target"]["src_path"] = str(self.root / "crates/wrong/src/main.rs")
        events[0] = objects[0]["cargo_artifact"]
        self.report["objects_bound_after_execution"] = objects
        self.write_json("objects.json", objects)
        self.write_json("cargo-events.json", events)
        self.finish_manifest()
        with self.assertRaises(ValueError):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_each_noisy_example_requires_its_real_command_output_and_zero_exit(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for field, wrong in [("actual_exit_code", 1), ("stdout", "simulation_ns=1000000 iterations=1\n"),
                             ("stderr", "load failed\n"), ("stdout", QUALIFIER.NOISY_OUTPUT),
                             ("stdout", QUALIFIER.NOISY_OUTPUT + "default::rig::body 0 0 4\n"),
                             ("stdout", QUALIFIER.NOISY_OUTPUT + "default::rig::body 0 0 3\ndefault::extra::body 0 0 0\n"),
                             ("argv", ["/different/binary"]),
                             ("source", QUALIFIER.NOISY_EXAMPLES[-1])]:
            with self.subTest(field=field):
                record = json.loads(baseline)
                record["runs"][0][field] = wrong
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        record = json.loads(baseline)
        record["runs"].pop()
        self.report["noisy_examples"] = record
        self.write_json("noisy-examples.json", record)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "noisy-example executions"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_noisy_fixture_bytes_modes_and_binary_claim_cannot_be_substituted(self):
        copied = self.directory / "examples" / Path(QUALIFIER.NOISY_EXAMPLES[0]).name
        original = copied.read_bytes()
        copied.write_bytes(b"different but rehashed SDF")
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "noisy-example fixture identity"):
            QUALIFIER.validate_evidence(self.root, self.directory)
        copied.write_bytes(original)
        copied.chmod(0o600)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "noisy-example fixture identity"):
            QUALIFIER.validate_evidence(self.root, self.directory)
        copied.chmod((self.root / QUALIFIER.NOISY_EXAMPLES[0]).stat().st_mode & 0o777)
        self.report["noisy_examples"]["binary"]["sha256"] = "0" * 64
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "noisy-example copied CLI identity"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_missing_noisy_receipt_or_copied_fixture_cannot_be_retained(self):
        for name in ["noisy-examples.json", "examples/" + Path(QUALIFIER.NOISY_EXAMPLES[0]).name]:
            path = self.directory / name
            original = path.read_bytes()
            path.unlink()
            self.finish_manifest()
            with self.assertRaises(ValueError):
                QUALIFIER.validate_evidence(self.root, self.directory)
            path.write_bytes(original)

    def test_new_preview_examples_cannot_reuse_another_run_or_omit_evidence(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for index in range(4, 7):
            for field, wrong in [("actual_exit_code", 1), ("stderr", "failed\n"),
                                 ("stdout", QUALIFIER.NOISY_OUTPUT),
                                 ("argv", self.report["noisy_examples"]["runs"][0]["argv"]),
                                 ("source", QUALIFIER.NOISY_EXAMPLES[0]),
                                 ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600)]:
                with self.subTest(source=QUALIFIER.NOISY_EXAMPLES[index], field=field):
                    record = json.loads(baseline)
                    record["runs"][index][field] = wrong
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
            record = json.loads(baseline)
            record["runs"].pop(index)
            self.report["noisy_examples"] = record
            self.write_json("noisy-examples.json", record)
            self.finish_manifest()
            with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_pose_output_tolerance_cannot_admit_a_rehashed_wrong_retained_pose(self):
        record = self.report["noisy_examples"]
        run = next(row for row in record["runs"] if row["source"] == "examples/m27_pose_publisher.sdf")
        run["stdout"] = run["stdout"].replace("default::rig::base 1 2 3", "default::rig::base 1.000000000002 2 3")
        self.write_json("noisy-examples.json", record)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "noisy-example execution"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m32_scenes_require_their_own_copied_fixture_invocation_and_zero_exit(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for source in ["examples/m30_logical_camera.sdf", "examples/m31_pose_static_publisher.sdf"]:
            index = QUALIFIER.NOISY_EXAMPLES.index(source)
            for field, wrong in [("actual_exit_code", 1), ("stderr", "failed\n"),
                                 ("argv", self.report["noisy_examples"]["runs"][0]["argv"]),
                                 ("source", QUALIFIER.NOISY_EXAMPLES[0]),
                                 ("retained_fixture", "examples/m27_pose_publisher.sdf"),
                                 ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600)]:
                with self.subTest(source=source, field=field):
                    record = json.loads(baseline)
                    record["runs"][index][field] = wrong
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
            record = json.loads(baseline)
            record["runs"].pop(index)
            self.report["noisy_examples"] = record
            self.write_json("noisy-examples.json", record)
            self.finish_manifest()
            with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                QUALIFIER.validate_evidence(self.root, self.directory)
            self.report["noisy_examples"] = json.loads(baseline)
            self.write_json("noisy-examples.json", self.report["noisy_examples"])
            copied = self.directory / "examples" / Path(source).name
            original = copied.read_bytes()
            for changed in [None, b"different but rehashed copied fixture"]:
                with self.subTest(source=source, copied=changed):
                    if changed is None:
                        copied.unlink()
                    else:
                        copied.write_bytes(changed)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example fixture identity"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
                    copied.write_bytes(original)
            self.finish_manifest()

    def test_m32_rehashed_outputs_reject_incomplete_reordered_nonfinite_and_displaced_poses(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for source in ["examples/m30_logical_camera.sdf", "examples/m31_pose_static_publisher.sdf"]:
            index = QUALIFIER.NOISY_EXAMPLES.index(source)
            record = json.loads(baseline)
            lines = record["runs"][index]["stdout"].splitlines()
            headline, poses = lines[0] + "\n", lines[1:]
            corrupt = [headline, headline + "\n".join(poses[:-1]) + "\n",
                       headline + "\n".join(reversed(poses)) + "\n",
                       record["runs"][index]["stdout"] + "default::extra::body 0 0 0\n",
                       record["runs"][index]["stdout"].replace("iterations=2", "iterations=1")]
            for value in ["nan", "inf", "-inf", "bad",
                          str(float(poses[0].split()[1]) + 2e-12)]:
                fields = poses[0].split()
                fields[1] = value
                corrupt.append(headline + " ".join(fields) + "\n" + "\n".join(poses[1:]) + "\n")
            for wrong in corrupt:
                with self.subTest(source=source, stdout=wrong):
                    record = json.loads(baseline)
                    record["runs"][index]["stdout"] = wrong
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example execution"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_m37_asset_is_source_bound_and_retained_with_the_original_relative_path(self):
        source = "examples/meshes/m16-asymmetric.obj"
        # Local Source permissions are not the retained payload's normalized mode.
        (self.root / source).chmod(0o664)
        self.assertEqual(self.report["noisy_examples"]["assets"], [{
            "source": source, "retained_path": source, "sha256": QUALIFIER.digest(self.root / source),
            "bytes": (self.root / source).stat().st_size, "mode": 0o644}])
        self.assertIn(source, self.report["sources_and_inputs"])
        self.assertIn(source, self.report["artifacts_sha256"])
        QUALIFIER.validate_evidence(self.root, self.directory)
        self.assertEqual((self.root / source).stat().st_mode & 0o777, 0o664)
        self.assertEqual((self.directory / source).stat().st_mode & 0o777, 0o644)
        (self.root / source).chmod(0o744)
        with self.assertRaisesRegex(ValueError, "unsafe relative noisy-example asset"):
            QUALIFIER.validate_evidence(self.root, self.directory)

    def test_rehashed_relative_asset_loss_substitution_or_mode_cannot_be_accepted(self):
        source = "examples/meshes/m16-asymmetric.obj"
        asset = self.directory / source
        original = asset.read_bytes()
        baseline = json.dumps(self.report["noisy_examples"])
        for fault in ["missing", "bytes", "mode", "symlink", "record-path", "record-source", "record-size", "record-sha", "extra-asset"]:
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "missing":
                    asset.unlink()
                elif fault == "bytes":
                    asset.write_bytes(b"rehashed replacement OBJ")
                    record["assets"][0]["sha256"] = QUALIFIER.digest(asset)
                    record["assets"][0]["bytes"] = asset.stat().st_size
                elif fault == "mode":
                    asset.chmod(0o600)
                    record["assets"][0]["mode"] = 0o600
                elif fault == "symlink":
                    asset.unlink()
                    asset.symlink_to(self.root / source)
                elif fault == "record-path":
                    record["assets"][0]["retained_path"] = "elsewhere.obj"
                elif fault == "record-source":
                    record["assets"][0]["source"] = "examples/other.obj"
                elif fault == "record-size":
                    record["assets"][0]["bytes"] += 1
                elif fault == "record-sha":
                    record["assets"][0]["sha256"] = "0" * 64
                else:
                    record["assets"].append(record["assets"][0].copy())
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaises(ValueError):
                    QUALIFIER.validate_evidence(self.root, self.directory)
                if asset.is_symlink() or asset.exists():
                    asset.unlink()
                asset.write_bytes(original)
                asset.chmod(0o644)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_relative_mesh_parent_cannot_alias_another_owned_directory(self):
        parent = self.directory / "examples/meshes"
        real = self.directory / "relocated-meshes"
        parent.rename(real)
        parent.symlink_to(real, target_is_directory=True)
        self.finish_manifest()
        with self.assertRaisesRegex(ValueError, "unsafe native-off evidence path"):
            QUALIFIER.validate_evidence(self.root, self.directory)
        parent.unlink()
        real.rename(parent)
        self.finish_manifest()

    def test_all_four_m37_runs_keep_their_own_invocation_fixture_and_complete_output(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for source in ["examples/m33_robot_sensors.sdf", "examples/m34_odometry_publisher.sdf",
                       "examples/m35_apply_link_wrench.sdf", "examples/m36_wrench_odometry.sdf"]:
            index = QUALIFIER.NOISY_EXAMPLES.index(source)
            valid = json.loads(baseline)["runs"][index]["stdout"]
            rows = valid.splitlines()
            wrong_outputs = [QUALIFIER.NOISY_OUTPUT, valid.rstrip("\n"), valid + "default::extra::body 0 0 0\n",
                             valid.replace("iterations=2", "iterations=1")]
            if len(rows) > 2:
                wrong_outputs.append(rows[0] + "\n" + "\n".join(reversed(rows[1:])) + "\n")
            for coordinate in range(1, 4):
                fields = rows[1].split()
                fields[coordinate] = "nan"
                wrong_outputs.append(rows[0] + "\n" + " ".join(fields) + "\n" + "\n".join(rows[2:]) + ("\n" if rows[2:] else ""))
            for field, wrong in [("actual_exit_code", 1), ("stderr", "load failed\n"),
                                 ("argv", json.loads(baseline)["runs"][0]["argv"]),
                                 ("source", QUALIFIER.NOISY_EXAMPLES[0]),
                                 ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600),
                                 *[("stdout", value) for value in wrong_outputs]]:
                with self.subTest(source=source, field=field, value=wrong):
                    record = json.loads(baseline)
                    record["runs"][index][field] = wrong
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
        for fault in ["missing", "duplicate", "reordered"]:
            record = json.loads(baseline)
            if fault == "missing":
                record["runs"].pop(9)
            elif fault == "duplicate":
                record["runs"][9] = record["runs"][10].copy()
            else:
                record["runs"][9], record["runs"][10] = record["runs"][10], record["runs"][9]
            self.report["noisy_examples"] = record
            self.write_json("noisy-examples.json", record)
            self.finish_manifest()
            with self.subTest(fault=fault), self.assertRaisesRegex(ValueError, "noisy-example"):
                QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_m40_new_runs_cannot_reuse_an_old_invocation_or_rehash_false_output(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for source in ("examples/m38_odometry_3d.sdf", "examples/m39_odometry_translation_offsets.sdf"):
            index = QUALIFIER.NOISY_EXAMPLES.index(source)
            valid = json.loads(baseline)["runs"][index]["stdout"]
            for field, altered in (("actual_exit_code", 1), ("stderr", "new example failed\n"),
                                   ("argv", json.loads(baseline)["runs"][12]["argv"]),
                                   ("source", QUALIFIER.NOISY_EXAMPLES[12]),
                                   ("stdout", valid.replace(" 2 -1 3", " 2.4 -1.3 3.2")),
                                   ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600)):
                with self.subTest(source=source, field=field):
                    record = json.loads(baseline)
                    record["runs"][index][field] = altered
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
            record = json.loads(baseline)
            record["runs"].pop(index)
            self.report["noisy_examples"] = record
            self.write_json("noisy-examples.json", record)
            self.finish_manifest()
            with self.assertRaisesRegex(ValueError, "noisy-example"):
                QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_wind_and_force_runs_cannot_reuse_old_invocations_or_forge_success(self):
        baseline = json.dumps(self.report["noisy_examples"])
        for source in ("examples/m41_air_speed_wind.sdf", "examples/m42_joint_force_feedback.sdf",
                       "examples/m43_imu_reference_frames.sdf", "examples/m45_imu_custom_world.sdf",
                       "examples/m46_odometry_rotation_offsets.sdf",
                       "examples/m47_odometry_noise.sdf",
                       "examples/m48_imu_world_heading.sdf",
                       "examples/m49_multiple_altimeters.sdf",
                       "examples/m50_multiple_air_pressures.sdf",
                       "examples/m51_multiple_air_speeds.sdf",
                       "examples/m52_multiple_magnetometers.sdf",
                       "examples/m53_multiple_logical_cameras.sdf",
                       "examples/m54_multiple_lidars.sdf",
                       "examples/m55_multiple_pose_publishers.sdf",
                       "examples/m56_multiple_odometry_publishers.sdf",
                       "examples/m57_multiple_joint_state_publishers.sdf",
                       "examples/m58_multiple_joint_controllers.sdf",
                       "examples/m59_multiple_diff_drives.sdf", "examples/m61_eight_diff_drives.sdf",
                       "examples/m62_eight_joint_controllers.sdf", "examples/m63_two_rgb_cameras.sdf"):
            index = QUALIFIER.NOISY_EXAMPLES.index(source)
            valid = json.loads(baseline)["runs"][index]["stdout"]
            for field, altered in (
                ("actual_exit_code", 1),
                ("stderr", "new example failed\n"),
                ("argv", json.loads(baseline)["runs"][12]["argv"]),
                ("source", QUALIFIER.NOISY_EXAMPLES[12]),
                ("stdout", valid.replace("default::arm0::base", "default::wrong::base")
                 if source == "examples/m57_multiple_joint_state_publishers.sdf" else
                 valid.replace("default::arm_left::base", "default::wrong::base")
                 if source == "examples/m58_multiple_joint_controllers.sdf" else
                 valid.replace("default::robot_left::base_link", "default::wrong::base_link")
                 if source == "examples/m59_multiple_diff_drives.sdf" else
                 valid.replace("default::robot_7::right_wheel", "default::wrong::right_wheel")
                 if source == "examples/m61_eight_diff_drives.sdf" else
                 valid.replace("default::arm_7::tip", "default::wrong::tip")
                 if source == "examples/m62_eight_joint_controllers.sdf" else
                 valid.replace("default::target_b::body", "default::wrong::body")
                 if source == "examples/m63_two_rgb_cameras.sdf" else
                 valid.replace(" 0 0 ", " 0.1 0 ").replace(" 2 -1 3", " 2.1 -1 3")
                 .replace("default::left_scanner::body 0 2 0", "default::left_scanner::body 0.1 2 0")
                 .replace("default::peer::base 1 8 3", "default::peer::base 1.1 8 3")),
                ("fixture_sha256", "0" * 64),
                ("fixture_mode", 0o600),
            ):
                with self.subTest(source=source, field=field):
                    record = json.loads(baseline)
                    record["runs"][index][field] = altered
                    self.report["noisy_examples"] = record
                    self.write_json("noisy-examples.json", record)
                    self.finish_manifest()
                    with self.assertRaisesRegex(ValueError, "noisy-example"):
                        QUALIFIER.validate_evidence(self.root, self.directory)
            record = json.loads(baseline)
            record["runs"].pop(index)
            self.report["noisy_examples"] = record
            self.write_json("noisy-examples.json", record)
            self.finish_manifest()
            with self.assertRaisesRegex(ValueError, "noisy-example"):
                QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()

    def test_m62_rehashed_retained_output_keeps_all_sixteen_owner_links_and_static_ground(self):
        baseline = json.dumps(self.report["noisy_examples"])
        source = "examples/m62_eight_joint_controllers.sdf"
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        valid = json.loads(baseline)["runs"][index]["stdout"]
        lines = valid.splitlines()
        headline, rows = lines[0] + "\n", lines[1:]
        changed = [headline + "\n".join(rows[:-1]) + "\n",
                   headline + "\n".join(row for row in rows if not row.startswith("default::arm_7::tip ")) + "\n",
                   headline + "\n".join(reversed(rows)) + "\n",
                   valid.replace("default::arm_7::tip", "default::arm_6::tip"),
                   valid.replace("default::arm_7::tip", "default::extra::tip"),
                   valid.replace("ground::body 0 0 -0.1", "ground::body 0 0 -0.100000000001"),
                   valid.replace("iterations=2", "iterations=1"),
                   valid + "default::unlisted::body 0 0 0\n"]
        late = next(i for i, row in enumerate(rows) if row.startswith("default::arm_7::tip "))
        for coordinate in range(1, 4):
            for value in ["nan", "inf", "-inf", "1e999", "bad"]:
                altered = rows.copy()
                fields = altered[late].split()
                fields[coordinate] = value
                altered[late] = " ".join(fields)
                changed.append(headline + "\n".join(altered) + "\n")
        for wrong in changed:
            with self.subTest(stdout=wrong):
                record = json.loads(baseline)
                record["runs"][index]["stdout"] = wrong
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example execution"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()


    def test_m64_rehashed_success_requires_its_own_complete_copied_execution(self):
        source = "examples/m64_rgb_cylinder.sdf"
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        valid = json.loads(baseline)["runs"][index]
        for field, altered in (
            ("actual_exit_code", 1),
            ("stderr", "cylinder fixture failed\n"),
            ("argv", json.loads(baseline)["runs"][0]["argv"]),
            ("source", QUALIFIER.NOISY_EXAMPLES[0]),
            ("retained_fixture", "examples/m59_multiple_diff_drives.sdf"),
            ("stdout", QUALIFIER.NOISY_OUTPUT),
            ("stdout", valid["stdout"].replace("cylinder::body 4 0 0", "cylinder::body 4.000000000002 0 0")),
            ("fixture_sha256", "0" * 64),
            ("fixture_mode", 0o600),
        ):
            with self.subTest(field=field, altered=altered):
                record = json.loads(baseline)
                record["runs"][index][field] = altered
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        for fault in ("missing", "duplicate"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "missing":
                    record["runs"].pop(index)
                else:
                    record["runs"].append(record["runs"][index].copy())
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m64_retained_copy_identity_survives_relocation_but_not_rehashing(self):
        source = "examples/m64_rgb_cylinder.sdf"
        output = Path(self.temporary.name) / "m64-retained"
        output.mkdir()
        hashes, missing = {}, []
        VERIFY.retain_rapier_evidence(self.root, output, hashes, missing)
        self.assertEqual(missing, [])
        saved = "examples/m64_rgb_cylinder.sdf"
        relocated = output / "rapier-runtime" / saved
        self.assertEqual(relocated.read_bytes(), (self.root / source).read_bytes())
        self.assertEqual(hashes["rapier-runtime/" + saved], QUALIFIER.digest(relocated))
        self.assertEqual(relocated.stat().st_mode & 0o777, (self.root / source).stat().st_mode & 0o777)
        copied = self.directory / saved
        original = copied.read_bytes()
        original_mode = copied.stat().st_mode & 0o777
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        for fault in ("rehashed-bytes", "rehashed-mode", "symlink", "missing"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "rehashed-bytes":
                    copied.write_bytes(b"different cylinder scene, not the declared source\n")
                    record["runs"][index]["fixture_sha256"] = QUALIFIER.digest(copied)
                elif fault == "rehashed-mode":
                    copied.chmod(0o600)
                    record["runs"][index]["fixture_mode"] = 0o600
                else:
                    copied.unlink()
                    if fault == "symlink":
                        copied.symlink_to(self.root / source)
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                expected_error = ("unsafe native-off evidence path" if fault == "symlink"
                                  else "noisy-example fixture identity")
                with self.assertRaisesRegex(ValueError, expected_error):
                    QUALIFIER.validate_evidence(self.root, self.directory)
                if copied.is_symlink():
                    copied.unlink()
                copied.write_bytes(original)
                copied.chmod(original_mode)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)


    def test_m66_retained_sphere_execution_rejects_forged_success_and_identity(self):
        source = "examples/m66_rgb_sphere.sdf"
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        valid = json.loads(baseline)["runs"][index]
        for field, altered in (
            ("actual_exit_code", 1), ("stderr", "sphere execution failed\n"),
            ("argv", json.loads(baseline)["runs"][0]["argv"]),
            ("source", "examples/m64_rgb_cylinder.sdf"),
            ("retained_fixture", "examples/m64_rgb_cylinder.sdf"),
            ("stdout", valid["stdout"].replace("sphere::body 4 0 0", "sphere::body 4.000000000002 0 0")),
            ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600),
        ):
            with self.subTest(field=field):
                record = json.loads(baseline)
                record["runs"][index][field] = altered
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        for fault in ("missing", "duplicate"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "missing":
                    record["runs"].pop(index)
                else:
                    record["runs"].append(record["runs"][index].copy())
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m66_rehashed_sphere_copy_bytes_or_mode_cannot_replace_source_identity(self):
        source = "examples/m66_rgb_sphere.sdf"
        copied = self.directory / source
        original, mode = copied.read_bytes(), copied.stat().st_mode & 0o777
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        for fault in ("bytes", "mode", "symlink", "missing"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "bytes":
                    copied.write_bytes(b"a different sphere world\n")
                    record["runs"][index]["fixture_sha256"] = QUALIFIER.digest(copied)
                elif fault == "mode":
                    copied.chmod(0o600)
                    record["runs"][index]["fixture_mode"] = 0o600
                else:
                    copied.unlink()
                    if fault == "symlink":
                        copied.symlink_to(self.root / source)
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                error = "unsafe native-off evidence path" if fault == "symlink" else "noisy-example fixture identity"
                with self.assertRaisesRegex(ValueError, error):
                    QUALIFIER.validate_evidence(self.root, self.directory)
                if copied.is_symlink():
                    copied.unlink()
                copied.write_bytes(original)
                copied.chmod(mode)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m67_retained_ellipsoid_execution_rejects_forged_success_and_identity(self):
        source = "examples/m67_rgb_ellipsoid.sdf"
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        valid = json.loads(baseline)["runs"][index]
        for field, altered in (
            ("actual_exit_code", 1), ("stderr", "ellipsoid execution failed\n"),
            ("argv", json.loads(baseline)["runs"][0]["argv"]),
            ("source", "examples/m64_rgb_cylinder.sdf"),
            ("retained_fixture", "examples/m64_rgb_cylinder.sdf"),
            ("stdout", valid["stdout"].replace("ellipsoid::body 4 0 0", "ellipsoid::body 4.000000000002 0 0")),
            ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600),
        ):
            with self.subTest(field=field):
                record = json.loads(baseline)
                record["runs"][index][field] = altered
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        for fault in ("missing", "duplicate"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "missing":
                    record["runs"].pop(index)
                else:
                    record["runs"].append(record["runs"][index].copy())
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m67_rehashed_ellipsoid_copy_bytes_or_mode_cannot_replace_source_identity(self):
        source = "examples/m67_rgb_ellipsoid.sdf"
        copied = self.directory / source
        original, mode = copied.read_bytes(), copied.stat().st_mode & 0o777
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        for fault in ("bytes", "mode", "symlink", "missing"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "bytes":
                    copied.write_bytes(b"a different ellipsoid world\n")
                    record["runs"][index]["fixture_sha256"] = QUALIFIER.digest(copied)
                elif fault == "mode":
                    copied.chmod(0o600)
                    record["runs"][index]["fixture_mode"] = 0o600
                else:
                    copied.unlink()
                    if fault == "symlink":
                        copied.symlink_to(self.root / source)
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                error = "unsafe native-off evidence path" if fault == "symlink" else "noisy-example fixture identity"
                with self.assertRaisesRegex(ValueError, error):
                    QUALIFIER.validate_evidence(self.root, self.directory)
                if copied.is_symlink():
                    copied.unlink()
                copied.write_bytes(original)
                copied.chmod(mode)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)


    def test_m68_retained_primitive_depth_execution_rejects_forged_success_and_identity(self):
        source = "examples/m68_depth_primitives.sdf"
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        valid = json.loads(baseline)["runs"][index]
        for field, altered in (
            ("actual_exit_code", 1), ("stderr", "primitive depth execution failed\n"),
            ("argv", json.loads(baseline)["runs"][0]["argv"]),
            ("source", "examples/m64_rgb_cylinder.sdf"),
            ("retained_fixture", "examples/m64_rgb_cylinder.sdf"),
            ("stdout", valid["stdout"].replace("ellipsoid::body 4 1.5 0", "ellipsoid::body 4.000000000002 1.5 0")),
            ("fixture_sha256", "0" * 64), ("fixture_mode", 0o600),
        ):
            with self.subTest(field=field):
                record = json.loads(baseline)
                record["runs"][index][field] = altered
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        for fault in ("missing", "duplicate"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "missing":
                    record["runs"].pop(index)
                else:
                    record["runs"].append(record["runs"][index].copy())
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                with self.assertRaisesRegex(ValueError, "noisy-example executions"):
                    QUALIFIER.validate_evidence(self.root, self.directory)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

    def test_m68_rehashed_primitive_depth_copy_bytes_or_mode_cannot_replace_source_identity(self):
        source = "examples/m68_depth_primitives.sdf"
        copied = self.directory / source
        original, mode = copied.read_bytes(), copied.stat().st_mode & 0o777
        baseline = json.dumps(self.report["noisy_examples"])
        index = QUALIFIER.NOISY_EXAMPLES.index(source)
        for fault in ("bytes", "mode", "symlink", "missing"):
            with self.subTest(fault=fault):
                record = json.loads(baseline)
                if fault == "bytes":
                    copied.write_bytes(b"a different primitive depth world\n")
                    record["runs"][index]["fixture_sha256"] = QUALIFIER.digest(copied)
                elif fault == "mode":
                    copied.chmod(0o600)
                    record["runs"][index]["fixture_mode"] = 0o600
                else:
                    copied.unlink()
                    if fault == "symlink":
                        copied.symlink_to(self.root / source)
                self.report["noisy_examples"] = record
                self.write_json("noisy-examples.json", record)
                self.finish_manifest()
                error = "unsafe native-off evidence path" if fault == "symlink" else "noisy-example fixture identity"
                with self.assertRaisesRegex(ValueError, error):
                    QUALIFIER.validate_evidence(self.root, self.directory)
                if copied.is_symlink():
                    copied.unlink()
                copied.write_bytes(original)
                copied.chmod(mode)
        self.report["noisy_examples"] = json.loads(baseline)
        self.write_json("noisy-examples.json", self.report["noisy_examples"])
        self.finish_manifest()
        QUALIFIER.validate_evidence(self.root, self.directory)

class CylinderFiniteOutput(unittest.TestCase):
    def test_m64_requires_exact_sorted_four_static_poses_and_two_step_headline(self):
        source = "examples/m64_rgb_cylinder.sdf"
        self.assertEqual(len(QUALIFIER.NOISY_EXAMPLES), 47)
        self.assertEqual(QUALIFIER.NOISY_EXAMPLES[32:37], (
            "examples/m59_multiple_diff_drives.sdf", "examples/m61_eight_diff_drives.sdf",
            "examples/m62_eight_joint_controllers.sdf", "examples/m63_two_rgb_cameras.sdf", source))
        self.assertEqual(QUALIFIER.NOISY_LINKS[source], {
            "default::backdrop::body": (7, 0, 0),
            "default::cylinder::body": (4, 0, 0),
            "default::occluder::body": (2, 0, 0),
            "default::rig::body": (0, 0, 0),
        })
        headline = "simulation_ns=2000000 iterations=2\n"
        poses = ["default::backdrop::body 7 0 0", "default::cylinder::body 4 0 0",
                 "default::occluder::body 2 0 0", "default::rig::body 0 0 0"]
        valid = headline + "\n".join(poses) + "\n"
        self.assertTrue(QUALIFIER.noisy_output_matches(source, valid))
        corrupt = ["", headline, valid.rstrip("\n"), valid + "\n",
                   valid.replace("simulation_ns=2000000", "simulation_ns=1000000"),
                   valid.replace("iterations=2", "iterations=1"),
                   headline + "\n".join(reversed(poses)) + "\n",
                   headline + "\n".join(poses[:-1]) + "\n",
                   valid + poses[0] + "\n", valid.replace(poses[1], poses[0])]
        for index, pose in enumerate(poses):
            fields = pose.split()
            for axis in range(1, 4):
                for wrong in ("NaN", "inf", "-inf", "1e309", "not-a-number",
                              str(float(fields[axis]) + 2e-12)):
                    changed = fields.copy()
                    changed[axis] = wrong
                    rows = poses.copy()
                    rows[index] = " ".join(changed)
                    corrupt.append(headline + "\n".join(rows) + "\n")
            corrupt.extend((valid.replace(pose, pose + " 0"),
                            valid.replace(pose, pose.replace(" ", "  ", 1)),
                            valid.replace(pose, pose.replace("::body", "::unknown"))))
        for stdout in corrupt:
            with self.subTest(stdout=stdout):
                self.assertFalse(QUALIFIER.noisy_output_matches(source, stdout))
