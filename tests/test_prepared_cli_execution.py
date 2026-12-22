# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Genuine Cargo contexts and once-only bounded prepared-binary execution."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("prepared_cli_verify", ROOT / "scripts/verify.py")
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class PreparedCliExecution(unittest.TestCase):
    def fixture(self, failing=False, *, priority=False, primary=False, wide=False, uncovered=False):
        scratch = tempfile.TemporaryDirectory(prefix="prepared CLI ")
        self.addCleanup(scratch.cleanup)
        root = Path(scratch.name).resolve()
        package = root / "crates/gz-sim-cli"
        (package / "examples").mkdir(parents=True)
        (package / "tests").mkdir()
        (package / "src").mkdir()
        (root / "Cargo.toml").write_text('[workspace]\nmembers=["crates/gz-sim-cli"]\nresolver="3"\n')
        examples = ["serial_transfer", "quick"]
        if priority:
            examples += ["serial_place", "traction_course", "terrain_walk", "local_robot_foundations"]
        (package / "Cargo.toml").write_text('[package]\nname="gz-sim-cli"\nversion="1.2.3"\nedition="2024"\n' +
            ''.join('[[example]]\nname="' + name + '"\ntest=true\n' for name in examples))
        (package / "build.rs").write_text('fn main() { println!("cargo::rustc-env=ACTUAL_BUILD_VALUE=build supplied"); }\n')
        (package / "src/lib.rs").write_text('pub fn value() -> u32 { 7 }\n')
        (package / "src/main.rs").write_text('fn main() {}\n')
        body = r'''
use std::{env,fs,path::Path,time::{Duration,Instant}};
#[test]
fn actual_body() {
    let expected=Path::new(env!("CARGO_MANIFEST_DIR"));
    assert_eq!(env::current_dir().unwrap(),expected);
    assert_eq!(env::var("CARGO_MANIFEST_DIR").unwrap(),expected.to_str().unwrap());
    assert_eq!(env::var("CARGO_MANIFEST_PATH").unwrap(),expected.join("Cargo.toml").to_str().unwrap());
    assert_eq!(env::var("CARGO_PKG_VERSION").unwrap(),"1.2.3");
    assert_eq!(env::var("ACTUAL_BUILD_VALUE").unwrap(),"build supplied");
    assert!(env::var_os("GZ_COVERAGE_CONTEXT_DIR").is_none());
    assert_eq!(env::var("PRIVATE_VALUE").unwrap(),"private token\nquote\"snow雪");
    assert!(env::var("LD_LIBRARY_PATH").unwrap().contains("deps"));
    let markers=env::var("MARKERS").unwrap();
    let name="FIXTURE_NAME";
    fs::OpenOptions::new().write(true).create_new(true).open(Path::new(&markers).join(name)).unwrap();
    if name!="cli" && env::var("OVERLAP").unwrap()=="1" {
        let other=if name=="quick" {"serial_transfer"} else {"quick"};
        let until=Instant::now()+Duration::from_secs(5);
        while !Path::new(&markers).join(other).exists() {
            assert!(Instant::now()<until,"independent binary was not admitted");
            std::thread::sleep(Duration::from_millis(5));
        }
    }
    if name=="quick" { assert_ne!(env::var("FAIL_QUICK").unwrap(),"1"); }
    println!("actual runtime {name}");
}
'''
        if uncovered:
            (package / "src/lib.rs").write_text('pub fn value() -> u32 {\n if std::env::var_os("GZ_FIXTURE_UNTAKEN").is_some() {\n  8\n } else {\n  7\n }\n}\n')
            body=body.replace('let expected=Path::new', 'assert_eq!(gz_sim_cli::value(),7);\n    let expected=Path::new')
        for name in [*examples, "cli"]:
            path = package / ("tests/cli.rs" if name == "cli" else f"examples/{name}.rs")
            path.write_text(body.replace("FIXTURE_NAME", name))
        if primary:
            peer = root / "crates/gz-sim-scene"
            (peer / "src").mkdir(parents=True)
            (peer / "tests").mkdir()
            (root / "Cargo.toml").write_text('[workspace]\nmembers=["crates/gz-sim-cli","crates/gz-sim-scene"]\nresolver="3"\n')
            (peer / "Cargo.toml").write_text('[package]\nname="gz-sim-scene"\nversion="1.2.3"\nedition="2024"\n[[bin]]\nname="scene-peer"\npath="src/main.rs"\n')
            (peer / "src/lib.rs").write_text('pub fn peer() -> u32 { 8 }\n')
            (peer / "src/main.rs").write_text('fn main() {}\n')
            (peer / "build.rs").write_bytes((package / "build.rs").read_bytes())
            peer_names = ["quick", "walk_heading"] + (["peer_a", "peer_b"] if wide else [])
            for name in peer_names:
                source = body.replace("FIXTURE_NAME", name).replace(
                    'let other=if name=="quick" {"serial_transfer"} else {"quick"};',
                    'let other=if name=="quick" {"walk_heading"} else {"quick"};')
                source = source.replace('println!("actual runtime {name}");',
                    'assert_eq!(env::var("CARGO_BIN_EXE_scene-peer").unwrap(),env!("CARGO_BIN_EXE_scene-peer"));\n    assert_eq!(env::var("RUST_TEST_THREADS").unwrap(),"1");\n    println!("actual runtime {name}");')
                if wide:
                    source = source.replace('let other=if name=="quick" {"walk_heading"} else {"quick"};',
                        'let peers=["quick","walk_heading","peer_a","peer_b"];').replace(
                        'while !Path::new(&markers).join(other).exists()',
                        'while peers.iter().any(|peer| !Path::new(&markers).join(peer).exists())')
                (peer / f"tests/{name}.rs").write_text(source)
            cli = package / "tests/cli.rs"
            cli.write_text(cli.read_text().replace('println!("actual runtime {name}");',
                'assert_eq!(env::var("CARGO_BIN_EXE_gz-sim-cli").unwrap(),env!("CARGO_BIN_EXE_gz-sim-cli"));\n    println!("actual runtime {name}");'))
        output = root / "profile"
        output.mkdir()
        (output / "raw").mkdir()
        private = root / "private-contexts"
        private.mkdir(mode=0o700)
        markers = root / "markers"
        markers.mkdir()
        target = root / "target"
        target.mkdir()
        env = {key: value for key, value in os.environ.items() if key not in
               (verify.CLI_CONTEXT_ENV, "RUSTC_WORKSPACE_WRAPPER", "GZ_VERIFY_DEADLINE", "GZ_COVERAGE_CASE_WORKERS")}
        env.update(CARGO_TARGET_DIR=str(target), RUSTC_WRAPPER="", RUSTFLAGS="-C instrument-coverage",
                   LLVM_PROFILE_FILE=str(output / "raw/run-%p-%m.profraw"), TMPDIR=str(private),
                   PRIVATE_VALUE='private token\nquote"snow雪', CARGO_PKG_PRIVATE_TOKEN="secret projection marker",
                   MARKERS=str(markers), FAIL_QUICK=str(int(failing)), RUST_TEST_THREADS="1", OVERLAP="0")
        runner = output / "coverage-test-runner"
        subprocess.run(["rustc", "--edition=2024", "-Dwarnings", str(ROOT / "scripts/coverage-test-runner.rs"),
                        "-o", str(runner)], check=True, env=env)
        host = next(line[6:] for line in subprocess.check_output(["rustc", "-vV"], text=True).splitlines()
                    if line.startswith("host: "))
        command = ["cargo", "test", "--offline", "-p", "gz-sim-cli", *sum((["--example", name] for name in examples), []),
                   "--test", "cli", "--message-format=json", "--config",
                   f"target.{host}.runner=" + json.dumps([str(runner)])]
        if primary:
            command = ["cargo", "test", "--offline", "-p", "gz-sim-cli", "-p", "gz-sim-scene",
                       "--lib", "--bins", *sum((["--test", name] for name in ["cli", *peer_names]), []),
                       "--message-format=json", "--config", f"target.{host}.runner=" + json.dumps([str(runner)])]
        prepared = subprocess.run([*command, "--no-run"], cwd=root, env=env, capture_output=True, text=True, check=True)
        rows = verify.cargo_build_rows(prepared.stdout)
        executables = sorted(row["executable"] for row in rows if row["profile"]["test"] and row.get("executable"))
        item = dict(name="primary" if primary else "cli", command=command, test_executables=executables)
        return root, output, private, markers, env, runner, rows, item

    def exercise(self, failing=False):
        root, output, private, markers, env, runner, rows, item = self.fixture(failing)
        available = min(os.cpu_count() or 1, len(os.sched_getaffinity(0))) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
        env["OVERLAP"] = str(int(available >= 2 and verify.profile_process._parallel_process_limit() >= 2))
        with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(root)}), \
                patch.object(verify, "ACTIVE_CI_SHARD", None), \
                patch.object(verify, "assign_execution_unit_owners", side_effect=AssertionError("local run was partitioned")):
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "headless-test-groups.json")
        self.assertNotIn("ci_shard", item)
        self.assertNotIn("unit_roster", item)
        self.assertEqual(result.returncode == 0, not failing, result.stderr)
        self.assertEqual({path.name for path in markers.iterdir()}, {"serial_transfer", "quick", "cli"})
        self.assertEqual(list(private.iterdir()), [])
        self.assertEqual(list(root.glob("gz-cli-context-*")), [])
        self.assertTrue(item["command"][-1] == "--list")
        self.assertEqual(item["logical_command"], result.args)
        self.assertEqual(item["preparation"]["purpose"], "cargo-runtime-context-and-test-list-only")
        self.assertNotIn("actual runtime", (output / "tests-cli-discovery.stdout").read_text())
        self.assertEqual(len(item["executions"]), 3)
        self.assertIn("serial_transfer", Path(item["executions"][0]["executable"]).name)
        self.assertEqual(result.stdout, "".join((output / row["stdout"]).read_text() for row in item["executions"]))
        public = json.dumps(item)
        self.assertNotIn("secret projection marker", public)
        self.assertNotIn("private token", public)
        self.assertFalse(item["private_context_bytes_retained"])
        self.assertFalse(item["private_environment_independently_rehashed"])
        for row in item["executions"]:
            self.assertEqual(row["argv"][1:], [])
            self.assertEqual(row["command"], [str(runner), *row["argv"]])
            self.assertEqual(row["executable_sha256_before"], row["executable_sha256_after"])
            self.assertEqual(row["stdout_sha256"], hashlib.sha256((output / row["stdout"]).read_bytes()).hexdigest())
            self.assertEqual(set(row["environment_overrides"]), {"LLVM_PROFILE_FILE"})
            self.assertTrue(any((output / "raw").glob(row["raw_prefix"] + "*.profraw")))
        self.assertTrue(item["discovery_raw"])
        self.assertTrue(all(name.startswith("cli-discovery-raw/") for name in item["discovery_raw"]))
        self.assertTrue(all(not path.name.startswith("cli-exec-") for path in (output / "cli-discovery-raw").iterdir()))
        self.assertEqual(item["runner"]["sha256"], hashlib.sha256(runner.read_bytes()).hexdigest())

    def test_real_cargo_context_once_only_and_parallel_runtime_are_retained(self):
        self.exercise()

    def test_nonzero_binary_keeps_other_real_runtime_results(self):
        self.exercise(failing=True)

    def test_context_owner_or_argv_tampering_refuses_before_any_body(self):
        root, output, private, markers, env, runner, rows, item = self.fixture()
        # A cache need not have a literal target/artifacts basename. Refuse it
        # before Cargo/context/output writes, while allowing a TMPDIR ancestor
        # of the exported Source and its fresh sibling context directory.
        cache = root / "arbitrary-cache-name"
        cache.mkdir(mode=0o700)
        for parent in (Path(env["CARGO_TARGET_DIR"]), cache, output):
            with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(parent)}), \
                    patch.object(verify.profile_process, "run") as discovery:
                guarded = dict(env, GZ_VERIFY_BUILD_CACHE=str(cache))
                with self.assertRaisesRegex(ValueError, "compiler caches"):
                    verify.prepared_cli_execution(item, rows, output, guarded, runner, [item], output / "plan.json")
                discovery.assert_not_called()
                self.assertFalse((output / "cli-discovery-raw").exists())
        actual = verify.profile_process.run
        def corrupt(*args, **kwargs):
            result = actual(*args, **kwargs)
            if kwargs.get("label") == "tests-cli-discovery":
                path = next(Path(kwargs["env"][verify.CLI_CONTEXT_ENV]).glob("*.json"))
                value = json.loads(path.read_text()); value["argv"].append("--ignored")
                path.write_text(json.dumps(value))
            return result
        with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(private)}), \
                patch.object(verify.profile_process, "run", side_effect=corrupt):
            with self.assertRaisesRegex(ValueError, "argument binding"):
                verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
        self.assertEqual(list(markers.iterdir()), [])
        self.assertEqual(list(private.iterdir()), [])

    def test_public_projection_does_not_expose_ambient_prefix_secrets(self):
        values = {"CARGO_PKG_NAME": "owned", "CARGO_PKG_SECRET": "private", "CARGO_BIN_EXE_owned": "/bin/owned",
                  "CARGO_BIN_EXE_secret": "private", "RUSTUP_AUTH_TOKEN": "private", "RUSTUP_TOOLCHAIN": "stable"}
        self.assertEqual(verify.cli_safe_environment(values, {"owned": "/bin/owned"}),
                         {key: values[key] for key in ("CARGO_BIN_EXE_owned", "CARGO_PKG_NAME", "RUSTUP_TOOLCHAIN")})

        with self.assertRaisesRegex(ValueError, "binary environment"):
            verify.cli_safe_environment(values, {"owned": "/different-current-artifact"})

    def test_actual_zero_harness_absence_never_waives_real_ignored_or_filtered_cases(self):
        with tempfile.TemporaryDirectory(prefix="zero libtest RAW boundary ") as directory:
            root = Path(directory).resolve()
            raw = root / "raw"; raw.mkdir()
            programs = {"zero": "", "one": "#[test] fn actual() {}\n",
                        "ignored": "#[test] #[ignore] fn dormant() { panic!(\"ignored body\"); }\n"}
            outputs = {}
            for name, source in programs.items():
                path = root / (name + ".rs"); path.write_text(source)
                binary = root / name
                # Deliberately ordinary, noninstrumented REAL libtest programs:
                # absence is observed, not manufactured by deleting counters.
                subprocess.run(["rustc", "--edition=2024", "--test", "-Dwarnings", str(path), "-o", str(binary)], check=True)
                environment = dict(os.environ, LLVM_PROFILE_FILE=str(raw / (name + "-%p-%m.profraw")))
                outputs[name] = subprocess.run([binary], env=environment, capture_output=True, text=True, check=True)
            zero = outputs["zero"]
            self.assertTrue(verify.cli_zero_test_harness(zero.stdout))
            self.assertEqual(list(raw.iterdir()), [])
            verify.cli_check_runtime_counters(zero, raw, "zero-")
            empty = raw / "zero-empty.profraw"; empty.touch()
            with self.assertRaisesRegex(ValueError, "emitted no counters"):
                verify.cli_check_runtime_counters(zero, raw, "zero-")
            empty.unlink()
            filtered = subprocess.run([root / "one", "no_matching_case"],
                env=dict(os.environ, LLVM_PROFILE_FILE=str(raw / "filtered-%p-%m.profraw")),
                capture_output=True, text=True, check=True)
            for name, result in (("one", outputs["one"]), ("ignored", outputs["ignored"]), ("filtered", filtered)):
                with self.subTest(transcript=result.stdout):
                    self.assertEqual(list(raw.glob(name + "-*.profraw")), [])
                    self.assertFalse(verify.cli_zero_test_harness(result.stdout))
                    with self.assertRaisesRegex(ValueError, "emitted no counters"):
                        verify.cli_check_runtime_counters(result, raw, name + "-")
            self.assertFalse(verify.cli_zero_test_harness(zero.stdout + zero.stdout))
            self.assertFalse(verify.cli_zero_test_harness(zero.stdout + "test invented ... ok\n"))

    def test_four_cpu_runtime_keeps_two_cli_roots_without_multiplying_case_workers(self):
        root, output, _, markers, env, runner, rows, item = self.fixture()
        env.pop("GZ_COVERAGE_CASE_WORKERS", None)
        env.pop("RUST_TEST_THREADS", None)
        with patch.object(verify.os, "cpu_count", return_value=4), \
                patch.object(verify.os, "sched_getaffinity", return_value=set(range(4))), \
                patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(root)}):
            verify.cpu_environment_defaults(env)
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((item["binary_workers"], item["case_workers_per_binary"]), (2, 1))
        self.assertEqual({path.name for path in markers.iterdir()}, {"quick", "serial_transfer", "cli"})

    def test_measured_priority_runs_every_genuine_root_once_in_canonical_longest_first_order(self):
        root, output, private, markers, env, runner, rows, item = self.fixture(priority=True)
        env["GZ_COVERAGE_CASE_WORKERS"] = "4"
        with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(root)}), \
                patch.object(verify.os, "cpu_count", return_value=32), \
                patch.object(verify.os, "sched_getaffinity", return_value=set(range(32))):
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("case_execution_policy", item)
        self.assertNotIn("case_discovery", item)
        names = [Path(row["executable"]).name.rsplit('-', 1)[0] for row in item["executions"]]
        first = (["terrain_walk", "local_robot_foundations"] if item["case_workers_per_binary"] >= 3
                 else ["local_robot_foundations", "terrain_walk"])
        self.assertEqual(names, [*first, "serial_transfer", "serial_place", "traction_course", "cli", "quick"])
        self.assertEqual({path.name for path in markers.iterdir()}, set(names))
        self.assertEqual(len(names), len(set(item["test_executables"])))
        self.assertTrue(all(row["returncode"] == 0 for row in item["executions"]))
        self.assertEqual(list(private.iterdir()), [])
        self.assertEqual(list(root.glob("gz-cli-context-*")), [])
        # Known names only affect EXAMPLE records; anchors and unknown names
        # retain the existing absolute-path tie break and are never filtered.
        roots = {"/z": {"target": {"kind": ["test"], "name": "terrain_walk"}},
                 "/a": {"target": {"kind": ["example"], "name": "unknown"}},
                 "/m": {"target": {"kind": ["example"], "name": "serial_place"}}}
        self.assertEqual(verify.cli_execution_order(roots, 4), ["/m", "/a", "/z"])
        for invalid in (0, 5, True):
            with self.assertRaisesRegex(ValueError, "case-worker bound"):
                verify.cli_execution_order(roots, invalid)

    def test_primary_real_multi_package_roots_keep_context_raw_and_bounded_overlap(self):
        for failing, cpus in ((False, 4), (True, 4), (False, 32)):
            with self.subTest(failing=failing, cpus=cpus):
                root, output, private, markers, env, runner, rows, item = self.fixture(failing, primary=True, wide=cpus==32)
                env["OVERLAP"] = "1"
                env["RUST_TEST_THREADS"] = "99"
                with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(private)}), \
                        patch.object(verify.os, "cpu_count", return_value=cpus), \
                        patch.object(verify.os, "sched_getaffinity", return_value=set(range(cpus))), \
                        patch.object(verify.profile_process, "_parallel_process_limit", return_value=2 if cpus==4 else 4):
                    result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
                self.assertEqual(result.returncode == 0, not failing, result.stderr)
                self.assertEqual(item["binary_workers"], 2 if cpus==4 else 4)
                self.assertEqual(item["case_workers_per_binary"], 1)
                self.assertEqual({p.name for p in markers.iterdir()}, {"walk_heading", "quick", "cli"} | ({"peer_a", "peer_b"} if cpus==32 else set()))
                self.assertEqual(set(item["test_executables"]), {r["executable"] for r in item["executions"]})
                self.assertEqual(len(item["executions"]), 9 if cpus==32 else 7)
                self.assertIn("walk_heading", Path(item["executions"][0]["executable"]).name)
                self.assertEqual({tuple(r["target"]["kind"]) for r in rows if r["profile"]["test"]}, {("lib",), ("bin",), ("test",)})
                for package in ("gz-sim-cli", "scene-peer"):
                    bins = [r for r in rows if r["target"]["kind"]==["bin"] and r["target"]["name"]==package]
                    self.assertEqual({r["profile"]["test"] for r in bins}, {False, True})
                self.assertEqual(result.stdout, "".join((output / r["stdout"]).read_text() for r in item["executions"]))
                for row in item["executions"]:
                    self.assertEqual(row["executable_sha256_before"], row["executable_sha256_after"])
                    self.assertEqual(row["argv"][1:], [])
                    self.assertEqual(row["cwd"], str(Path(row["manifest_path"]).parent))
                    self.assertEqual(set(row["environment_overrides"]), {"LLVM_PROFILE_FILE", "RUST_TEST_THREADS"})
                    self.assertEqual(row["cargo_environment"]["CARGO_MANIFEST_PATH"], row["manifest_path"])
                    self.assertTrue(row["raw_prefix"].startswith("primary-exec-"))
                    if row["returncode"] == 0 and not verify.cli_zero_test_harness((output / row["stdout"]).read_text()):
                        self.assertTrue(any((output / "raw").glob(row["raw_prefix"] + "*.profraw")))
                self.assertTrue(all(n.startswith("primary-discovery-raw/") for n in item["discovery_raw"]))
                self.assertEqual(list(private.iterdir()), [])

    def test_primary_missing_context_provider_or_duplicate_owner_refuses_before_body(self):
        for defect in ("missing", "extra", "provider", "duplicate", "owner"):
            with self.subTest(defect=defect):
                root, output, private, markers, env, runner, rows, item = self.fixture(primary=True)
                if defect == "duplicate":
                    item["test_executables"].append(item["test_executables"][0])
                if defect == "owner":
                    roots = [r for r in rows if r["profile"]["test"] and r.get("executable")]
                    roots[0]["manifest_path"] = str(root / "foreign/Cargo.toml")
                actual = verify.profile_process.run
                def corrupt(*args, **kwargs):
                    result = actual(*args, **kwargs)
                    if kwargs.get("label") == "tests-primary-discovery":
                        contexts = sorted(Path(kwargs["env"][verify.CLI_CONTEXT_ENV]).glob("*.json"))
                        if defect == "missing": contexts[0].unlink()
                        if defect == "extra":
                            extra = contexts[0].with_name("context-999999999.json")
                            extra.write_bytes(contexts[0].read_bytes()); extra.chmod(0o600)
                        if defect == "provider":
                            for path in contexts:
                                value = json.loads(path.read_text())
                                key = next((k for k in value["env"] if k.startswith("CARGO_BIN_EXE_")), None)
                                if key:
                                    value["env"][key] = "/wrong/provider"
                                    path.write_text(json.dumps(value)); break
                    return result
                with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(private)}), \
                        patch.object(verify.profile_process, "run", side_effect=corrupt):
                    with self.assertRaises(ValueError):
                        verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
                self.assertEqual(list(markers.iterdir()), [])
                self.assertEqual(list(private.iterdir()), [])

    def scene_suite_fixture(self, *, failing=False, empty=False, continuous=False):
        import time
        scratch = tempfile.TemporaryDirectory(prefix="scene module contexts ")
        self.addCleanup(scratch.cleanup)
        root = Path(scratch.name).resolve(); package = root / "crates/gz-sim-scene"
        (package / "tests/suites").mkdir(parents=True); (package / "tests/support").mkdir()
        (package / "tests/fixtures").mkdir(); (package / "src").mkdir(); (root / "planning").mkdir()
        (root / "Cargo.toml").write_text('[workspace]\nmembers=["crates/gz-sim-scene"]\nresolver="3"\n')
        cargo='[package]\nname="gz-sim-scene"\nversion="1.2.0"\nedition="2024"\nautotests=false\n[[bin]]\nname="scene-peer"\npath="src/main.rs"\n'
        (package / "src/main.rs").write_text('fn main() {}\n')
        (package / "src/lib.rs").write_text('use std::sync::atomic::{AtomicUsize,Ordering};\nstatic GLOBAL:AtomicUsize=AtomicUsize::new(0);\npub fn bump()->usize{GLOBAL.fetch_add(1,Ordering::SeqCst)}\n')
        (package / "tests/support/values.rs").write_text('#[test] fn helper_keeps_parent_scope(){assert_eq!(super::value(),0);}\n')
        (package / "tests/fixtures/value.txt").write_text('unchanged include path\n')
        keeper=package/'tests/no_native_backends.rs';keeper.write_text('#[test] fn named_qualifier_stays_available() {}\n')
        data=dict(version=1,package='gz-sim-scene',suites={},standalone=[str(keeper.relative_to(root))])
        modules=[]
        for index in range(8):
            suite=f'scene_suite_{index:02d}'; names=[f'module_{index:02d}_a',f'module_{index:02d}_b']
            data['suites'][suite]=[f'crates/gz-sim-scene/tests/{name}.rs' for name in names]
            body=('// Copyright (C) 2026 Open Source Robotics Foundation\n'
                  '// SPDX-License-Identifier: Apache-2.0\n'
                  '// Original integration modules retain their source paths and run in separate processes.\n')
            for name in names:
                modules.append(name);body+=f'#[path = "../{name}.rs"]\nmod {name};\n'
                source=r'''
use std::{env,fs,path::Path};
#[path="support/values.rs"] mod support;
fn value()->usize{0}
#[test] fn a_first() {
 assert_eq!(gz_sim_scene::bump(),0,"another original module ran in this process");
 assert_eq!(env::current_dir().unwrap(),Path::new(env!("CARGO_MANIFEST_DIR")));
 assert_eq!(env::var("CARGO_MANIFEST_DIR").unwrap(),env!("CARGO_MANIFEST_DIR"));
 assert_eq!(env::var("CARGO_BIN_EXE_scene-peer").unwrap(),env!("CARGO_BIN_EXE_scene-peer"));
 assert_eq!(include_str!("fixtures/value.txt"),"unchanged include path\n");
 assert!(env::var_os("GZ_COVERAGE_CONTEXT_DIR").is_none());
 fs::write(Path::new(&env::var("MARKERS").unwrap()).join("__MODULE_NAME__.pid"),std::process::id().to_string()).unwrap();
}
#[test] fn b_second() {
 assert_eq!(gz_sim_scene::bump(),1,"original module cases lost their shared process");
 assert_eq!(fs::read_to_string(Path::new(&env::var("MARKERS").unwrap()).join("__MODULE_NAME__.pid")).unwrap(),std::process::id().to_string());
 assert_ne!(env::var("FAIL_MODULE").unwrap(),"__MODULE_NAME__","controlled genuine failure");
}
#[test] #[ignore="retained ignore policy"] fn c_ignored(){panic!("ignored body executed");}
'''.replace('__MODULE_NAME__',name)
                if empty and name=='module_00_a':source='// An invalid logical module with zero actual cases.\n'
                (package/f'tests/{name}.rs').write_text(source)
            (package/f'tests/suites/{suite}.rs').write_text(body)
            cargo+=f'[[test]]\nname="{suite}"\npath="tests/suites/{suite}.rs"\n'
        cargo+='[[test]]\nname="no_native_backends"\npath="tests/no_native_backends.rs"\n'
        (package/'Cargo.toml').write_text(cargo)
        (root/verify.SCENE_SUITE_MANIFEST).write_text(json.dumps(data,indent=2)+'\n')
        output=root/'profile';output.mkdir();(output/'raw').mkdir();private=root/'private';private.mkdir(mode=0o700)
        markers=root/'markers';markers.mkdir();target=root/'target';target.mkdir()
        env={k:v for k,v in os.environ.items() if k not in (verify.CLI_CONTEXT_ENV,'RUSTC_WORKSPACE_WRAPPER','GZ_COVERAGE_CASE_WORKERS')}
        env.update(CARGO_TARGET_DIR=str(target),RUSTC_WRAPPER='',RUSTFLAGS='-C instrument-coverage',
            RUSTUP_TOOLCHAIN='1.97.1',LLVM_PROFILE_FILE=str(output/'raw/run-%p-%m.profraw'),
            TMPDIR=str(private),MARKERS=str(markers),FAIL_MODULE='module_00_b' if failing else '',RUST_TEST_THREADS='1',
            GZ_VERIFY_DEADLINE=str(min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+120)))
        if continuous:
            env['RUSTFLAGS'] += ' -C llvm-args=-runtime-counter-relocation'
        runner=output/'coverage-test-runner'
        subprocess.run(['rustc','--edition=2024','-Dwarnings',str(ROOT/'scripts/coverage-test-runner.rs'),'-o',str(runner)],
            check=True,env=env,timeout=20)
        host=next(line[6:] for line in subprocess.check_output(['rustc','-vV'],text=True,env=env,timeout=10).splitlines() if line.startswith('host: '))
        command=['cargo','test','--offline','-p','gz-sim-scene',*sum((['--test',name] for name in data['suites']),[]),
            '--message-format=json','--config',f'target.{host}.runner='+json.dumps([str(runner)])]
        prepared=subprocess.run([*command,'--no-run'],cwd=root,env=env,capture_output=True,text=True,check=True,timeout=45)
        (output/'headless-build.stdout').write_text(prepared.stdout)
        rows=verify.cargo_build_rows(prepared.stdout)
        roots=sorted(row['executable'] for row in rows if row['profile']['test'] and row.get('executable'))
        item=dict(name='primary',command=command,test_executables=roots)
        return root,package,output,private,markers,env,runner,rows,item,modules,data

    def test_scene_suite_shares_links_but_retains_each_original_module_process_and_ignore_policy(self):
        for failing in (False,True):
            with self.subTest(failing=failing):
                root,package,output,private,markers,env,runner,rows,item,modules,_=self.scene_suite_fixture(failing=failing)
                with patch.object(verify,'ROOT',root),patch.dict(os.environ,{'TMPDIR':str(private)}):
                    result=verify.prepared_cli_execution(item,rows,output,env,runner,[item],output/'plan.json')
                self.assertEqual(result.returncode==0,not failing,result.stderr)
                self.assertEqual(len(item['test_executables']),8)
                self.assertEqual(len(item['executions']),16)
                self.assertEqual({r['logical_module']['name'] for r in item['executions']},set(modules))
                pids={(markers/(name+'.pid')).read_text() for name in modules}
                self.assertEqual(len(pids),16,'original modules must have distinct actual processes')
                self.assertEqual(list(private.iterdir()),[])
                self.assertEqual(result.stdout,''.join((output/r['stdout']).read_text() for r in item['executions']))
                self.assertEqual(len(item['suite_discovery']),8)
                self.assertEqual(sum(r['returncode']!=0 for r in item['executions']),int(failing))
                for row in item['executions']:
                    card=row['logical_module']
                    self.assertEqual(row['argv'][1:],[card['name']+'::','--test-threads=1'])
                    self.assertEqual((len(card['cases']),len(card['ignored']),card['suite_cases']),(4,1,8))
                    self.assertTrue(all(name.startswith(card['name']+'::') for name in card['cases']))
                    self.assertEqual(row['cwd'],str(package))
                    self.assertEqual(row['environment_overrides']['RUST_TEST_THREADS'],'1')
                    self.assertTrue(any((output/'raw').glob(row['raw_prefix']+'*.profraw')))
                    self.assertEqual(row['executable_sha256_before'],row['executable_sha256_after'])
                if not failing:
                    # A single unfiltered process is demonstrably NOT equivalent:
                    # the dependency-global state crosses original module boundaries.
                    negative=root/'negative';negative.mkdir()
                    actual=subprocess.run([item['test_executables'][0],'--test-threads=1'],cwd=package,
                        env=dict(env,MARKERS=str(negative),LLVM_PROFILE_FILE=str(negative/'%p-%m.profraw')),
                        capture_output=True,text=True,timeout=10)
                    self.assertNotEqual(actual.returncode,0)
                    self.assertIn('another original module ran in this process',actual.stdout)

    def test_scene_suite_census_rejects_missing_extra_duplicate_and_zero_case_modules(self):
        root,package,output,private,markers,env,runner,rows,item,_,data=self.scene_suite_fixture(empty=True)
        path=root/verify.SCENE_SUITE_MANIFEST;original=path.read_text()
        with patch.object(verify,'ROOT',root):
            for defect in ('missing','duplicate','extra'):
                altered=json.loads(original)
                if defect=='missing':altered['suites']['scene_suite_00'].pop()
                elif defect=='duplicate':altered['suites']['scene_suite_00'].append(altered['suites']['scene_suite_00'][0])
                else:altered['suites']['scene_suite_00'].append('crates/gz-sim-scene/tests/foreign.rs')
                path.write_text(json.dumps(altered))
                with self.subTest(defect=defect),self.assertRaises(ValueError):verify.scene_suite_layout(root)
            path.write_text(original)
            with patch.dict(os.environ,{'TMPDIR':str(private)}),self.assertRaisesRegex(ValueError,'no listed tests'):
                verify.prepared_cli_execution(item,rows,output,env,runner,[item],output/'plan.json')
        self.assertEqual(list(markers.iterdir()),[])
        self.assertEqual(list(private.iterdir()),[])

    def test_scene_module_listings_and_success_transcripts_cannot_hide_cases_or_change_ignore_policy(self):
        valid='module::first: test\nmodule::second: test\n'
        self.assertEqual(verify.scene_suite_listing(valid),['module::first','module::second'])
        for malformed in ('module::first: benchmark\n',valid+valid,'module::first: test\nnot a listing\n'):
            with self.subTest(malformed=malformed),self.assertRaises(ValueError):verify.scene_suite_listing(malformed)
        card=dict(cases=['module::first','module::second'],ignored=['module::second'])
        good='test module::first ... ok\ntest module::second ... ignored, reason\ntest result: ok. 1 passed; 0 failed; 1 ignored; 0 measured; 2 filtered out; finished in 0.01s\n'
        verify.check_scene_module_result(subprocess.CompletedProcess([],0,good,''),card,4)
        for wrong in (good.replace('module::first','other::first'),good.replace('1 ignored','0 ignored'),
                      good.replace('2 filtered out','0 filtered out'),good.replace('test module::second ... ignored, reason\n','')):
            with self.subTest(wrong=wrong),self.assertRaisesRegex(ValueError,'omitted or added'):
                verify.check_scene_module_result(subprocess.CompletedProcess([],0,wrong,''),card,4)

    def shared_case_fixture(self, *, failing=False, empty=False, matrix=False, continuous=False):
        import time
        scratch = tempfile.TemporaryDirectory(prefix='shared case command slots ')
        self.addCleanup(scratch.cleanup)
        root = Path(scratch.name).resolve(); package = root/'crates/gz-sim-cli'
        (package/'src').mkdir(parents=True); (package/'examples').mkdir(); (package/'tests').mkdir()
        (root/'Cargo.toml').write_text('[workspace]\nmembers=["crates/gz-sim-cli"]\nresolver="3"\n')
        names=sorted(verify.CLI_CASE_FAMILIES|({'serial_transfer'}if matrix else set()))
        (package/'Cargo.toml').write_text('[package]\nname="gz-sim-cli"\nversion="1.2.3"\nedition="2024"\n'+
            ''.join('[[example]]\nname="'+name+'"\ntest=true\n' for name in names))
        (package/'src/lib.rs').write_text(r'''
use std::{env,fs,path::{Path,PathBuf},sync::atomic::{AtomicUsize,Ordering},thread,time::{Duration,Instant}};
static OWN_CASE:AtomicUsize=AtomicUsize::new(0);
fn alter(delta:i32){
 let base=PathBuf::from(env::var("MARKERS").unwrap());let lock=base.join(".lock");let until=Instant::now()+Duration::from_secs(5);
 let held=loop{match fs::OpenOptions::new().write(true).create_new(true).open(&lock){Ok(f)=>break f,Err(e)if e.kind()==std::io::ErrorKind::AlreadyExists=>{assert!(Instant::now()<until);thread::sleep(Duration::from_millis(2));},Err(e)=>panic!("{e}")}};
 let active=fs::read_to_string(base.join("active")).unwrap().parse::<i32>().unwrap()+delta;
 let peak=fs::read_to_string(base.join("peak")).unwrap().parse::<i32>().unwrap().max(active);
 fs::write(base.join("active"),active.to_string()).unwrap();fs::write(base.join("peak"),peak.to_string()).unwrap();
 drop(held);fs::remove_file(lock).unwrap();assert!((0..=4).contains(&active),"more than four actual runnable children");
}
struct Active;impl Drop for Active{fn drop(&mut self){alter(-1);}}
pub fn actual(family:&str,case:&str){
 alter(1);let _owned=Active;assert_eq!(OWN_CASE.fetch_add(1,Ordering::SeqCst),0,"two exact cases shared one process");
 assert_eq!(env::var("RUST_TEST_THREADS").unwrap(),"1");assert!(env::var_os("GZ_COVERAGE_CONTEXT_DIR").is_none());
 if family!="peer"{
  assert_eq!(env::current_dir().unwrap(),Path::new(env!("CARGO_MANIFEST_DIR")));
  assert_eq!(env::var("CARGO_MANIFEST_DIR").unwrap(),env!("CARGO_MANIFEST_DIR"));
  assert_eq!(env::var("CARGO_MANIFEST_PATH").unwrap(),Path::new(env!("CARGO_MANIFEST_DIR")).join("Cargo.toml").to_str().unwrap());
  assert_eq!(env::var("CARGO_PKG_VERSION").unwrap(),"1.2.3");
 }
 let base=PathBuf::from(env::var("MARKERS").unwrap());let name=format!("{family}.{case}");
 let mut marker=fs::OpenOptions::new().write(true).create_new(true).open(base.join(&name)).unwrap();
 use std::io::Write;write!(marker,"{}",std::process::id()).unwrap();drop(marker);
 if env::var("MATRIX").unwrap()=="0"&&(case=="a"||family=="peer"){
  let until=Instant::now()+Duration::from_secs(5);
  while ["local_robot_foundations.a","terrain_walk.a","walking_robot.a","peer.only"].iter().any(|s|!base.join(s).exists()){
   assert!(Instant::now()<until,"four cross-group actual children were not admitted");thread::sleep(Duration::from_millis(2));
  }
 }
 assert_ne!(env::var("FAIL_CASE").unwrap(),name,"controlled exact-case failure");
}
''')
        (package/'src/main.rs').write_text('fn main(){gz_sim_cli::actual("peer","only");}\n')
        for name in names:
            (package/f'examples/{name}.rs').write_text(
                f'#[test] fn a(){{gz_sim_cli::actual("{name}","a");}}\n'+
                f'#[test] fn b(){{gz_sim_cli::actual("{name}","b");}}\n'+
                '#[test] #[ignore="preserved"] fn c_ignored(){panic!("ignored case executed");}\nfn main(){}\n')
        if matrix:
            source=package/'examples/local_robot_foundations.rs'
            source.write_text(source.read_text()+r'''
mod sheet_setdown {
 mod tests {
  #[test] fn the_same_receiver_can_drop_before_or_after_the_fingers_unload(){
   gz_sim_cli::actual("local_robot_foundations","sheet_setdown::tests::the_same_receiver_can_drop_before_or_after_the_fingers_unload");
  }
 }
 mod edge { mod tests {
  #[test] fn an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls(){
   gz_sim_cli::actual("local_robot_foundations","sheet_setdown::edge::tests::an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls");
  }
  #[test] fn resettable_native_recordings_compare_only_at_compatible_public_ticks(){
   gz_sim_cli::actual("local_robot_foundations","sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks");
  }
 } mod margin_tests {
  #[test] fn a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks(){
   gz_sim_cli::actual("local_robot_foundations","sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks");
  }
 } }
 mod impact_clock { mod tests {
  #[test] fn fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison(){
   gz_sim_cli::actual("local_robot_foundations","sheet_setdown::impact_clock::tests::fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison");
  }
 } }
}
''')
            source=package/'examples/serial_transfer.rs'
            source.write_text(source.read_text()+r'''
mod carry { mod tests { mod convergence_tests {
 #[test] fn a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset(){
  gz_sim_cli::actual("serial_transfer","carry::tests::convergence_tests::a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset");
 }
} } }
mod payload { mod tests {
 #[test] fn light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports(){
  gz_sim_cli::actual("serial_transfer","payload::tests::light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports");
 }
} }
''')
            source=package/'examples/terrain_walk.rs'
            source.write_text(source.read_text()+r'''
mod tests {
 #[test] fn feedback_comparison_records_both_native_lanes_and_first_loaded_intervals(){
  gz_sim_cli::actual("terrain_walk","tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals");
 }
}
''')
        if empty:
            (package/'examples/local_robot_foundations.rs').write_text('fn main(){}\n')
        (package/'tests/cli.rs').write_text('#[test] fn regular(){assert_eq!(std::env::var("CARGO_BIN_EXE_gz-sim-cli").unwrap(),env!("CARGO_BIN_EXE_gz-sim-cli"));gz_sim_cli::actual("regular","only");}\n')
        output=root/'profile';output.mkdir();(output/'raw').mkdir();private=root/'private';private.mkdir(mode=0o700)
        markers=root/'markers';markers.mkdir();(markers/'active').write_text('0');(markers/'peak').write_text('0')
        target=root/'target';target.mkdir()
        env={k:v for k,v in os.environ.items()if k not in(verify.CLI_CONTEXT_ENV,'RUSTC_WORKSPACE_WRAPPER')}
        env.update(CARGO_TARGET_DIR=str(target),RUSTC_WRAPPER='',RUSTFLAGS='-C instrument-coverage',RUSTUP_TOOLCHAIN='1.97.1',
            LLVM_PROFILE_FILE=str(output/'raw/run-%p-%m.profraw'),TMPDIR=str(private),MARKERS=str(markers),
            FAIL_CASE='terrain_walk.b'if failing else'',MATRIX='1'if matrix else'0',RUST_TEST_THREADS='99',GZ_COVERAGE_CASE_WORKERS='99',
            GZ_VERIFY_DEADLINE=str(min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf')),time.monotonic()+90)))
        if continuous:
            env['RUSTFLAGS'] += ' -C llvm-args=-runtime-counter-relocation'
        runner=output/'coverage-test-runner'
        subprocess.run(['rustc','--edition=2024','-Dwarnings',str(ROOT/'scripts/coverage-test-runner.rs'),'-o',str(runner)],check=True,env=env,timeout=20)
        host=next(line[6:]for line in subprocess.check_output(['rustc','-vV'],text=True,env=env,timeout=10).splitlines()if line.startswith('host: '))
        command=['cargo','test','--offline','-p','gz-sim-cli',*sum((['--example',n]for n in names),[]),'--test','cli',
            '--message-format=json','--config',f'target.{host}.runner='+json.dumps([str(runner)])]
        built=subprocess.run([*command,'--no-run'],cwd=root,env=env,capture_output=True,text=True,check=True,timeout=45)
        (output/'headless-build.stdout').write_text(built.stdout)
        rows=verify.cargo_build_rows(built.stdout);roots=sorted(r['executable']for r in rows if r['profile']['test']and r.get('executable'))
        peer,=[r['executable']for r in rows if r['target']['kind']==['bin']and r['profile']['test']is False]
        return root,package,output,private,markers,env,runner,rows,dict(name='cli',command=command,test_executables=roots),peer

    def test_four_cpu_exact_cases_reclaim_shared_slots_without_nested_workers_or_losing_results(self):
        for failing in (False,True):
            with self.subTest(failing=failing):
                root,package,output,private,markers,env,runner,rows,item,peer=self.shared_case_fixture(failing=failing)
                def runtime():return verify.prepared_cli_execution(item,rows,output,env,runner,[item],output/'plan.json')
                peer_job=dict(command=[peer],cwd=package,env=dict(env,RUST_TEST_THREADS='1',LLVM_PROFILE_FILE=str(output/'raw/peer-%p-%m.profraw')),
                              directory=output,label='independent-peer')
                with patch.object(verify,'ROOT',root),patch.dict(os.environ,{'TMPDIR':str(private)}), \
                        patch.object(verify.os,'cpu_count',return_value=4),patch.object(verify.os,'sched_getaffinity',return_value=set(range(4))):
                    result,other=verify.profile_process.run_many([runtime,peer_job],workers=2)
                self.assertEqual(result.returncode==0,not failing,result.stderr);self.assertEqual(other.returncode,0,other.stderr)
                self.assertEqual((item['binary_workers'],item['case_workers_per_binary']),(4,1))
                self.assertEqual(item['case_execution_policy'],'shared-command-budget')
                self.assertEqual(len(item['case_discovery']),3);self.assertEqual(len(item['executions']),10)
                self.assertEqual((markers/'active').read_text(),'0');self.assertEqual((markers/'peak').read_text(),'4')
                actual={p.name:p.read_text()for p in markers.iterdir()if p.name not in('active','peak')}
                self.assertEqual(set(actual),{n+'.'+case for n in verify.CLI_CASE_FAMILIES for case in('a','b')}|{'peer.only','regular.only'})
                self.assertEqual(len(set(actual.values())),8,'actual cases and sibling must each own one process')
                self.assertEqual(sum(row['returncode']!=0 for row in item['executions']),int(failing))
                self.assertEqual(result.stdout,''.join((output/r['stdout']).read_text()for r in item['executions']))
                for row in item['executions']:
                    self.assertEqual(row['cwd'],str(package));self.assertEqual(row['environment_overrides']['RUST_TEST_THREADS'],'1')
                    self.assertEqual(row['executable_sha256_before'],row['executable_sha256_after'])
                    self.assertTrue(any((output/'raw').glob(row['raw_prefix']+'*.profraw')))
                    if 'logical_case'in row:
                        case=row['logical_case'];proof=item['case_discovery'][row['executable']]
                        self.assertEqual(row['argv'],[row['executable'],'--exact',case['name'],'--test-threads=1'])
                        self.assertEqual(case['ignored'],case['name']in proof['ignored']);self.assertEqual(case['total_cases'],3)
                        self.assertEqual(proof['cases'],['a','b','c_ignored']);self.assertEqual(proof['ignored'],['c_ignored'])
                self.assertEqual(list(private.iterdir()),[])

    def test_shared_exact_case_guards_preserve_family_identity_ignore_policy_and_one_case_summary(self):
        good='test selected ... ok\ntest result: ok. 1 passed; 0 failed; 0 ignored; 0 measured; 2 filtered out; finished in 0.01s\n'
        card=dict(name='selected',ignored=False,total_cases=3)
        verify.check_cli_case_result(subprocess.CompletedProcess([],0,good,''),card)
        ignored=good.replace('... ok','... ignored, retained').replace('1 passed','0 passed').replace('0 ignored','1 ignored')
        verify.check_cli_case_result(subprocess.CompletedProcess([],0,ignored,''),dict(card,ignored=True))
        for wrong in (good.replace('selected','foreign'),good.replace('2 filtered out','0 filtered out'),good+good,ignored):
            with self.subTest(wrong=wrong),self.assertRaisesRegex(ValueError,'exact case'):
                verify.check_cli_case_result(subprocess.CompletedProcess([],0,wrong,''),card)
        self.assertEqual(verify.cli_case_order(['a',verify.CLI_FIRST_CASE,'z']),[verify.CLI_FIRST_CASE,'a','z'])
        tail=[
            'sheet_setdown::tests::the_same_receiver_can_drop_before_or_after_the_fingers_unload',
            'sheet_setdown::edge::tests::an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls',
            'sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks',
            'sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks',
            'carry::tests::convergence_tests::a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset',
            'payload::tests::light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports',
            'tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals']
        original=['a',tail[2],verify.CLI_FIRST_CASE,'b',tail[0],tail[4],tail[3],tail[1],tail[5],tail[6],'z']
        self.assertEqual(verify.cli_case_order(original),[verify.CLI_FIRST_CASE,*tail,'a','b','z'])
        self.assertEqual(original,['a',tail[2],verify.CLI_FIRST_CASE,'b',tail[0],tail[4],tail[3],tail[1],tail[5],tail[6],'z'])
        self.assertEqual(verify.cli_case_order(['a',tail[2],'b',tail[0]]),[tail[0],tail[2],'a','b'])
        self.assertEqual(verify.cli_case_order(['a','b']),['a','b'])
        with tempfile.TemporaryDirectory()as tmp:
            root=Path(tmp).resolve();source=root/'crates/gz-sim-cli/examples/terrain_walk.rs';source.parent.mkdir(parents=True);source.write_text('// Source\n')
            exe=root/'target/debug/examples/terrain_walk-0123456789abcdef';exe.parent.mkdir(parents=True);exe.write_bytes(b'ELF')
            row=dict(target=dict(name='terrain_walk',kind=['example'],src_path=str(source)))
            with patch.object(verify,'ROOT',root):
                self.assertTrue(verify.cli_case_family(str(exe),row,root/'target'))
                for defect in ('hash','directory','source'):
                    other=str(exe)if defect=='source'else str(exe).replace('0123456789abcdef','foreign')if defect=='hash'else str(exe).replace('/debug/examples/','/debug/deps/')
                    record=json.loads(json.dumps(row))
                    if defect=='source':record['target']['src_path']=str(root/'foreign.rs')
                    with self.subTest(defect=defect),self.assertRaisesRegex(ValueError,'canonical Cargo target'):
                        verify.cli_case_family(other,record,root/'target')
                row['target']['kind']=['test'];self.assertFalse(verify.cli_case_family(str(exe),row,root/'target'))


    def test_shared_exact_case_zero_real_harness_refuses_before_any_body(self):
        root,package,output,private,markers,env,runner,rows,item,_=self.shared_case_fixture(empty=True)
        with patch.object(verify,'ROOT',root),patch.dict(os.environ,{'TMPDIR':str(private)}), \
                patch.object(verify.os,'cpu_count',return_value=4),patch.object(verify.os,'sched_getaffinity',return_value=set(range(4))):
            with self.assertRaisesRegex(ValueError,'case roster is empty'):
                verify.prepared_cli_execution(item,rows,output,env,runner,[item],output/'plan.json')
        self.assertEqual({p.name for p in markers.iterdir()},{'active','peak'})
        self.assertEqual((markers/'active').read_text(),'0');self.assertEqual((markers/'peak').read_text(),'0')
        self.assertEqual(list(private.iterdir()),[])
        self.assertTrue(list(output.glob('tests-cli-cases-*-all.stdout')))


    def test_native_four_shard_case_and_module_unions_keep_every_original_process_counter_and_ignored_case(self):
        for family in ('cases','modules'):
            with self.subTest(family=family):
                if family=='cases':
                    root,package,output,private,markers,env,runner,rows,initial,_=self.shared_case_fixture(matrix=True, continuous=True)
                else:
                    root,package,output,private,markers,env,runner,rows,initial,_,_=self.scene_suite_fixture(continuous=True)
                retained=[];plans=[];runner_bytes=runner.read_bytes();group=initial['name']
                build_bytes=(output/'headless-build.stdout').read_bytes()
                env['LLVM_PROFILE_FILE']=str(output/'raw/%p-%m%c.profraw')
                # These tiny native fixtures must exercise every producer. Give
                # each real unit a synthetic cost exceeding the auxiliary reserve;
                # the scheduler and all execution/join checks remain real.
                with patch.object(verify,'ROOT',root),patch.dict(os.environ,{'TMPDIR':str(private)}), \
                        patch.object(verify, 'execution_unit_cost', return_value=100000), \
                        patch.object(verify.os,'cpu_count',return_value=4),patch.object(verify.os,'sched_getaffinity',return_value=set(range(4))):
                    for shard in range(4):
                        if shard:
                            output.mkdir();(output/'raw').mkdir();runner.write_bytes(runner_bytes);runner.chmod(0o700)
                            (output/'headless-build.stdout').write_bytes(build_bytes)
                        item=dict(name=group,command=initial['command'],test_executables=initial['test_executables'])
                        with patch.object(verify,'ACTIVE_CI_SHARD',(shard,4)):
                            result=verify.prepared_cli_execution(item,rows,output,env,runner,[item],output/'headless-test-groups.json')
                        self.assertEqual(result.returncode,0,result.stderr)
                        self.assertTrue(item['executions'], 'all four native fixture shards must execute real units')
                        self.assertEqual({r['unit_id']for r in item['executions']},{u['id']for u in item['unit_roster']if u['owner']==shard})
                        self.assertTrue(all(r['returncode']==0 and r['shard_owner']==shard for r in item['executions']))
                        for row in item['executions']:
                            self.assertTrue(any((output/'raw').glob(row['raw_prefix']+'*.profraw')))
                        archive=root/f'retained-{shard}';output.rename(archive);retained.append(archive);plans.append(item)
                    for plan in plans[1:]:
                        self.assertEqual(plans[0]['unit_roster'], plan['unit_roster'])
                    # Equal synthetic costs give logical owners 1,2,3,0 in
                    # ID order. This oracle does not call the producer's helper.
                    owner_cycle = (1,2,3,0) if group == 'cli' else (2,3,1,0)
                    expected_owners = {unit['id']:owner_cycle[index % 4]
                        for index,unit in enumerate(sorted(plans[0]['unit_roster'], key=lambda unit:unit['id']))}
                    self.assertEqual({unit['id']:unit['owner'] for unit in plans[0]['unit_roster']}, expected_owners)
                    observed = set()
                    for plan in plans:
                        selected_ids = {r['unit_id'] for r in plan['executions']}
                        self.assertFalse(observed & selected_ids)
                        observed |= selected_ids
                    self.assertEqual(observed, {u['id'] for u in plans[0]['unit_roster']})
                    if family=='cases':
                        selected=[r for plan in plans for r in plan['executions']if 'logical_case'in r]
                        self.assertEqual(len(selected),20);self.assertEqual(sum(r['logical_case']['ignored']for r in selected),4)
                        self.assertEqual(len({r['executable']for r in selected}),4)
                        for family_name,priority in [('local_robot_foundations',[verify.CLI_FIRST_CASE,
                            'sheet_setdown::tests::the_same_receiver_can_drop_before_or_after_the_fingers_unload',
                            'sheet_setdown::edge::tests::an_overhang_releases_onto_the_table_and_an_unbalanced_one_falls',
                            'sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks',
                            'sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks']),
                            ('terrain_walk',['tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals']),
                            ('serial_transfer',[
                            'carry::tests::convergence_tests::a_finer_heldout_route_lands_after_slip_and_rejects_overload_on_reset',
                            'payload::tests::light_payload_shelf_keeps_its_grasp_on_shared_and_missed_supports'])]:
                            artifact=next(r for r in rows if r['target']['name']==family_name and r['profile']['test'])
                            listing=plans[0]['case_discovery'][artifact['executable']]['cases']
                            expected=verify.cli_case_order(listing)
                            self.assertEqual(len(expected),len(priority)+3)
                            self.assertEqual(expected[:len(priority)],priority)
                            original_units={name:verify.execution_unit('cli',artifact,case=name)for name in listing}
                            actual_units=[u for u in plans[0]['unit_roster']if u['executable']==artifact['executable']]
                            owners={u['logical_case']['name']:u['owner']for u in actual_units}
                            self.assertEqual([u['logical_case']['name']for u in actual_units],expected)
                            for unit in actual_units:
                                name=unit['logical_case']['name']
                                self.assertEqual({k:unit[k]for k in original_units[name]},original_units[name])
                            for plan in plans:
                                physical=[r for r in plan['executions']if r['executable']==artifact['executable']]
                                self.assertEqual([r['logical_case']['name']for r in physical],
                                    [name for name in expected if owners[name]==plan['ci_shard']['index']])
                        actual={p.name:p.read_text()for p in markers.iterdir()if p.name not in('active','peak')}
                        self.assertEqual(len(actual),17);self.assertEqual(len(set(actual.values())),17)
                    else:
                        self.assertEqual(len(observed),16)
                        self.assertEqual(len({p.read_text()for p in markers.iterdir()}),16)
                    output.mkdir()
                    hashes=[{r['executable']:r['executable_sha256_before']for r in plan['executions']}for plan in plans]
                    expected=[(group,[],initial['test_executables'])]
                    with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected):
                        joined=verify.ci_join_execution_groups('headless',retained,output,hashes)
                    self.assertEqual(len(joined[0]['executions']),len(observed))
                    self.assertEqual((output/f'tests-{group}.stdout').read_bytes(),b''.join((output/r['stdout']).read_bytes()for r in joined[0]['executions']))
                    originals=[(path/'headless-test-groups.json').read_bytes()for path in retained]
                    if group == 'primary':
                        # Even unanimous producer metadata cannot restore the old
                        # logical labels: finalization reconstructs ownership from
                        # Source, not a consensus of the four supplied rosters.
                        for path, original in zip(retained, originals):
                            altered = json.loads(original)
                            for unit in altered[0]['unit_roster']:
                                unit['owner'] = (0,3,1,2)[unit['owner']]
                            (path/'headless-test-groups.json').write_text(json.dumps(altered))
                        rejected = root/'unanimous-unstaggered-roster'; rejected.mkdir()
                        with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected),self.assertRaises(ValueError):
                            verify.ci_join_execution_groups('headless',retained,rejected,hashes)
                        for path, original in zip(retained, originals):
                            (path/'headless-test-groups.json').write_bytes(original)
                    varied = json.loads(originals[3])
                    varied_hashes = [dict(card) for card in hashes]
                    for entry in varied[0]['executions']:
                        entry['executable_sha256_before'] = 'f'*64
                        entry['executable_sha256_after'] = 'f'*64
                        varied_hashes[3][entry['executable']] = 'f'*64
                    (retained[3]/'headless-test-groups.json').write_text(json.dumps(varied))
                    varied_output=root/'distinct-physical-copies';varied_output.mkdir()
                    with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected):
                        varied_join=verify.ci_join_execution_groups('headless',retained,varied_output,varied_hashes)
                    self.assertTrue(all(entry['executable_sha256_after']=='f'*64 for entry in varied_join[0]['executions'] if entry['source_shard']==3))
                    wrong_output=root/'wrong-owner-digest';wrong_output.mkdir()
                    with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected),self.assertRaisesRegex(ValueError,'unit context'):
                        verify.ci_join_execution_groups('headless',retained,wrong_output,hashes)
                    (retained[3]/'headless-test-groups.json').write_bytes(originals[3])
                    # A refreshed shard retains its real new runner/RAW namespace;
                    # joining must not silently relabel it as the old leader run.
                    refreshed=json.loads(originals[3]); row=refreshed[0]
                    new_runner=root/'artifacts/coverage/profiles-ci-99-1/headless/coverage-test-runner'
                    row['runner']['path']=str(new_runner)
                    for execution in row['executions']:
                        execution['command']=[str(new_runner),*execution['argv']]
                        execution['environment_overrides']['LLVM_PROFILE_FILE']=str(new_runner.parent/'raw'/
                            (execution['raw_prefix']+'%p-%m%c.profraw'))
                    (retained[3]/'headless-test-groups.json').write_text(json.dumps(refreshed))
                    mixed=root/'mixed-origin';mixed.mkdir()
                    with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected):
                        union=verify.ci_join_execution_groups('headless',retained,mixed,hashes)
                    self.assertTrue(all(entry['command'][0]==str(new_runner) for entry in union[0]['executions'] if entry['source_shard']==3))
                    row['executions'][0]['command'][0]=plans[0]['runner']['path']
                    (retained[3]/'headless-test-groups.json').write_text(json.dumps(refreshed))
                    rejected_mixed=root/'relabelled-origin';rejected_mixed.mkdir()
                    with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected),self.assertRaises(ValueError):
                        verify.ci_join_execution_groups('headless',retained,rejected_mixed,hashes)
                    (retained[3]/'headless-test-groups.json').write_bytes(originals[3])
                    # Every producer participates in refusal checks; later shards
                    # cannot hide changed contexts, Cargo graphs or omitted units.
                    for shard in range(4):
                        for defect in ('missing','duplicate','owner','bool_owner','context','raw_prefix','environment','channel','ignored','roster','count'):
                            altered=json.loads(originals[shard]);row=altered[0]
                            if defect=='missing':row['executions'].pop()
                            elif defect=='duplicate':row['executions'].append(row['executions'][0])
                            elif defect=='owner':row['executions'][0]['shard_owner']=(shard+1)%4
                            elif defect=='bool_owner':row['executions'][0]['shard_owner']=bool(shard)
                            elif defect=='context':row['context_roster'][next(iter(row['context_roster']))]['cwd']=str(root)
                            elif defect=='raw_prefix':row['executions'][0]['raw_prefix']='foreign-'
                            elif defect=='environment':row['executions'][0]['environment_overrides']['RUST_TEST_THREADS']='2'
                            elif defect=='channel':row['executions'][0]['stdout_sha256']='0'*64
                            elif defect=='ignored':row['unit_roster'][0]['owner']=bool(row['unit_roster'][0]['owner'])
                            elif defect=='count':row['ci_shard']['count']=2
                            else:row['unit_roster'].pop()
                            (retained[shard]/'headless-test-groups.json').write_text(json.dumps(altered))
                            rejected=root/f'rejected-{shard}-{defect}';rejected.mkdir()
                            with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected),self.subTest(shard=shard,defect=defect),self.assertRaises((ValueError,KeyError)):
                                verify.ci_join_execution_groups('headless',retained,rejected,hashes)
                            (retained[shard]/'headless-test-groups.json').write_bytes(originals[shard])
                        build_path=retained[shard]/'headless-build.stdout'; original_build=build_path.read_bytes()
                        build_path.write_bytes(original_build + original_build)
                        rejected=root/f'rejected-build-{shard}';rejected.mkdir()
                        with patch.object(verify,'HEADLESS_TEST_GROUPS',(group,)),patch.object(verify,'headless_test_groups',return_value=expected),self.assertRaisesRegex(ValueError,'Cargo/group graphs'):
                            verify.ci_join_execution_groups('headless',retained,rejected,hashes)
                        build_path.write_bytes(original_build)
                    for defect, inputs in [('missing-fourth',retained[:3]),('duplicate-input',retained[:3]+[retained[0]]),('extra-input',retained+[retained[0]])]:
                        rejected=root/defect;rejected.mkdir()
                        with self.subTest(defect=defect),self.assertRaisesRegex(ValueError,'four distinct'):
                            verify.ci_join_execution_groups('headless',inputs,rejected,hashes)
                self.assertEqual(list(private.iterdir()),[])

    def test_finalizer_reconstructs_fixed_group_owners_from_source_without_supplied_roster(self):
        with tempfile.TemporaryDirectory(prefix="group ownership Source ") as temporary:
            root = Path(temporary).resolve()
            package = root/'crates/gz-sim-scene'
            (package/'examples').mkdir(parents=True)
            (package/'Cargo.toml').write_text('[package]\nname="gz-sim-scene"\nversion="2.0.0"\n')
            prepared = []
            for index in range(8):
                source = package/'examples'/f'fixture_{index}.rs'
                source.write_text(f'fn main() {{ println!("{index}"); }}\n')
                prepared.append(dict(executable=str(root/f'fixture-{index}'), profile=dict(test=True),
                    manifest_path=str(package/'Cargo.toml'),
                    package_id='path+'+package.as_uri()+'#gz-sim-scene@2.0.0', features=[],
                    target=dict(src_path=str(source), name=f'fixture_{index}', kind=['example'])))
            for group, cycle in (('cli',(1,2,3,0)), ('primary',(2,3,1,0)), ('scene',(3,1,2,0))):
                with self.subTest(group=group), patch.object(verify,'ROOT',root), \
                        patch.object(verify,'execution_unit_cost',return_value=100000):
                    context = dict(name=group, test_executables=[row['executable'] for row in prepared])
                    roots, roster = verify.ci_expected_units(context, prepared, root)
                    expected = {unit['id']:cycle[index % 4]
                        for index,unit in enumerate(sorted(roster, key=lambda unit:unit['id']))}
                    self.assertEqual({unit['id']:unit['owner'] for unit in roster}, expected)
                    self.assertEqual(set(roots), set(context['test_executables']))
                    self.assertEqual({unit['executable'] for unit in roster}, set(roots))
                    self.assertEqual(len(roster), 8)
                    self.assertEqual([unit['index'] for unit in roster], list(range(8)))
                    self.assertEqual({unit['owner'] for unit in roster}, {0,1,2,3})
                    # Reordering Cargo events does not change the reconstruction.
                    self.assertEqual(verify.ci_expected_units(context, list(reversed(prepared)), root)[1], roster)
                    # Supplied owner fields are not inputs to the Source oracle.
                    context['unit_roster'] = [dict(unit, owner=(unit['owner']+1)%4) for unit in roster]
                    self.assertEqual(verify.ci_expected_units(context, prepared, root)[1], roster)

    def test_execution_unit_identity_is_stable_before_complete_roster_assignment(self):
        with tempfile.TemporaryDirectory(prefix="unit identity policy ") as temporary:
            root=Path(temporary).resolve(); manifest=root/"Cargo.toml"; source=root/"case.rs"
            manifest.write_text('[package]\nname="unit-policy"\nversion="1.0.0"\n')
            source.write_text('#[test] fn actual() {}\n')
            with patch.object(verify,"ROOT",root):
                for group in ("cli", "primary", "scene"):
                    artifact=dict(manifest_path=str(manifest),package_id="path+"+root.as_uri()+"#unit-policy@1.0.0",
                        target=dict(src_path=str(source),name="actual",kind=["test"]),features=[])
                    unit=verify.execution_unit(group,artifact)
                    self.assertEqual(set(unit), {"id", "identity", "source_sha256"})
                    self.assertEqual(unit,verify.execution_unit(group,artifact))
                    encoded=json.dumps(unit["identity"],sort_keys=True,separators=(",",":")).encode()
                    self.assertEqual(unit["id"],hashlib.sha256(encoded).hexdigest())
                    self.assertEqual(unit["source_sha256"],hashlib.sha256(source.read_bytes()).hexdigest())

    def test_expensive_case_identity_hashes_remain_exact_and_have_no_early_owner(self):
        cases = {
            'local_robot_foundations': (
                'sheet_setdown::impact_clock::tests::fine_material_on_an_underresolved_rigid_pickup_does_not_emit_a_comparison',
                'sheet_setdown::edge::tests::resettable_native_recordings_compare_only_at_compatible_public_ticks',
                'sheet_setdown::edge::margin_tests::a_public_receiver_wrench_accepts_the_stable_overhang_only_after_twenty_loaded_ticks'),
            'terrain_walk': ('tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals',),
        }
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary).resolve()
            package = root/'crates/gz-sim-cli'; (package/'examples').mkdir(parents=True)
            for path in (package/'Cargo.toml', root/'Cargo.toml', root/'foreign.rs'):
                path.write_text('fixture')
            with patch.object(verify, 'ROOT', root):
                for target, names in cases.items():
                    source = package/'examples'/f'{target}.rs'; source.write_text('fixture')
                    for case in names:
                        for defect in (None, 'manifest', 'source', 'target', 'kind', 'group', 'module', 'case'):
                            artifact = dict(manifest_path=str(package/'Cargo.toml'), features=[],
                                target=dict(src_path=str(source), name=target, kind=['example']))
                            group='cli'; module=None; selected=case
                            if defect=='manifest': artifact['manifest_path']=str(root/'Cargo.toml')
                            if defect=='source': artifact['target']['src_path']=str(root/'foreign.rs')
                            if defect=='target': artifact['target']['name']='foreign'
                            if defect=='kind': artifact['target']['kind']=['test']
                            if defect=='group': group='primary'
                            if defect=='module': module='foreign'
                            if defect=='case': selected='foreign::'+case
                            artifact['package_id']=f'path+{root.as_uri()}#fixture@1.0.0'
                            unit=verify.execution_unit(group, artifact, module, selected)
                            with self.subTest(target=target, case=case, defect=defect):
                                self.assertNotIn('owner',unit)
                                encoded=json.dumps(unit['identity'],sort_keys=True,separators=(',',':')).encode()
                                self.assertEqual(unit['id'],hashlib.sha256(encoded).hexdigest())

    def test_ci_unit_partition_rejects_ambient_activation_boolean_parameters_and_wrong_cohort(self):
        with patch.object(verify,'ACTIVE_CI_SHARD',None),patch.dict(os.environ,{'GZ_VERIFY_CI_SHARD_INDEX':'1','GZ_VERIFY_CI_SHARD_COUNT':'4'}):
            self.assertIsNone(verify.ci_execution_shard())
        for value in ((True,4),(0,True),(0,2),(0,3),(-1,4),(4,4)):
            with patch.object(verify,'ACTIVE_CI_SHARD',value),self.assertRaisesRegex(ValueError,'execution shard'):
                verify.ci_execution_shard()
        with patch.object(verify,'ci_source_identity',return_value={'commit':'current'}), \
                patch.object(verify,'production_sources',return_value={}),patch.object(verify,'profile_plan',return_value={}), \
                patch.object(verify,'load_profile_contract'):
            with self.assertRaisesRegex(ValueError,'cohort'):
                verify.aggregate_ci_execution_shards('profiles-ci-1-1',Path('/unused'),
                    {'source_sha':'current','cohort':'core','index_sha256':{'renderer':{'0':'a','1':'b'}}},renderer_companion=True)

    def test_native_object_transport_rejects_unsafe_or_missing_members_and_strict_union_still_refuses_gaps(self):
        import io
        import tarfile
        import time
        root, output, private, markers, env, runner, rows, item = self.fixture(uncovered=True)
        deadline = min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')), time.monotonic() + 90)
        env['GZ_VERIFY_DEADLINE'] = str(deadline)
        original_run = verify.profile_process.run
        def fixture_process(command, **kwargs):
            # Tiny real zstd fault fixtures need no five-second TERM grace;
            # retain the actual owner, original deadline, TERM/KILL and reap.
            if kwargs.get('label') == 'object-expand': kwargs['termination_grace'] = .1
            return original_run(command, **kwargs)
        with patch.object(verify, 'ROOT', root), patch.dict(os.environ, env, clear=True), \
                patch.object(verify.profile_process, 'run', side_effect=fixture_process):
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output/'headless-test-groups.json')
            self.assertEqual(result.returncode, 0, result.stderr)
            artifacts = list({row['executable']: row for row in rows if row.get('executable')}.values())
            cards = [verify.shard_object_card(row['executable']) for row in artifacts]
            before = {card['path']: card['sha256'] for card in cards}
            payload = {'object_bundle': verify.bundle_shard_objects(output, cards)}
            with verify.ci_object_directory('gz-ci-objects-') as work:
                mapping = verify.ci_unpack_objects(output, payload, work)
                self.assertEqual(set(mapping), set(before))
                self.assertTrue(all(path.stat().st_mode & 0o777 == 0o500 for path in mapping.values()))
                self.assertEqual({name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in mapping.items()}, before)
                sysroot = Path(subprocess.check_output(['rustc', '--print', 'sysroot'], env=env, text=True, timeout=10).strip())
                version = subprocess.check_output(['rustc', '-vV'], env=env, text=True, timeout=10)
                host = next(line[6:] for line in version.splitlines() if line.startswith('host: '))
                source = root/'crates/gz-sim-cli/src/lib.rs'
                with self.assertRaisesRegex(ValueError, 'must exceed 95%'):
                    verify.finish_profile_coverage('headless', {'gz-sim-cli': {source}}, item['command'], output,
                        {}, sysroot/'lib/rustlib'/host/'bin', version, list(before), artifacts,
                        {}, None, {str(source.relative_to(root)): hashlib.sha256(source.read_bytes()).hexdigest()},
                        None, None, None, None, None, None, None, coverage_objects=mapping)
                self.assertTrue((output/'merged.profdata').stat().st_size)
                self.assertTrue((output/'coverage.json').is_file())
                self.assertFalse((output/'evidence.json').exists())
                self.assertFalse((output/'summary.json').exists())
            self.assertEqual({name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in before}, before)
            first = payload['object_bundle']['objects'][0]
            for defect in ('digest', 'missing', 'traversal', 'symlink', 'member_hash'):
                with self.subTest(defect=defect):
                    directory = root/('bad-transport-'+defect); directory.mkdir()
                    modified = json.loads(json.dumps(payload))
                    archive = directory/'objects.tar.zst'
                    if defect == 'digest':
                        shutil.copyfile(output/'objects.tar.zst', archive)
                        modified['object_bundle']['sha256'] = '0'*64
                    else:
                        plain = directory/'members.tar'
                        with tarfile.open(plain, 'w', format=tarfile.PAX_FORMAT) as stream:
                            if defect != 'missing':
                                member = tarfile.TarInfo('../outside' if defect == 'traversal' else first['member'])
                                member.mode = 0o500
                                if defect == 'symlink':
                                    member.type = tarfile.SYMTYPE; member.linkname = first['path']; stream.addfile(member)
                                else:
                                    body = Path(first['path']).read_bytes()
                                    if defect == 'member_hash': body = b'\x7fELF' + b'x'*(len(body)-4)
                                    member.size = len(body); stream.addfile(member, io.BytesIO(body))
                        with archive.open('xb') as compressed:
                            subprocess.run(['zstd', '-1', '-T1', '-c', str(plain)], stdout=compressed,
                                env=env, check=True, timeout=max(.1, min(10, deadline-time.monotonic()-10)))
                        modified['object_bundle'].update(bytes=archive.stat().st_size,
                            sha256=hashlib.sha256(archive.read_bytes()).hexdigest())
                    with verify.ci_object_directory('gz-ci-objects-') as work, self.assertRaises(ValueError):
                        verify.ci_unpack_objects(directory, modified, work)
                    self.assertFalse((root/'outside').exists())
            self.assertEqual({name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in before}, before)

    def test_progress_snapshot_survives_a_sibling_mutating_during_serialization_and_keeps_actual_outcomes(self):
        import sys
        import threading
        import time
        root, output, private, markers, env, runner, rows, item = self.fixture()
        deadline = min(float(os.environ.get('GZ_VERIFY_DEADLINE', 'inf')), time.monotonic()+20)
        env['GZ_VERIFY_DEADLINE'] = str(deadline)
        peer = {'name': 'peer', 'executions': []}
        plan = [item, peer]; path = output/'headless-test-groups.json'
        verify.write_test_group_plan(path, plan, item=peer)
        serializing = threading.Event(); mutated = threading.Event(); snapshots = []
        original_dumps = json.dumps

        def timeout():
            remaining = deadline-time.monotonic()
            self.assertGreater(remaining, 0, 'original concurrent snapshot deadline expired')
            return remaining

        def encode(value, *args, **kwargs):
            if (value is plan and not serializing.is_set()
                    and any(row.get('returncode') == 0 for row in value[0].get('executions', []))):
                # Retain a live dictionary iterator exactly where JSON's encoder
                # iterates it. A sibling must be able to mutate its PRIVATE item
                # now, while its published dictionary remains unchanged.
                iterator = iter(value[1]); next(iterator)
                serializing.set()
                self.assertTrue(mutated.wait(timeout()))
                list(iterator)
                snapshots.append(original_dumps(value, *args, **kwargs))
            return original_dumps(value, *args, **kwargs)

        def complete_peer():
            try:
                self.assertTrue(serializing.wait(timeout()))
                result = verify.profile_process.run([sys.executable, '-c', 'print("actual peer completion")'],
                    cwd=root, env=env, directory=output, label='concurrent-peer', timeout=min(5, timeout()))
                result.check_returncode()
                peer['discovery_after_child'] = {'completed': True}
                peer['executions'].append(dict(returncode=result.returncode, stdout=result.stdout))
                mutated.set()
                verify.write_test_group_plan(path, plan, item=peer)
                return result
            finally:
                mutated.set()

        def complete_primary():
            try:
                return verify.prepared_cli_execution(item, rows, output, env, runner, plan, path)
            finally:
                serializing.set()

        with patch.object(verify, 'ROOT', root), patch.dict(os.environ, {
                'TMPDIR': str(private), 'GZ_VERIFY_DEADLINE': str(deadline)}), \
                patch.object(verify.json, 'dumps', side_effect=encode):
            # The main owner installs signals and propagates its original
            # cancellation/deadline context into both actual subprocess jobs.
            result, peer_result = verify.profile_process.run_many([complete_primary, complete_peer], workers=2)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(peer_result.returncode, 0, peer_result.stderr)
        self.assertEqual(len(snapshots), 1)
        self.assertNotIn('discovery_after_child', json.loads(snapshots[0])[1])
        retained = json.loads(path.read_text())
        self.assertEqual(retained[0], item)
        self.assertEqual(len(retained[0]['executions']), 3)
        self.assertTrue(all(row['returncode'] == 0 for row in retained[0]['executions']))
        self.assertEqual(retained[1], peer)
        self.assertEqual(retained[1]['executions'], [{'returncode': 0, 'stdout': 'actual peer completion\n'}])
        self.assertTrue(retained[1]['discovery_after_child']['completed'])
        self.assertEqual({path.name for path in markers.iterdir()}, {'serial_transfer', 'quick', 'cli'})
        self.assertEqual(list(private.iterdir()), [])
