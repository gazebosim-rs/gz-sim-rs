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
    def fixture(self, failing=False, *, priority=False, primary=False, wide=False):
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
        with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(root)}):
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "headless-test-groups.json")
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
        with patch.object(verify, "ROOT", root), patch.dict(os.environ, {"TMPDIR": str(root)}):
            result = verify.prepared_cli_execution(item, rows, output, env, runner, [item], output / "plan.json")
        self.assertEqual(result.returncode, 0, result.stderr)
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

    def scene_suite_fixture(self, *, failing=False, empty=False):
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
        runner=output/'coverage-test-runner'
        subprocess.run(['rustc','--edition=2024','-Dwarnings',str(ROOT/'scripts/coverage-test-runner.rs'),'-o',str(runner)],
            check=True,env=env,timeout=20)
        host=next(line[6:] for line in subprocess.check_output(['rustc','-vV'],text=True,env=env,timeout=10).splitlines() if line.startswith('host: '))
        command=['cargo','test','--offline','-p','gz-sim-scene',*sum((['--test',name] for name in data['suites']),[]),
            '--message-format=json','--config',f'target.{host}.runner='+json.dumps([str(runner)])]
        prepared=subprocess.run([*command,'--no-run'],cwd=root,env=env,capture_output=True,text=True,check=True,timeout=45)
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
