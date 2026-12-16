# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Exercise the coverage Cargo runner with real libtest executables."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


def runner_environment():
    # These controls intentionally exercise legacy direct callers unless a test
    # explicitly supplies the new independent case-process request.
    return {key: value for key, value in os.environ.items() if key not in ("GZ_COVERAGE_CASE_WORKERS", "GZ_COVERAGE_CONTEXT_DIR")}


class CoverageTestRunner(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = tempfile.TemporaryDirectory(prefix="robot coverage ")
        cls.addClassCleanup(scratch.cleanup)
        cls.root = Path(scratch.name)
        cls.runner = cls.root / "coverage-test-runner"
        cls.target = cls.root / "target"
        cls.binary = cls.target / "debug/examples/local_robot_foundations-0123456789abcdef"
        cls.binary.parent.mkdir(parents=True)
        for source, flags, output in [
            (ROOT / "scripts/coverage-test-runner.rs", [], cls.runner),
            (ROOT / "tests/support/coverage_runner_fixture.rs", ["--test"], cls.binary),
        ]:
            subprocess.run(["rustc", "--edition=2024", "-Dwarnings", *flags, str(source),
                            "-o", str(output)], check=True)

    def run_fixture(self, *args, executable=None, failing=False, target=None, cwd=None, context=False,
                    extra_env=None, affinity=None):
        with tempfile.TemporaryDirectory(dir=self.root) as directory:
            result = subprocess.run([self.runner, executable or self.binary, *args], env={
                **runner_environment(), "CARGO_TARGET_DIR": str(target or self.target), "RUST_TEST_THREADS": "2",
                "GZ_RUNNER_FIXTURE_DIR": directory, "GZ_RUNNER_FIXTURE_FAIL": str(int(failing)),
                **({"GZ_RUNNER_FIXTURE_EXPECT_CWD": str(cwd),
                    "GZ_RUNNER_FIXTURE_CONTEXT": "caller-env"} if context else {}),
                **(extra_env or {}),
            }, cwd=cwd, capture_output=True, text=True,
                preexec_fn=(lambda: os.sched_setaffinity(0, affinity)) if affinity is not None else None)
            pids = {p.name: p.read_text() for p in Path(directory).iterdir()}
            return result, pids

    def test_isolates_each_default_case_and_keeps_ignored_body_dormant(self):
        result, pids = self.run_fixture()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(set(pids), {"first", "second"})
        self.assertEqual(len(set(pids.values())), 2)
        self.assertIn("1 ignored", result.stdout)

    def test_renderer_preserves_success_diagnostics_and_isolates_the_same_cases(self):
        result, pids = self.run_fixture("--nocapture")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(set(pids), {"first", "second"})
        self.assertEqual(len(set(pids.values())), 2)
        self.assertIn("first fixture diagnostic", result.stdout)
        self.assertIn("1 ignored", result.stdout)

    def test_failed_case_fails_suite_and_other_cases_still_run(self):
        result, pids = self.run_fixture(failing=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("second", result.stderr)
        self.assertEqual(set(pids), {"first", "second"})

    def test_user_selection_and_other_cargo_harnesses_pass_through(self):
        result, pids = self.run_fixture("--ignored")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(set(pids), {"dormant"})
        unrelated = self.binary.with_name("local_robot_foundations_helper-0123456789abcdef")
        shutil.copyfile(self.binary, unrelated)
        unrelated.chmod(0o755)
        result, pids = self.run_fixture(executable=unrelated)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(set(pids), {"first", "second"})
        self.assertEqual(len(set(pids.values())), 1)

    def test_native_cargo_uses_the_real_runner_for_its_hashed_example(self):
        package = self.root / "cargo fixture"
        source = package / "examples/local_robot_foundations.rs"
        source.parent.mkdir(parents=True)
        shutil.copyfile(ROOT / "tests/support/coverage_runner_fixture.rs", source)
        (package / "Cargo.toml").write_text(
            '[package]\nname="fixture"\nversion="0.1.0"\nedition="2024"\n')
        host = next(row[6:] for row in subprocess.check_output(["rustc", "-vV"], text=True)
                    .splitlines() if row.startswith("host: "))
        with tempfile.TemporaryDirectory(dir=self.root) as directory:
            result = subprocess.run([
                "cargo", "test", "--offline", "--all-targets", "--message-format=json",
                "--config", f"target.{host}.runner=" + json.dumps([str(self.runner)]),
            ], cwd=package, env={
                **runner_environment(), "CARGO_TARGET_DIR": str(package / "target"), "RUSTC_WRAPPER": "",
                "RUST_TEST_THREADS": "2", "GZ_RUNNER_FIXTURE_DIR": directory,
                "GZ_RUNNER_FIXTURE_FAIL": "0",
            }, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("3 exact libtest cases", result.stderr)
            self.assertEqual(len({p.read_text() for p in Path(directory).iterdir()}), 2)

    def test_invalid_or_empty_discovery_and_invalid_thread_count_fail_closed(self):
        target = self.root / "invalid-target"
        exe = target / "debug/examples" / self.binary.name
        exe.parent.mkdir(parents=True)
        fixture = self.root / "invalid_listing.rs"
        fixture.write_text("""
            fn main() {
                assert_eq!(std::env::args().nth(1).as_deref(), Some("--list"));
                match std::env::var("GZ_BAD_LIST").unwrap().as_str() {
                    "empty" => (),
                    "duplicate" => println!("a: test\\na: test"),
                    "noise" => println!("unknown descriptor"),
                    _ => std::process::exit(3),
                }
            }
        """)
        subprocess.run(["rustc", str(fixture), "-o", str(exe)], check=True)
        for mode, message in [
            ("empty", "has no tests"), ("duplicate", "duplicate test"),
            ("noise", "unexpected libtest listing"), ("nonzero", "listing"),
        ]:
            with self.subTest(mode=mode):
                result = subprocess.run([self.runner, exe], env={
                    **runner_environment(), "CARGO_TARGET_DIR": str(target), "GZ_BAD_LIST": mode,
                }, capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(message, result.stderr)
        result = subprocess.run([self.runner, self.binary], env={
            **runner_environment(), "CARGO_TARGET_DIR": str(self.target), "RUST_TEST_THREADS": "0",
        }, capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("coverage test runner", result.stderr)
        result = subprocess.run([self.runner], capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("missing Cargo executable", result.stderr)
        result, pids = self.run_fixture(executable=target / "absent-executable")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("coverage test runner", result.stderr)
        self.assertFalse(pids)

    def example_copy(self, name, directory=None):
        executable = (directory or self.binary.parent) / name
        executable.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(self.binary, executable)
        executable.chmod(0o755)
        return executable

    def test_new_example_families_isolate_default_cases_and_keep_failure_collection(self):
        for name in ("terrain_walk", "walking_robot"):
            executable = self.example_copy(name + "-0123456789abcdef")
            for arguments in ((), ("--nocapture",)):
                with self.subTest(name=name, arguments=arguments):
                    result, pids = self.run_fixture(*arguments, executable=executable)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertEqual(set(pids), {"first", "second"})
                    self.assertEqual(len(set(pids.values())), 2)
                    self.assertIn("1 ignored", result.stdout)
                    if arguments:
                        self.assertIn("first fixture diagnostic", result.stdout)
            result, pids = self.run_fixture(executable=executable, failing=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(set(pids), {"first", "second"})
            self.assertIn("second", result.stderr)

    def test_new_families_preserve_caller_cwd_environment_and_explicit_selections(self):
        for name in ("terrain_walk", "walking_robot"):
            executable = self.example_copy(name + "-fedcba9876543210")
            result, pids = self.run_fixture("--nocapture", executable=executable,
                                            cwd=self.root, context=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(set(pids), {"first", "second"})
            self.assertEqual(len(set(pids.values())), 2)
            for arguments, names in [(("--ignored",), {"dormant"}),
                                     (("--exact", "second", "--nocapture"), {"second"})]:
                result, pids = self.run_fixture(*arguments, executable=executable,
                                                cwd=self.root, context=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(set(pids), names)
                self.assertNotIn("exact libtest cases", result.stderr)

    def test_lookalikes_wrong_locations_and_noncanonical_paths_do_not_shard(self):
        invalid = [
            self.example_copy("terrain_walk_helper-0123456789abcdef"),
            self.example_copy("walking_robot-0123456789abcde"),
            self.example_copy("terrain_walk-0123456789abcdeg"),
            self.example_copy("walking_robot-0123456789abcdef", self.target / "debug/deps"),
            self.example_copy("terrain_walk-0123456789abcdef", self.target / "release/examples"),
        ]
        for executable in invalid:
            with self.subTest(executable=executable):
                result, pids = self.run_fixture(executable=executable)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual(set(pids), {"first", "second"})
                self.assertEqual(len(set(pids.values())), 1)
                self.assertNotIn("exact libtest cases", result.stderr)
        link = self.binary.with_name("terrain_walk-ffffffffffffffff")
        link.symlink_to(self.binary)
        alias = self.root / "target-alias"
        alias.symlink_to(self.target, target_is_directory=True)
        for executable, target in [(link, self.target),
                                   (alias / "debug/examples" / self.binary.name, alias)]:
            result, pids = self.run_fixture(executable=executable, target=target)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(len(set(pids.values())), 1)
            self.assertNotIn("exact libtest cases", result.stderr)

    def test_real_cargo_new_hashed_examples_use_the_runner_without_changing_case_policy(self):
        package = self.root / "new cargo fixture"
        (package / "examples").mkdir(parents=True)
        for name in ("terrain_walk", "walking_robot"):
            shutil.copyfile(ROOT / "tests/support/coverage_runner_fixture.rs",
                            package / "examples" / (name + ".rs"))
        (package / "Cargo.toml").write_text(
            '[package]\nname="new-fixture"\nversion="0.1.0"\nedition="2024"\n')
        host = next(row[6:] for row in subprocess.check_output(["rustc", "-vV"], text=True)
                    .splitlines() if row.startswith("host: "))
        for name in ("terrain_walk", "walking_robot"):
            with tempfile.TemporaryDirectory(dir=self.root) as directory:
                result = subprocess.run([
                    "cargo", "test", "--offline", "--example", name, "--message-format=json",
                    "--config", f"target.{host}.runner=" + json.dumps([str(self.runner)]),
                ], cwd=package, env={
                    **runner_environment(), "CARGO_TARGET_DIR": str(package / "target"), "RUSTC_WRAPPER": "",
                    "RUST_TEST_THREADS": "2", "GZ_RUNNER_FIXTURE_DIR": directory,
                    "GZ_RUNNER_FIXTURE_FAIL": "0",
                }, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("3 exact libtest cases", result.stderr)
                self.assertIn("1 ignored", result.stdout)
                self.assertEqual({p.name for p in Path(directory).iterdir()}, {"first", "second"})
                self.assertEqual(len({p.read_text() for p in Path(directory).iterdir()}), 2)

    def test_dedicated_case_request_precedes_legacy_request_and_invalid_values_fail(self):
        result, pids = self.run_fixture(extra_env={"GZ_COVERAGE_CASE_WORKERS": "1", "RUST_TEST_THREADS": "0"})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("up to 1 concurrent processes", result.stderr)
        self.assertEqual(set(pids), {"first", "second"})
        self.assertEqual(len(set(pids.values())), 2)
        for value in ("0", "-1", "broken"):
            with self.subTest(value=value):
                result, pids = self.run_fixture(extra_env={"GZ_COVERAGE_CASE_WORKERS": value})
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("coverage test runner", result.stderr)
                self.assertFalse(pids)

    @unittest.skipUnless(hasattr(os, "sched_getaffinity"), "Linux affinity control required")
    def test_actual_case_worker_capacity_respects_restricted_cpu_affinity(self):
        import re
        available = sorted(os.sched_getaffinity(0))
        for count in (1, min(4, len(available))):
            with self.subTest(cpus=count):
                result, pids = self.run_fixture(extra_env={"GZ_COVERAGE_CASE_WORKERS": "999"},
                                                affinity=set(available[:count]))
                self.assertEqual(result.returncode, 0, result.stderr)
                match = re.search(r"up to ([0-9]+) concurrent processes", result.stderr)
                self.assertIsNotNone(match)
                self.assertGreaterEqual(int(match[1]), 1)
                self.assertLessEqual(int(match[1]), max(1, min(4, count // 2)))
                self.assertEqual(set(pids), {"first", "second"})
                self.assertEqual(len(set(pids.values())), 2)

    def test_private_cargo_context_capture_lists_without_executing_bodies(self):
        with tempfile.TemporaryDirectory(prefix="private Cargo context ") as private:
            result, pids = self.run_fixture("--list", extra_env={
                "GZ_COVERAGE_CONTEXT_DIR": private, "CAPTURE_PRIVATE_VALUE": 'quote"\n雪',
            })
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(pids, {})
            self.assertIn("first: test", result.stdout)
            records = list(Path(private).iterdir())
            self.assertEqual(len(records), 1)
            self.assertEqual(records[0].stat().st_mode & 0o777, 0o600)
            value = json.loads(records[0].read_text())
            self.assertEqual(value["argv"], [str(self.binary), "--list"])
            self.assertEqual(value["cwd"], str(Path.cwd()))
            self.assertEqual(value["env"]["CAPTURE_PRIVATE_VALUE"], 'quote"\n雪')
            self.assertNotIn("CAPTURE_PRIVATE_VALUE", result.stdout + result.stderr)

    def test_capture_flag_never_skips_runtime_without_explicit_list(self):
        with tempfile.TemporaryDirectory(prefix="private Cargo context ") as private:
            result, pids = self.run_fixture(extra_env={"GZ_COVERAGE_CONTEXT_DIR": private})
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("explicit final --list", result.stderr)
            self.assertEqual(pids, {})
            self.assertEqual(list(Path(private).iterdir()), [])
