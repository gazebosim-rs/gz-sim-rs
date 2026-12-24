# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Controlled CI artifact/CLI boundaries; no product workloads or hosted API."""
from contextlib import ExitStack, nullcontext, redirect_stderr, redirect_stdout
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("ci_shard_verify", ROOT / "scripts/verify.py")
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


class CiProfileCli(unittest.TestCase):
    def invoke(self, arguments):
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.dict(os.environ))
        stack.enter_context(patch.object(verify, "ACTIVE_CI_SHARD", None))
        stack.enter_context(patch.object(verify.profile_process, "MAX_OWNED_COMMANDS", verify.profile_process.MAX_OWNED_COMMANDS))
        os.environ.pop("GZ_VERIFY_CI_SHARD_INDEX", None)
        os.environ.pop("GZ_VERIFY_CI_SHARD_COUNT", None)
        os.environ.pop("GZ_CI_RUN_NAME", None)
        os.environ.pop("GZ_PYTHON_WIRE_INPUTS", None)
        stack.enter_context(patch.object(sys, "argv", ["verify.py", *arguments]))
        history = stack.enter_context(patch.object(verify.local_release_scope, "check_upstream_port_history"))
        coverage = stack.enter_context(patch.object(verify, "coverage"))
        coverage.side_effect = lambda *args, **kwargs: kwargs.get("before_headless", lambda: None)()
        aggregate = stack.enter_context(patch.object(verify, "aggregate_ci_profiles"))
        finalize = stack.enter_context(patch.object(verify, "finalize_ci_artifact_index"))
        commands = []
        stack.enter_context(patch.object(verify, "run", side_effect=lambda command, **kwargs: commands.append(command)))
        stack.enter_context(patch.object(verify.profile_process, "run_many",
                                        side_effect=lambda jobs, **kwargs: [job() for job in jobs]))
        return history, coverage, aggregate, finalize, commands

    def test_default_verification_still_runs_all_ordinary_checks_and_both_profiles(self):
        _, coverage, aggregate, finalize, commands = self.invoke([])
        verify.main()
        self.assertEqual(coverage.call_args.args, (None,))
        self.assertEqual(set(coverage.call_args.kwargs), {"before_headless"})
        self.assertTrue(callable(coverage.call_args.kwargs["before_headless"]))
        aggregate.assert_not_called(); finalize.assert_not_called()
        self.assertIn(["cargo", "fmt", "--all", "--", "--check"], commands)
        self.assertEqual(commands[0], ["cargo", "fetch", "--locked"])
        self.assertEqual(commands.count(["cargo", "fetch", "--locked"]), 1)
        self.assertEqual(sum(command[:2] == ["cargo", "clippy"] for command in commands), 2)
        self.assertIn([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"], commands)
        self.assertIn([sys.executable, "scripts/qualify-rapier-runtime.py"], commands)
        self.assertTrue(any(command[:2] == [sys.executable, "scripts/qualify-python-wire-client.py"] for command in commands))
        self.assertGreaterEqual(sum(command[:2] == ["cargo", "test"] for command in commands), 3)

    def test_headless_producer_keeps_runtime_qualifiers_without_heavy_ordinary_duplication(self):
        with tempfile.TemporaryDirectory(prefix="retained wire inputs ") as directory:
            configured = Path(directory).resolve()
            for inputs in (None, configured):
                with self.subTest(inputs=inputs):
                    _, coverage, aggregate, finalize, commands = self.invoke([
                        "--ci-headless-core", "--ci-run-name", "profiles-ci-7-2"])
                    if inputs is not None:
                        os.environ["GZ_PYTHON_WIRE_INPUTS"] = str(inputs)
                    verify.main()
                    coverage.assert_called_once_with(None, ci_profile="headless", ci_run_name="profiles-ci-7-2")
                    aggregate.assert_not_called(); finalize.assert_called_once_with("profiles-ci-7-2")
                    self.assertNotIn(["cargo", "fmt", "--all", "--", "--check"], commands)
                    self.assertFalse(any(command[:2] == ["cargo", "clippy"] for command in commands))
                    self.assertFalse(any("unittest" in command for command in commands))
                    self.assertIn([sys.executable, "scripts/qualify-rapier-runtime.py"], commands)
                    wire = [sys.executable, "scripts/qualify-python-wire-client.py"]
                    if inputs is not None:
                        wire += ["--offline-inputs", str(inputs)]
                    self.assertIn(wire, commands)
                    self.assertEqual(commands[0], ["cargo", "fetch", "--locked"])
                    self.assertEqual(commands.count(["cargo", "fetch", "--locked"]), 1)
                    self.assertEqual(sum(command[:2] == wire[:2] for command in commands), 1)

    def test_matrix_headless_shards_keep_auxiliary_owner_and_share_four_command_admission(self):
        for shard in range(4):
            with self.subTest(shard=shard):
                _, coverage, aggregate, finalize, commands = self.invoke([
                    "--ci-headless-core", "--ci-run-name", "profiles-ci-7-2",
                    "--ci-shard-index", str(shard), "--ci-shard-count", "4"])
                verify.main()
                self.assertEqual(verify.ci_execution_shard(), (shard, 4))
                self.assertEqual(verify.profile_process.MAX_OWNED_COMMANDS, 4)
                coverage.assert_called_once_with(None, ci_profile="headless", ci_run_name="profiles-ci-7-2")
                self.assertEqual([sys.executable, "scripts/qualify-rapier-runtime.py"] in commands, shard == 0)
                self.assertEqual(any(command[:2] == [sys.executable, "scripts/qualify-python-wire-client.py"] for command in commands), shard == 0)
                aggregate.assert_not_called(); finalize.assert_called_once()

    def test_matrix_cli_rejects_partial_or_foreign_shard_context_before_workloads(self):
        for arguments, context in (
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "0"], {}),
                (["--ci-ordinary-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "0", "--ci-shard-count", "4"], {}),
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "0", "--ci-shard-count", "4"], {"GZ_VERIFY_CI_SHARD_INDEX": "1"}),
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "0", "--ci-shard-count", "2"], {}),
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "4", "--ci-shard-count", "4"], {}),
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2", "--ci-shard-index", "0", "--ci-shard-count", "4"], {"GZ_VERIFY_CI_SHARD_COUNT": "2"}),
                (["--ci-headless-core", "--ci-run-name", "profiles-ci-7-2"], {"GZ_VERIFY_CI_SHARD_INDEX": "0"})):
            with self.subTest(arguments=arguments, context=context):
                _, coverage, aggregate, finalize, commands = self.invoke(arguments)
                os.environ.update(context)
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    verify.main()
                coverage.assert_not_called(); aggregate.assert_not_called(); finalize.assert_not_called()
                self.assertEqual(commands, [])

    def test_headless_wire_course_finishes_before_coverage_cpu_workers_start(self):
        _, coverage, _, finalize, commands = self.invoke([
            "--ci-headless-core", "--ci-run-name", "profiles-ci-7-2"])
        def profile(*args, **kwargs):
            self.assertEqual(commands[-1], [sys.executable, "scripts/qualify-python-wire-client.py"])
            finalize.assert_not_called()
        coverage.side_effect = profile
        verify.main()
        coverage.assert_called_once()
        finalize.assert_called_once()

    def test_renderer_runs_while_auxiliary_waits_and_headless_stays_behind_it(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            script = root / "ordered.py"
            script.write_text("""import os,sys,time
from pathlib import Path
root=Path(sys.argv[1]); role=sys.argv[2]
(root/(role+'-start')).write_text(os.environ['GZ_VERIFY_DEADLINE'])
if role=='aux':
 until=time.monotonic()+5
 while not (root/'renderer-start').exists():
  assert time.monotonic()<until
  time.sleep(.01)
 (root/'aux-done').write_text('done')
if role=='headless': assert (root/'aux-done').read_text()=='done'
""")
            deadline = str(min(float(os.environ.get("GZ_VERIFY_DEADLINE", "inf")), time.monotonic()+15))
            env = dict(os.environ, GZ_VERIFY_DEADLINE=deadline)
            def run(role):
                return verify.profile_process.run([sys.executable, str(script), str(root), role],
                    cwd=root, env=env, directory=root, label=role, termination_grace=.1)
            with patch.dict(os.environ, {"GZ_VERIFY_DEADLINE": deadline}), \
                    patch.object(verify.profile_process, "_parallel_process_limit", return_value=2):
                results = verify.execute_coverage_profiles(
                    {"headless": ({}, []), "renderer": ({}, [])}, lambda name, *_: run(name), lambda: run("aux").check_returncode())
            self.assertTrue(all(row.returncode==0 for row in results))
            self.assertEqual((root/'headless-start').read_text(), deadline)
            self.assertEqual((root/'renderer-start').read_text(), deadline)

    def test_ordinary_producer_runs_every_heavy_check_without_coverage_or_runtime_qualifiers(self):
        _, coverage, aggregate, finalize, commands = self.invoke([
            "--ci-ordinary-core", "--ci-run-name", "profiles-ci-7-2"])
        verify.main()
        coverage.assert_not_called(); aggregate.assert_not_called(); finalize.assert_not_called()
        self.assertNotIn(["cargo", "fetch", "--locked"], commands)
        self.assertIn(["cargo", "fmt", "--all", "--", "--check"], commands)
        self.assertEqual(sum(command[:2] == ["cargo", "clippy"] for command in commands), 2)
        self.assertEqual(sum("--doc" in command for command in commands), 2)
        self.assertIn([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"], commands)
        self.assertTrue(any("ordinary_build_rejects_the_software_qualification_selector" in command for command in commands))
        self.assertNotIn([sys.executable, "scripts/qualify-rapier-runtime.py"], commands)
        self.assertFalse(any("scripts/qualify-python-wire-client.py" in command for command in commands))

    def test_renderer_core_and_independent_companion_each_select_the_full_renderer(self):
        for mode in ("--ci-renderer-core", "--renderer-companion"):
            with self.subTest(mode=mode):
                _, coverage, aggregate, finalize, commands = self.invoke([
                    mode, "--ci-run-name", "profiles-ci-7-2"])
                verify.main()
                if mode == "--renderer-companion":
                    coverage.assert_called_once_with(None, renderer_companion=True, ci_run_name="profiles-ci-7-2")
                else:
                    coverage.assert_called_once_with(ci_profile="renderer", ci_run_name="profiles-ci-7-2")
                aggregate.assert_not_called(); finalize.assert_called_once_with("profiles-ci-7-2")
                self.assertEqual(commands, [])

    def test_staged_and_partial_ci_modes_are_mutually_exclusive_before_effects(self):
        for arguments in (["--staged", "--ci-headless-core"],
                          ["--staged", "--ci-ordinary-core"],
                          ["--ci-ordinary-core", "--ci-headless-core"],
                          ["--ci-ordinary-core", "--coverage-only"],
                          ["--ci-ordinary-core"],
                          ["--ci-headless-core", "--ci-renderer-core"],
                          ["--ci-renderer-core", "--renderer-companion"],
                          ["--ci-aggregate-core", "--coverage-only"],
                          ["--ci-headless-core", "--changed-lines", "untrusted.json"],
                          ["--ci-headless-core"], ["--ci-run-name", "profiles-ci-7-2"],
                          ["--ci-renderer-core", "--ci-inputs", "inputs"]):
            with self.subTest(arguments=arguments):
                history, coverage, aggregate, finalize, commands = self.invoke(arguments)
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    verify.main()
                self.assertEqual(error.exception.code, 2)
                history.assert_not_called(); coverage.assert_not_called()
                aggregate.assert_not_called(); finalize.assert_not_called(); self.assertEqual(commands, [])

    def test_deterministic_run_name_rejects_traversal_zero_and_legacy_random_names(self):
        for value in ("profiles-ci-0-2", "profiles-ci-7-0", "profiles-ci-7-2/../other", "profiles-abc", "profiles-ci-01-2"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                verify.ci_profile_run_name(value)
        self.assertEqual(verify.ci_profile_run_name("profiles-ci-7-2"), "profiles-ci-7-2")


class CiProfileAggregation(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve()
        self.inputs = self.root / "artifacts/ci-inputs"
        self.run_name = "profiles-ci-7-2"
        self.stack = ExitStack(); self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(verify, "ROOT", self.root))
        self.stack.enter_context(patch.dict(os.environ, {"RUSTUP_TOOLCHAIN": "1.97.1"}))
        self.identity = dict(commit="a" * 40, tree="b" * 40, index_sha256="c" * 64,
                             source_sha256="d" * 64, files=3, bytes=27)
        self.paths = [self.root / name for name in (
            "crates/gz-sim-core/src/lib.rs", "crates/gz-renderer/src/gpu.rs", "crates/gz-renderer/src/lib.rs")]
        for path in self.paths:
            path.parent.mkdir(parents=True, exist_ok=True); path.write_text("pub fn x() {}\n")
        self.sources = {"gz-sim-core": self.paths[:1], "gz-renderer": self.paths[1:]}
        self.plan = {"headless": ({"gz-sim-core": self.paths[:1]}, ["cargo", "test", "full-headless"]),
                     "renderer": ({"gz-renderer": self.paths[1:]}, ["cargo", "test", "full-renderer"])}
        self.changed = {str(p.relative_to(self.root)): [1] for p in self.paths}
        self.proof = dict(run_id=7, attempt=2, source_sha="a" * 40, index_sha256={})
        self.stack.enter_context(patch.object(verify, "ci_source_identity", return_value=self.identity))
        self.stack.enter_context(patch.object(verify, "ci_current_inputs_proof", return_value=self.proof))
        self.stack.enter_context(patch.object(verify, "production_sources", return_value=self.sources))
        self.stack.enter_context(patch.object(verify, "profile_plan", return_value=self.plan))
        self.stack.enter_context(patch.object(verify, "load_profile_contract"))
        self.stack.enter_context(patch.object(verify, "validate_test_support"))
        self.stack.enter_context(patch.object(verify, "coverage_inputs", return_value=self.paths))
        self.stack.enter_context(patch.object(verify, "changed_sources", return_value=self.changed))
        self.stack.enter_context(patch.object(verify.local_release_scope, "check_inventory"))
        self.receipts = self.stack.enter_context(patch.object(verify.local_release_scope, "receipt_files", return_value=[]))
        self.compiler = "rustc 1.97.1 (controlled)\nrelease: 1.97.1\nhost: x86_64-unknown-linux-gnu\n"
        def metadata(command, **kwargs):
            if command[:2] == ["cargo", "metadata"]:
                return subprocess.CompletedProcess(command, 0, json.dumps({"packages": []}))
            if command == ["rustc", "-vV"]:
                return subprocess.CompletedProcess(command, 0, self.compiler)
            raise AssertionError("aggregate attempted a workload: " + repr(command))
        self.commands = self.stack.enter_context(patch.object(verify, "run", side_effect=metadata))
        self.originals = {}
        hashes = {str(p.relative_to(self.root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in self.paths}
        for name, (crates, _) in self.plan.items():
            base = self.inputs / name / "coverage"; directory = base / self.run_name / name
            directory.mkdir(parents=True); (directory / "raw").mkdir()
            (directory / "raw" / ("worker-1.profraw" if name == "renderer" else "1.profraw")).write_bytes(b"original RAW")
            selected = [p for paths in crates.values() for p in paths]
            report = {"data": [{"files": [{"filename": str(p), "summary": {
                "lines": {"covered": 1, "count": 1}, "regions": {"covered": 1, "count": 1}}} for p in selected]}]}
            summary = {crate: {"lines": [len(paths), len(paths)], "regions": [len(paths), len(paths)]}
                       for crate, paths in crates.items()}
            summary["workspace"] = dict(lines=[len(selected), len(selected)], regions=[len(selected), len(selected)])
            changes = {crate: [len(paths), len(paths)] for crate, paths in crates.items()}
            metadata = {"packages": [{"id": crate, "name": crate, "version": "1.2.0"} for crate in crates]}
            (directory / "cargo-metadata.json").write_text(json.dumps(metadata))
            evidence = dict(profile=name, rustc=self.compiler, sources={str(p.relative_to(self.root)): hashes[str(p.relative_to(self.root))] for p in selected},
                            test_profile=verify.test_profile_policy(),
                            test_package_profiles=verify.test_package_profiles(metadata),
                            objects=[{"package_id": crate, "profile": {"opt_level": "1",
                                      "debug_assertions": True, "overflow_checks": True}} for crate in crates],
                            zero_executable_sources={}, coverage=summary, changed_lines=changes)
            files = {str(p.relative_to(self.root)): crate for crate, paths in crates.items() for p in paths}
            selection = dict(profile=name, files=files, changed={key: [1] for key in files})
            metrics = dict(lines=[len(selected), len(selected)], regions=[len(selected), len(selected)], changed_lines=[len(selected), len(selected)])
            zero_metrics = dict(lines=[0, 0], regions=[0, 0], changed_lines=[0, 0])
            production = dict(profile=name, checked_owned_files=len(selected),
                              workspace=dict(production=metrics, source_identified_test_only=zero_metrics,
                                             registered=metrics),
                              crates={crate: dict(production=dict(lines=[len(paths), len(paths)],
                                                                  regions=[len(paths), len(paths)],
                                                                  changed_lines=[len(paths), len(paths)]),
                                                  source_identified_test_only=zero_metrics,
                                                  registered=dict(lines=[len(paths), len(paths)],
                                                                  regions=[len(paths), len(paths)],
                                                                  changed_lines=[len(paths), len(paths)]))
                                      for crate, paths in crates.items()},
                              never_hit_production_regions_by_file={})
            for filename, value in [("coverage.json", report), ("evidence.json", evidence), ("summary.json", summary),
                                    ("production-selection.json", selection), ("production-coverage.json", production)]:
                (directory / filename).write_text(json.dumps(value))
            (directory / "coverage.lcov").write_text("".join(f"SF:{p}\nDA:1,1\nend_of_record\n" for p in selected))
            (directory / "production-check.log").write_text("")
            (directory / "test-output.log").write_text(f"original {name} transcript\n")
            if name == "headless":
                (base / "test-output.log").write_bytes((directory / "test-output.log").read_bytes())
                ordinary = base / "python-wire-client/result.json"; ordinary.parent.mkdir(); ordinary.write_text("original ordinary proof")
            index = dict(run=self.run_name, profiles=[name], ci_source=self.identity, sources=hashes, inputs=hashes,
                         rustc=self.compiler, changed=self.changed, source_distribution="local-physics", interoperability="wire-protocol",
                         profile_contracts=verify.ci_profile_contracts({name: self.plan[name]}), ci_component_complete=True,
                         **{name + "_test_groups": list(verify.HEADLESS_TEST_GROUPS)})
            self.write_index(name, index)
            self.originals.update({str(p.relative_to(base)): p.read_bytes() for p in base.rglob("*") if p.is_file() and p.name != "profile-index.json"})

        self.ordinary = dict(state="passed", passed=True, actual_exit_code=0, invocation_returned=True,
            child_reaped=True, error=None,
            command=[sys.executable, str(self.root / "scripts/verify.py"), "--ci-ordinary-core", "--ci-run-name", self.run_name],
            ci_ordinary=dict(run=self.run_name, source_before=self.identity, source_after=self.identity, artifact_files={}))
        script = self.root / "scripts/verify.py"; script.parent.mkdir(); script.write_text("# controlled Source fixture\n")
        self.ordinary["verifier_sha256"] = hashlib.sha256(script.read_bytes()).hexdigest()
        self.ordinary_path = self.inputs / "ordinary/verification/run-fixture/result.json"
        self.ordinary_path.parent.mkdir(parents=True)
        for channel in ("stdout", "stderr"):
            (self.ordinary_path.parent / ("verification." + channel)).write_bytes(("original ordinary " + channel + "\n").encode())
        self.write_ordinary()

    def write_ordinary(self):
        base = self.inputs / "ordinary/verification"
        self.ordinary["ci_ordinary"]["artifact_files"] = verify.ci_artifact_manifest(
            base, excluded_files=("run-fixture/result.json", "ci-resources.log"), prune_r9=False)
        self.ordinary_path.write_text(json.dumps(self.ordinary))
        self.proof["ordinary_result_sha256"] = hashlib.sha256(self.ordinary_path.read_bytes()).hexdigest()

    def write_index(self, name, index=None):
        base = self.inputs / name / "coverage"; path = base / "profile-index.json"
        if index is None:
            index = json.loads(path.read_text())
        index["artifact_files"] = verify.ci_artifact_manifest(base)
        path.write_text(json.dumps(index))
        self.proof["index_sha256"][name] = hashlib.sha256(path.read_bytes()).hexdigest()

    def aggregate(self):
        with redirect_stdout(io.StringIO()):
            verify.aggregate_ci_profiles(self.run_name, self.inputs)

    def test_both_original_profiles_and_ordinary_proofs_are_installed_byte_exact_without_workloads(self):
        self.aggregate()
        out = self.root / "artifacts/coverage"
        for relative, original in self.originals.items():
            self.assertEqual((out / relative).read_bytes(), original)
        index = json.loads((out / "profile-index.json").read_text())
        self.assertEqual(index["profiles"], ["headless", "renderer"])
        self.assertEqual(index["ci_source"], self.identity)
        self.assertFalse(index["ci_aggregate"]["workloads_replayed"])
        ordinary = index["ci_aggregate"]["ordinary"]
        self.assertEqual(ordinary["source"], self.identity)
        self.assertEqual(ordinary["guardian"]["sha256"], self.proof["ordinary_result_sha256"])
        for relative, card in ordinary["artifact_files"].items():
            installed = self.root / "artifacts" / relative
            self.assertEqual(hashlib.sha256(installed.read_bytes()).hexdigest(), card["sha256"])
            self.assertEqual(installed.stat().st_size, card["bytes"])
            self.assertEqual(installed.read_bytes(), (self.inputs / "ordinary/verification" /
                             relative.removeprefix("verification/ordinary/")).read_bytes())
        self.assertEqual(self.receipts.call_count, 2)
        self.assertEqual({tuple(call.args[0][:2]) for call in self.commands.call_args_list}, {("cargo", "metadata"), ("rustc", "-vV")})
        for name in ("headless", "renderer"):
            self.assertEqual((out / "ci-input-indexes" / (name + ".json")).read_bytes(),
                             (self.inputs / name / "coverage/profile-index.json").read_bytes())

    def test_recovery_ordinary_verifier_requires_explicit_authenticated_original_hash(self):
        old_hash = self.ordinary["verifier_sha256"]
        (self.root/"scripts/verify.py").write_text("# reviewed recovery verifier\n")
        with self.assertRaises(ValueError):
            verify.ci_ordinary_input(self.inputs, self.run_name, self.proof, self.identity)
        relative, files = verify.ci_ordinary_input(self.inputs, self.run_name, self.proof,
            self.identity, expected_verifier_sha=old_hash)
        self.assertEqual(relative, "run-fixture/result.json")
        self.assertEqual(files[relative][1]["sha256"], self.proof["ordinary_result_sha256"])
        with self.assertRaises(ValueError):
            verify.ci_ordinary_input(self.inputs, self.run_name, self.proof,
                self.identity, expected_verifier_sha="0"*64)

    def test_ordinary_guardian_actual_completion_and_current_source_cannot_be_inherited(self):
        for field, value in (("actual_exit_code", 1), ("child_reaped", False), ("invocation_returned", False), ("passed", False)):
            with self.subTest(field=field):
                original = self.ordinary[field]
                self.ordinary[field] = value; self.write_ordinary()
                with self.assertRaisesRegex(ValueError, "guardian completion"):
                    self.aggregate()
                self.ordinary[field] = original
                self.assertFalse((self.root / "artifacts/coverage").exists())
        self.ordinary["ci_ordinary"]["source_after"] = dict(self.identity, tree="f" * 40)
        self.write_ordinary()
        with self.assertRaisesRegex(ValueError, "Source differs"):
            self.aggregate()

    def test_ordinary_original_digest_channels_and_output_alias_are_not_trusted(self):
        self.ordinary_path.write_bytes(self.ordinary_path.read_bytes() + b" ")
        with self.assertRaisesRegex(ValueError, "authenticated producer"):
            self.aggregate()
        self.write_ordinary()
        channel = self.ordinary_path.parent / "verification.stderr"
        channel.write_bytes(channel.read_bytes() + b"unqualified alteration")
        with self.assertRaisesRegex(ValueError, "channel bytes"):
            self.aggregate()
        self.write_ordinary()
        verification = self.root / "artifacts/verification"; verification.mkdir()
        with tempfile.TemporaryDirectory() as other:
            foreign = Path(other).resolve()
            (verification / "ordinary").symlink_to(foreign, target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "ordinary aggregate output"):
                self.aggregate()
            self.assertEqual(list(foreign.iterdir()), [])

    def test_existing_nonportable_venv_subtree_is_pruned_but_retained_aliases_refuse(self):
        base = self.inputs / "headless/coverage"
        prefix = base / "python-wire-client/prefix"
        (prefix / "lib").mkdir(parents=True)
        (prefix / "lib64").symlink_to("lib", target_is_directory=True)
        (prefix / "lib/environment-only").write_text("excluded live environment")
        self.write_index("headless")
        self.aggregate()
        out = self.root / "artifacts/coverage"
        self.assertFalse((out / "python-wire-client/prefix").exists())
        self.assertEqual((out / "python-wire-client/result.json").read_text(), "original ordinary proof")
        (base / "retained-alias").symlink_to(prefix / "lib", target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "unsafe CI artifact"):
            verify.ci_artifact_manifest(base)

    def test_missing_mandatory_receipt_cannot_use_the_validator_early_return_as_success(self):
        self.receipts.return_value = ["local-pressure.json", "verified-replays.json"]
        with self.assertRaisesRegex(ValueError, "mandatory receipt"):
            self.aggregate()
        self.assertFalse((self.root / "artifacts/coverage/profile-index.json").exists())

    def test_output_or_ancestor_alias_cannot_write_into_an_unrelated_owned_directory(self):
        with tempfile.TemporaryDirectory() as foreign_directory, tempfile.TemporaryDirectory() as input_directory:
            foreign = Path(foreign_directory).resolve()
            out = self.root / "artifacts/coverage"
            out.symlink_to(foreign, target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "aggregate output"):
                self.aggregate()
            self.assertEqual(list(foreign.iterdir()), [])
            out.unlink()
            moved = Path(input_directory).resolve() / "inputs"
            shutil.move(str(self.inputs), moved)
            self.inputs = moved
            (self.root / "artifacts").rmdir()
            (self.root / "artifacts").symlink_to(foreign, target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "aggregate output"):
                self.aggregate()
            self.assertEqual(list(foreign.iterdir()), [])

    def test_missing_profile_or_unqualified_digest_refuses_before_output(self):
        shutil.rmtree(self.inputs / "renderer")
        with self.assertRaises((ValueError, FileNotFoundError)):
            self.aggregate()
        self.assertFalse((self.root / "artifacts/coverage").exists())

    def test_api_admission_failure_precedes_all_local_json_or_metadata_reads(self):
        with patch.object(verify, "ci_current_inputs_proof", side_effect=ValueError("upstream did not pass")):
            with self.assertRaisesRegex(ValueError, "upstream"):
                self.aggregate()
        self.commands.assert_not_called()
        self.assertFalse((self.root / "artifacts/coverage").exists())

    def test_index_or_original_raw_tampering_is_not_accepted_as_a_current_profile(self):
        raw = self.inputs / "headless/coverage" / self.run_name / "headless/raw/1.profraw"
        raw.write_bytes(b"changed RAW")
        with self.assertRaisesRegex(ValueError, "artifact bytes"):
            self.aggregate()
        self.assertFalse((self.root / "artifacts/coverage").exists())
        self.write_index("headless")
        path = self.inputs / "headless/coverage/profile-index.json"
        path.write_bytes(path.read_bytes() + b" ")
        with self.assertRaisesRegex(ValueError, "authenticated producer"):
            self.aggregate()

    def test_cross_source_or_shrunken_command_graph_is_refused_even_with_valid_index_digest(self):
        # Rehash authentic producer bytes after each controlled profile change:
        # Neither the old uniform policy nor disabled numerical safety is admissible.
        evidence_path = self.inputs / "headless/coverage" / self.run_name / "headless/evidence.json"
        original = evidence_path.read_bytes()
        for field, value in (("opt_level", 2), ("opt_level", 3), ("opt_level", 1.0),
                             ("debug_assertions", False), ("overflow_checks", False),
                             ("debug_assertions", 1), ("overflow_checks", 1),
                             ("codegen_units", None), ("codegen_units", 256),
                             ("codegen_units", 128), ("codegen_units", 16.0)):
            try:
                evidence = json.loads(original)
                if value is None:
                    del evidence["test_profile"][field]
                else:
                    evidence["test_profile"][field] = value
                evidence_path.write_text(json.dumps(evidence))
                self.write_index("headless")
                with self.subTest(test_profile=field, value=value), self.assertRaisesRegex(ValueError, "Source/compiler/test graph"):
                    self.aggregate()
            finally:
                evidence_path.write_bytes(original)
                self.write_index("headless")
                # Profile refusal occurs after aggregate output installation.
                # Retire only these owned temporary outputs, preserving ci-inputs.
                output = self.root / "artifacts/coverage"
                self.assertFalse((output / "profile-index.json").exists())
                for generated in (output, self.root / "artifacts/verification/ordinary"):
                    if generated.exists():
                        shutil.rmtree(generated)
        metadata_path = evidence_path.parent / "cargo-metadata.json"
        metadata_original = metadata_path.read_bytes()
        for change in ("default_opt2", "unknown_id", "float_map", "metadata_version", "numeric_opt1", "numeric_float",
                       "missing_xpbd", "xpbd_opt1", "xpbd_float"):
            try:
                evidence = json.loads(original)
                metadata = json.loads(metadata_original)
                if change == "default_opt2":
                    evidence["objects"][0]["profile"]["opt_level"] = "2"
                elif change == "unknown_id":
                    evidence["objects"][0]["package_id"] = "unbound-package-id"
                elif change == "float_map":
                    next(iter(evidence["test_package_profiles"].values()))["opt_level"] = 1.0
                elif change == "metadata_version":
                    metadata["packages"][0]["version"] = "9.9.9"
                elif change == "missing_xpbd":
                    del evidence["test_profile"]["package_opt_levels"]["gz-physics-xpbd:2.5.0"]
                elif change in ("xpbd_opt1", "xpbd_float"):
                    evidence["test_profile"]["package_opt_levels"]["gz-physics-xpbd:2.5.0"] = 1 if change == "xpbd_opt1" else 2.0
                else:
                    evidence["test_profile"]["package_opt_levels"]["glam:0.33.12"] = 1 if change == "numeric_opt1" else 2.0
                evidence_path.write_text(json.dumps(evidence))
                metadata_path.write_text(json.dumps(metadata))
                self.write_index("headless")
                with self.subTest(mixed_policy=change), self.assertRaisesRegex(ValueError, "policy differs|identity/profile map|Source/compiler/test graph"):
                    self.aggregate()
            finally:
                evidence_path.write_bytes(original)
                metadata_path.write_bytes(metadata_original)
                self.write_index("headless")
                for generated in (self.root / "artifacts/coverage", self.root / "artifacts/verification/ordinary"):
                    if generated.exists():
                        shutil.rmtree(generated)
        path = self.inputs / "renderer/coverage/profile-index.json"
        index = json.loads(path.read_text()); index["profile_contracts"]["renderer"]["command"] = ["cargo", "test", "subset"]
        self.write_index("renderer", index)
        with self.assertRaisesRegex(ValueError, "graph differs"):
            self.aggregate()
        index["profile_contracts"] = verify.ci_profile_contracts({"renderer": self.plan["renderer"]})
        index["ci_source"] = dict(self.identity, commit="f" * 40)
        self.write_index("renderer", index)
        with self.assertRaisesRegex(ValueError, "Source/compiler"):
            self.aggregate()

    def test_strict_production_changed_gate_remains_greater_than_95_not_equal(self):
        directory = self.inputs / "renderer/coverage" / self.run_name / "renderer"
        path = directory / "production-coverage.json"
        report = json.loads(path.read_text()); report["workspace"]["production"]["changed_lines"] = [95, 100]
        path.write_text(json.dumps(report)); self.write_index("renderer")
        with self.assertRaisesRegex(ValueError, "strictly exceed"):
            self.aggregate()
        self.assertFalse((self.root / "artifacts/coverage/profile-index.json").exists())

    def test_overlapping_producer_files_and_symlinks_are_refused(self):
        base = self.inputs / "renderer/coverage"
        (base / "test-output.log").write_text("renderer must not replace legacy headless output")
        self.write_index("renderer")
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.aggregate()
        (base / "test-output.log").unlink()
        (base / "alias").symlink_to(base / "profile-index.json")
        with self.assertRaisesRegex(ValueError, "unsafe CI artifact"):
            verify.ci_artifact_manifest(base)


class CiCpuDefaults(unittest.TestCase):
    def test_cpu_defaults_and_explicit_legacy_or_dedicated_choices(self):
        for cpus, expected in [(1, (1, 1, 1)), (4, (4, 1, 1)), (32, (8, 4, 4))]:
            with self.subTest(cpus=cpus), patch.object(verify.os, "cpu_count", return_value=cpus), \
                    patch.object(verify.os, "sched_getaffinity", return_value=set(range(cpus)), create=True):
                env = {}; verify.cpu_environment_defaults(env)
                self.assertEqual((int(env["CARGO_BUILD_JOBS"]), int(env["RUST_TEST_THREADS"]),
                                  int(env["GZ_COVERAGE_CASE_WORKERS"])), expected)
                self.assertEqual(env["LP_NUM_THREADS"], env["RUST_TEST_THREADS"])
        env = {"RUST_TEST_THREADS": "3"}; verify.cpu_environment_defaults(env)
        self.assertEqual(env["GZ_COVERAGE_CASE_WORKERS"], "3")
        selected = dict(CARGO_BUILD_JOBS="2", RUST_TEST_THREADS="9", LP_NUM_THREADS="7", GZ_COVERAGE_CASE_WORKERS="1")
        env = dict(selected); verify.cpu_environment_defaults(env)
        self.assertEqual(env, selected)


class CiSourceClosure(unittest.TestCase):
    def test_real_git_blob_exec_and_index_drift_are_rejected_without_relabelling(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            def git(*arguments):
                return subprocess.run(["git", "-c", "core.hooksPath=/dev/null", *arguments], cwd=root,
                                      check=True, capture_output=True, text=True)
            git("init", "--quiet")
            source = root / "source.rs"; source.write_text("pub fn retained() {}\n"); source.chmod(0o644)
            git("add", "source.rs")
            git("-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid", "commit", "--quiet", "-m", "fixture")
            with patch.object(verify, "ROOT", root):
                actual = verify.ci_source_identity()
                self.assertEqual(actual["commit"], git("rev-parse", "HEAD").stdout.strip())
                self.assertEqual(actual["tree"], git("rev-parse", "HEAD^{tree}").stdout.strip())
                self.assertEqual((actual["files"], actual["bytes"]), (1, len(source.read_bytes())))
                original = source.read_bytes()
                source.write_bytes(original + b"// changed\n")
                with self.assertRaisesRegex(ValueError, "physical Source blob"):
                    verify.ci_source_identity()
                source.write_bytes(original); source.chmod(0o755)
                with self.assertRaisesRegex(ValueError, "type/mode"):
                    verify.ci_source_identity()
                source.chmod(0o644); source.write_bytes(original + b"// staged\n"); git("add", "source.rs")
                with self.assertRaisesRegex(ValueError, "index differs"):
                    verify.ci_source_identity()


class CiOrdinaryGuardian(unittest.TestCase):
    def exercise(self, changed=False):
        with tempfile.TemporaryDirectory(prefix="ordinary guardian ") as directory:
            root = Path(directory).resolve()
            script = root / "scripts/verify.py"; script.parent.mkdir()
            script.write_text("import sys\nprint('actual ordinary stdout')\nprint('actual ordinary stderr',file=sys.stderr)\n")
            identity = dict(commit="a" * 40, tree="b" * 40, index_sha256="c" * 64,
                            source_sha256="d" * 64, files=1, bytes=script.stat().st_size)
            after = dict(identity, tree="f" * 40) if changed else identity
            environment = dict(os.environ)
            began = time.monotonic()
            deadline = min(began + 160, float(environment.get(verify.profile_process.DEADLINE_ENV, began + 160)))
            with patch.object(verify, "ROOT", root), patch.object(verify, "__file__", str(script)), \
                    patch.object(sys, "argv", [str(script), "--ci-ordinary-core", "--ci-run-name", "profiles-ci-7-2"]), \
                    patch.object(verify, "ci_source_identity", side_effect=[identity, after]), \
                    redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                if changed:
                    with self.assertRaisesRegex(ValueError, "Source changed"):
                        verify.supervise_budget(environment, deadline, started=began)
                else:
                    verify.supervise_budget(environment, deadline, started=began)
            results = list((root / "artifacts/verification").glob("run-*/result.json"))
            self.assertEqual(len(results), 1)
            result = json.loads(results[0].read_text())
            self.assertEqual(result["passed"], not changed)
            self.assertEqual(result["actual_exit_code"], 0)
            self.assertTrue(result["invocation_returned"] and result["child_reaped"])
            self.assertEqual(result["ci_ordinary"]["source_before"], identity)
            self.assertEqual(result["ci_ordinary"]["source_after"], after)
            files = result["ci_ordinary"]["artifact_files"]
            self.assertEqual(len(files), 2)
            self.assertNotIn(str(results[0].relative_to(root / "artifacts/verification")), files)
            for relative, card in files.items():
                original = root / "artifacts/verification" / relative
                self.assertEqual(hashlib.sha256(original.read_bytes()).hexdigest(), card["sha256"])
            self.assertIn(b"actual ordinary stdout", (results[0].parent / "verification.stdout").read_bytes())
            self.assertIn(b"actual ordinary stderr", (results[0].parent / "verification.stderr").read_bytes())

    def test_ci_failed_child_retains_upload_headroom_without_renewing_deadline_or_passing(self):
        reuse_spec = importlib.util.spec_from_file_location(
            "cache_admission_headroom", ROOT / "scripts/ci_qualification_reuse.py")
        reuse = importlib.util.module_from_spec(reuse_spec)
        reuse_spec.loader.exec_module(reuse)
        roles = [
            ("--ci-ordinary-core", "verify-ordinary"),
            ("--ci-headless-core", "verify-core-inputs"),
            ("--ci-renderer-core", "verify-core-renderer"),
            ("--renderer-companion", "verify-renderer"),
        ]
        for mode, role, event in ((mode, role, event) for mode, role in roles
                                  for event in ('push', 'workflow_dispatch')):
            with self.subTest(role=role, event=event), tempfile.TemporaryDirectory() as directory:
                root = Path(directory).resolve()
                script = root / "scripts/verify.py"
                script.parent.mkdir()
                script.write_text("controlled current verifier source")
                script.chmod(0o644)
                subprocess.run(["git", "init", "--quiet"], cwd=root, check=True, timeout=5)
                (root / ".git").chmod(0o700)
                subprocess.run(["git", "add", "scripts/verify.py"], cwd=root, check=True, timeout=5)
                manifest, source = root / "Cargo.toml", root / "src/lib.rs"
                source.parent.mkdir()
                manifest.write_text('[package]\nname="cache-fixture"\nversion="0.0.0"\n')
                source.write_text("pub fn fixture() {}\n")
                manifest.chmod(0o644); source.chmod(0o644)
                subprocess.run(["git", "add", "Cargo.toml", "src/lib.rs"], cwd=root, check=True, timeout=5)
                began, deadline = 100.0, 100.0 + 60 * 60
                now = [began]
                base = root / "compiler-cache"
                selected = base / ("a" * 64)
                selected.mkdir(parents=True, mode=0o700); base.chmod(0o700)
                (base / ".lock").write_bytes(b""); (base / ".lock").chmod(0o600)
                environment = dict(GZ_VERIFY_DEADLINE=str(deadline), GZ_VERIFY_WORK_SECONDS="3600",
                    GITHUB_ACTIONS="true", GZ_CACHE_MUTABLE_CHECKOUT="1",
                    GITHUB_EVENT_NAME=event, GITHUB_REPOSITORY="owner/repo", GITHUB_REF="refs/heads/review/test",
                    GITHUB_RUN_ID="20", GITHUB_RUN_ATTEMPT="2", GZ_CI_RUN_NAME="profiles-ci-20-2",
                    CHECK_NAME=role, GITHUB_OUTPUT=str(root / "cache-output"),
                    GITHUB_WORKSPACE=str(root), GZ_VERIFY_BUILD_CACHE=str(base), TAR_OPTIONS="")
                argv = [str(script), mode, "--ci-run-name", "profiles-ci-20-2"]
                if role != "verify-ordinary":
                    argv += ["--ci-shard-index", "0", "--ci-shard-count", "4"]
                    environment.update(GZ_VERIFY_CI_SHARD_INDEX="0", GZ_VERIFY_CI_SHARD_COUNT="4")

                def failed_child(command, **kwargs):
                    self.assertEqual(kwargs["supervisor_deadline"], deadline)
                    child_deadline = float(kwargs["env"]["GZ_VERIFY_DEADLINE"])
                    self.assertEqual(child_deadline, deadline - 150)
                    self.assertEqual(kwargs["termination_grace"], 90)
                    # Model an orderly inner budget failure shortly before its
                    # inherited cutoff, with original channels kept first.
                    now[0] = child_deadline - 5
                    (kwargs["directory"] / "verification.stdout").write_text("partial original stdout")
                    (kwargs["directory"] / "verification.stderr").write_text("inner budget exhausted")
                    if role != "verify-ordinary":
                        profile = "headless" if role == "verify-core-inputs" else "renderer"
                        executable = selected / ("coverage-" + profile) / "debug/deps/current-fixture"
                        executable.parent.mkdir(parents=True, mode=0o700)
                        executable.write_bytes(b"\x7fELFcurrent completed output"); executable.chmod(0o700)
                        graph = root / "artifacts/coverage/profiles-ci-20-2" / profile / (profile + "-build.stdout")
                        graph.parent.mkdir(parents=True)
                        artifact = dict(reason="compiler-artifact", executable=str(executable), filenames=[str(executable)],
                            manifest_path=str(manifest), package_id="path+fixture#cache-fixture@0.0.0",
                            target=dict(name="current-fixture", src_path=str(source), kind=["lib"]),
                            profile=dict(test=True, opt_level="1", debug_assertions=True, overflow_checks=True), features=[])
                        graph.write_text(json.dumps(artifact) + "\n" + json.dumps(dict(reason="build-finished", success=True)) + "\n")
                        graph.chmod(0o644)
                    return subprocess.CompletedProcess(command, 1, "partial original stdout", "inner budget exhausted")

                with patch.object(verify, "ROOT", root), patch.object(verify, "__file__", str(script)), \
                        patch.object(sys, "argv", argv), patch.object(verify, "ci_source_identity", return_value={"fixture": True}), \
                        patch.object(verify.profile_process, "run", side_effect=failed_child), \
                        patch.object(verify.time, "monotonic", side_effect=lambda: now[0]), \
                        redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                    reuse.restore_source_times(environment, root)
                    with self.assertRaises(subprocess.CalledProcessError):
                        verify.supervise_budget(dict(environment, GZ_VERIFY_BUILD_CACHE=str(selected)),
                                                deadline, started=began)
                    report_path, = root.glob("artifacts/verification/run-*/result.json")
                    # The local test runner may inherit umask 0002; optional
                    # CI cache admission correctly requires a non-writable
                    # group/other guardian. Pin that fixture precondition.
                    report_path.chmod(0o600)
                    report = json.loads(report_path.read_text())
                    self.assertEqual((report["state"], report["passed"], report["actual_exit_code"]), ("failed", False, 1))
                    self.assertTrue(report["invocation_returned"] and report["child_reaped"])
                    self.assertEqual(report["deadline"], deadline)
                    self.assertEqual(report["build_cache_namespace"], str(selected))
                    self.assertEqual(report["command"], [sys.executable, *argv])
                    # Evidence upload precedes optional cache admission. Its
                    # measured six-second cost must leave strictly over 120s.
                    now[0] += 6
                    self.assertEqual(deadline - now[0], 149)
                    reuse.build_cache_admission(environment, root)
                    admitted = dict(line.split("=", 1) for line in (root / "cache-output").read_text().splitlines())
                    self.assertEqual(admitted["safe"], "true")
                    self.assertTrue(admitted["tar_options"].startswith("--exclude-from="))
                    exclusion = Path(admitted["tar_options"].removeprefix("--exclude-from="))
                    self.assertEqual(exclusion.parent, selected)
                    self.assertEqual(exclusion.stat().st_mode & 0o777, 0o600)
                    self.assertIn(os.path.relpath(exclusion, root), exclusion.read_text().splitlines())
                    self.assertFalse(json.loads(report_path.read_text())["passed"])
                    exclusion.unlink()  # Retire only this fixture's optional-save control file.
                    (root / "cache-output").unlink()
                    report_path.chmod(0o660)
                    reuse.build_cache_admission(environment, root)
                    self.assertEqual((root / "cache-output").read_text(), "safe=false\n")
                    (root / "cache-output").unlink()
                    report_path.chmod(0o600)
                    now[0] = deadline - 120
                    reuse.build_cache_admission(environment, root)
                    self.assertEqual((root / "cache-output").read_text(), "safe=false\n")

    def test_local_and_non_cache_ci_modes_keep_original_two_minute_child_reserve(self):
        for arguments in [[], ["--staged"], ["--coverage-only"], ["--renderer-companion"],
                          ["--ci-aggregate-core", "--ci-run-name", "profiles-ci-20-2", "--ci-inputs", "inputs"]]:
            with self.subTest(arguments=arguments), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                deadline = 100.0 + 60 * 60

                def failed_child(command, **kwargs):
                    self.assertEqual(float(kwargs["env"]["GZ_VERIFY_DEADLINE"]), deadline - 120)
                    self.assertEqual(kwargs["supervisor_deadline"], deadline)
                    return subprocess.CompletedProcess(command, 1, "", "controlled failure")

                with patch.object(verify, "ROOT", root), patch.object(sys, "argv", ["verify.py", *arguments]), \
                        patch.object(verify.profile_process, "run", side_effect=failed_child), \
                        patch.object(verify.time, "monotonic", return_value=100.0), \
                        redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                    with self.assertRaises(subprocess.CalledProcessError):
                        verify.supervise_budget({}, deadline, started=100.0)
                report_path, = root.glob("artifacts/verification/run-*/result.json")
                report = json.loads(report_path.read_text())
                self.assertEqual(report["deadline"], deadline)
                self.assertFalse(report["passed"])
                self.assertEqual(report["actual_exit_code"], 1)

    def test_original_guardian_binds_actual_success_channels_and_source_before_after(self):
        self.exercise()

    def test_zero_child_exit_does_not_override_a_changed_source_snapshot(self):
        self.exercise(changed=True)


class CiExecutionObjectOwnership(unittest.TestCase):
    def fixture(self):
        def card(path, digest):
            return dict(path=path, sha256=digest*64, bytes=64, package_id="fixture",
                        target={"name": path}, profile={"test": path != "/worker"}, features=[])
        objects = [card("/server-test", "a"), card("/gpu-test", "b"), card("/worker", "c")]
        payloads = [dict(objects=json.loads(json.dumps(objects)), baseline_objects=[r["path"] for r in objects],
                         test_package_profiles={}, finalization=None) for _ in range(4)]
        plans = [[dict(test_executables=["/server-test", "/gpu-test"], executions=[])] for _ in range(4)]
        plans[0][0]["executions"] = [self.execution("/server-test", "a")]
        plans[3][0]["executions"] = [self.execution("/gpu-test", "d")]
        for shard in (1, 2, 3):
            payloads[shard]["objects"][0]["sha256"] = "e"*64
            payloads[shard]["objects"][0]["bytes"] = 72
        payloads[3]["objects"][1].update(sha256="d"*64, bytes=80)
        self.bind(payloads, plans)
        return payloads, plans

    @staticmethod
    def execution(path, digest):
        return dict(executable=path, executable_sha256_before=digest*64, executable_sha256_after=digest*64)

    @staticmethod
    def bind(payloads, plans):
        for shard, (payload, plan) in enumerate(zip(payloads, plans)):
            runtime = [dict((key, row[key]) for key in ("path", "sha256", "bytes"))
                       for row in payload["objects"] if not row["profile"]["test"]]
            payload["runtime_objects_before"] = json.loads(json.dumps(runtime))
            payload["runtime_objects_after"] = json.loads(json.dumps(runtime))
            paths = {entry["executable"] for group in plan for entry in group["executions"]} | {row["path"] for row in runtime}
            payload["object_bundle"] = dict(objects=[{key: row[key] for key in ("path", "sha256", "bytes")}
                for row in payload["objects"] if shard == 0 or row["path"] in paths])

    def select(self, payloads, plans):
        with patch.object(verify, "check_test_artifact_profiles"):
            return verify.ci_execution_object_selection(payloads, plans)

    def test_distinct_executed_objects_and_child_copies_keep_their_own_sizes(self):
        payloads, plans = self.fixture()
        plans[0][0]["executions"].append(self.execution("/gpu-test", "b"))
        payloads[2]["objects"][2].update(sha256="f"*64, bytes=96)
        self.bind(payloads, plans)
        before = json.dumps(payloads)
        selected, owners = self.select(payloads, plans)
        actual = {(r["original_path"], r["sha256"], r["bytes"], owners[r["path"]]) for r in selected}
        self.assertEqual(actual, {("/server-test", "a"*64, 64, 0), ("/gpu-test", "b"*64, 64, 0),
            ("/gpu-test", "d"*64, 80, 3), ("/worker", "c"*64, 64, 0), ("/worker", "f"*64, 96, 2)})
        self.assertEqual(len({r["path"] for r in selected}), len(selected))
        self.assertTrue(all(r["path"] == r["original_path"] if owners[r["path"]] == 0 else
                            r["path"] == r["original_path"]+f".ci-shard{owners[r['path']]}-{r['sha256']}" for r in selected))
        self.assertEqual(json.dumps(payloads), before)

    def test_missing_or_wrong_runtime_object_never_qualifies_a_passing_execution(self):
        for defect in ("missing", "wrong_bundle", "wrong_before", "wrong_after", "extra_bundle",
                       "missing_child", "child_before", "child_after", "child_roster", "leader_extra", "duplicate_bundle"):
            with self.subTest(defect=defect):
                payloads, plans = self.fixture()
                if defect == "missing": payloads[3].pop("object_bundle")
                elif defect == "wrong_bundle": payloads[3]["object_bundle"]["objects"][0]["sha256"] = "b"*64
                elif defect == "extra_bundle": payloads[3]["object_bundle"]["objects"].append(payloads[0]["object_bundle"]["objects"][0])
                elif defect == "missing_child": payloads[1]["object_bundle"]["objects"].clear()
                elif defect in ("child_before", "child_after"):
                    payloads[1]["runtime_objects_"+defect.removeprefix("child_")][0]["sha256"] = "f"*64
                elif defect == "child_roster": payloads[1]["runtime_objects_before"].clear()
                elif defect == "leader_extra": payloads[0]["object_bundle"]["objects"].append(dict(path="/foreign", sha256="f"*64, bytes=64))
                elif defect == "duplicate_bundle": payloads[0]["object_bundle"]["objects"].append(payloads[0]["object_bundle"]["objects"][0])
                else: plans[3][0]["executions"][0]["executable_sha256_"+defect.removeprefix("wrong_")] = "b"*64
                with self.assertRaises(ValueError): self.select(payloads, plans)

    def test_compiler_metadata_rosters_and_digest_size_consistency_remain_strict(self):
        for defect in ("bytes", "features", "target", "package", "profile", "missing_root", "duplicate", "extra", "auxiliary", "roster"):
            with self.subTest(defect=defect):
                payloads, plans = self.fixture()
                if defect == "bytes": payloads[2]["objects"][0]["bytes"] += 1  # Same digest as shard one.
                elif defect == "features": payloads[1]["objects"][0]["features"] = ["foreign"]
                elif defect == "target": payloads[1]["objects"][0]["target"] = {"name": "foreign"}
                elif defect == "package": payloads[1]["objects"][0]["package_id"] = "foreign"
                elif defect == "profile": payloads[1]["objects"][0]["profile"] = {"test": False}
                elif defect == "missing_root": payloads[1]["baseline_objects"].pop()
                elif defect == "duplicate": payloads[1]["objects"].append(payloads[1]["objects"][0])
                elif defect == "extra": payloads[1]["objects"].append(dict(payloads[1]["objects"][0], path="/extra"))
                elif defect == "auxiliary": payloads[1]["finalization"] = {"foreign": True}
                else: plans[1][0]["test_executables"].pop()
                with self.assertRaises(ValueError): self.select(payloads, plans)

    def test_distinct_physical_copies_map_to_their_original_owner_bodies(self):
        payloads, plans = self.fixture()
        selected, owners = self.select(payloads, plans)
        directories = [Path(f"/shard{index}") for index in range(4)]
        def unpack(directory, payload, temporary):
            return {row["path"]: directory / str(index) for index, row in enumerate(payload["object_bundle"]["objects"])}
        output = io.StringIO()
        with redirect_stdout(output), \
                patch.object(verify, "ci_object_directory", side_effect=lambda prefix: nullcontext(Path("/unpack"))), \
                patch.object(verify, "ci_unpack_objects", side_effect=unpack) as decoder, \
                patch.object(verify.shutil, "disk_usage", return_value=type("Disk", (), {"free": 64 * 1024**3})()):
            with verify.ci_selected_object_mapping(directories, payloads, owners, selected) as mapping:
                gpu = [row for row in selected if row["original_path"] == "/gpu-test"]
                self.assertEqual(len(gpu), 2)
                self.assertEqual({mapping[row["path"]] for row in gpu}, {Path("/shard0/1"), Path("/shard3/0")})
        self.assertCountEqual([call.args[0] for call in decoder.call_args_list], [directories[0], directories[3]])
        records = CiStageTiming.markers(output)
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["stage"], "selected_object_decode")
        self.assertEqual(records[0]["selected_owners"], 2)
        self.assertEqual(records[0]["outcome"], "returned")

    def test_two_way_decode_batches_join_before_yield_and_cleanup(self):
        payloads = [{"object_bundle": {"objects": [{"path": f"/object{i}", "bytes": 64}]}}
                    for i in range(4)]
        owners = {f"/alias{i}": i for i in range(4)}
        selected = [{"path": f"/alias{i}", "original_path": f"/object{i}"} for i in range(4)]
        barriers = [threading.Barrier(2), threading.Barrier(2)]
        lock = threading.Lock(); active = set(); completed = set(); workspaces = []
        def unpack(directory, payload, work):
            index = int(directory.name)
            with lock:
                if index >= 2:
                    self.assertTrue({0, 1} <= completed)
                active.add(index); workspaces.append(work)
                self.assertLessEqual(len(active), 2)
            barriers[index // 2].wait(timeout=5)
            target = work / "object-0000.elf"; target.write_bytes(bytes([index]))
            with lock:
                active.remove(index); completed.add(index)
            return {f"/object{index}": target}
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(verify.tempfile, "tempdir", temporary), \
                patch.object(verify.shutil, "disk_usage", return_value=type("Disk", (), {"free": 64 * 1024**3})()), \
                patch.object(verify, "ci_unpack_objects", side_effect=unpack):
            with verify.ci_selected_object_mapping([Path(str(i)) for i in range(4)], payloads, owners, selected) as mapping:
                self.assertEqual(completed, set(range(4)))
                self.assertFalse(active)
                for i in range(4):
                    self.assertEqual(mapping[f"/alias{i}"].read_bytes(), bytes([i]))
            self.assertTrue(all(not work.exists() for work in workspaces))

    def test_batch_admission_refuses_combined_expansion_before_decode(self):
        payloads = [{"object_bundle": {"objects": [{"path": f"/object{i}", "bytes": 64}]}}
                    for i in range(2)]
        floor = 8 * 1024**3 + 8 * 1024**2
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(verify.tempfile, "tempdir", temporary), \
                patch.object(verify.shutil, "disk_usage", return_value=type("Disk", (), {"free": floor + 255})()), \
                patch.object(verify, "ci_unpack_objects") as decode:
            with self.assertRaisesRegex(ValueError, "batch initial SSD"):
                with verify.ci_selected_object_mapping([Path("0"), Path("1")], payloads, {"/second": 1}, []):
                    self.fail("insufficient concurrent expansion yielded")
            decode.assert_not_called()
            self.assertEqual(list(Path(temporary).iterdir()), [])

    def test_parallel_decode_failure_preserves_every_live_consumer_workspace(self):
        payloads = [{"object_bundle": {"objects": [{"path": f"/object{i}", "bytes": 64}]}}
                    for i in range(2)]
        barrier = threading.Barrier(2); workspaces = []; lock = threading.Lock()
        def unpack(directory, payload, work):
            (work / "object-0000.elf").write_bytes(b"owned")
            with lock:
                workspaces.append(work)
            barrier.wait(timeout=5)
            error = RuntimeError("binary consumer still active")
            error.preserve_profile_workspace = work
            raise error
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(verify.tempfile, "tempdir", temporary), \
                patch.object(verify.shutil, "disk_usage", return_value=type("Disk", (), {"free": 64 * 1024**3})()), \
                patch.object(verify, "ci_unpack_objects", side_effect=unpack):
            with self.assertRaisesRegex(RuntimeError, "binary consumer still active") as raised:
                with verify.ci_selected_object_mapping([Path("0"), Path("1")], payloads, {"/second": 1}, []):
                    self.fail("failed decoder yielded a mapping")
            self.assertEqual(set(raised.exception.preserve_profile_workspaces), set(workspaces))
            self.assertEqual(len(workspaces), 2)
            self.assertTrue(all((work / "object-0000.elf").read_bytes() == b"owned" for work in workspaces))
            self.assertEqual(sum("cleanup refused" in note for note in raised.exception.__notes__), 2)

    def test_export_alias_cannot_shadow_a_real_compiler_object(self):
        payloads, plans = self.fixture()
        collision = "/gpu-test.ci-shard3-" + "d"*64
        for payload, plan in zip(payloads, plans):
            payload["objects"][0]["path"] = collision
            payload["objects"][0]["target"]["name"] = collision
            payload["baseline_objects"][0] = collision
            plan[0]["test_executables"][0] = collision
            for entry in plan[0]["executions"]:
                if entry["executable"] == "/server-test": entry["executable"] = collision
        self.bind(payloads, plans)
        with self.assertRaisesRegex(ValueError, "alias collision"):
            self.select(payloads, plans)

    def test_follower_writer_retains_child_closure_and_rejects_changed_runtime_bytes(self):
        payloads, plans = self.fixture()
        payload = payloads[3]
        artifacts = [dict(row, executable=row["path"]) for row in payload["objects"]]
        cards = {row["path"]: {key: row[key] for key in ("path", "sha256", "bytes")}
                 for row in payload["objects"]}
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory/"headless-build.stdout").write_text("retained complete Cargo graph")
            (directory/"headless-test-groups.json").write_text(json.dumps(plans[3]))
            with patch.object(verify, "ci_execution_shard", return_value=(3, 4)), \
                    patch.object(verify, "shard_object_card", side_effect=lambda path: dict(cards[path])), \
                    patch.object(verify, "cargo_build_rows", return_value=artifacts), \
                    patch.object(verify, "production_sources", return_value={}), \
                    patch.object(verify, "profile_plan", return_value={"headless": ({}, [])}), \
                    patch.object(verify, "profile_package_metadata", return_value={}), \
                    patch.object(verify, "check_test_artifact_profiles"), \
                    patch.object(verify, "bundle_shard_objects", side_effect=lambda path, objects: dict(objects=objects)) as bundle:
                verify.write_execution_shard("headless", directory, artifacts, {}, "compiler", {},
                    runtime_objects_before=payload["runtime_objects_before"])
                result = json.loads((directory/"shard-execution.json").read_text())
                self.assertEqual({row["path"] for row in result["object_bundle"]["objects"]}, {"/gpu-test", "/worker"})
                self.assertEqual(result["runtime_objects_before"], result["runtime_objects_after"])
                bundle.reset_mock()
                cards["/worker"] = dict(cards["/worker"], sha256="f"*64, bytes=96)
                with self.assertRaisesRegex(ValueError, "changed during runtime"):
                    verify.write_execution_shard("headless", directory, artifacts, {}, "compiler", {},
                        runtime_objects_before=payload["runtime_objects_before"])
                bundle.assert_not_called()

    def test_child_snapshot_hashes_actual_bytes_and_refuses_duplicate_paths(self):
        with tempfile.TemporaryDirectory() as temporary:
            child = Path(temporary)/"child"; child.write_bytes(b"\x7fELFfirst")
            harness = Path(temporary)/"harness"; harness.write_bytes(b"\x7fELFtest")
            rows = [dict(executable=str(child), profile={"test": False}),
                    dict(executable=str(harness), profile={"test": True})]
            with patch.object(verify, "ci_object_guard"):
                before = verify.ci_runtime_object_cards(rows)
                child.write_bytes(b"\x7fELFsecond-and-longer")
                after = verify.ci_runtime_object_cards(rows)
            self.assertEqual([r["path"] for r in before], [str(child)])
            self.assertNotEqual(before[0]["sha256"], after[0]["sha256"])
            self.assertNotEqual(before[0]["bytes"], after[0]["bytes"])
            with self.assertRaisesRegex(ValueError, "duplicate"):
                verify.ci_runtime_object_cards([rows[0], rows[0]])

    def test_only_authenticated_refreshed_renderer_three_uses_current_identity(self):
        old = dict(source=dict(commit="a"*40, tree="b"*40), run="profiles-ci-1-1", inputs={"old": "a"}, changed={})
        current = dict(source=dict(commit="c"*40, tree="d"*40), run="profiles-ci-2-1", inputs={"new": "b"}, changed={})
        refresh = dict(profile="renderer", shard=3, role="verify-core-renderer (3)", source_sha="c"*40,
                       current_tree="d"*40, run_name=current["run"], index_sha256="e"*64)
        proof = dict(cohort="core", index_sha256={"renderer": {"3": "e"*64}}, recovery={"refresh": refresh})
        for name in ("headless", "renderer"):
            for shard in range(4):
                self.assertIs(verify.ci_execution_shard_origin(name, shard, proof, old, current),
                              current if (name, shard) == ("renderer", 3) else old)
        for key, value in (("shard", True), ("shard", 2), ("source_sha", "f"*40), ("current_tree", "f"*40),
                           ("run_name", old["run"]), ("index_sha256", "f"*64)):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                verify.ci_execution_shard_origin("renderer", 3, dict(proof, recovery={"refresh": dict(refresh, **{key: value})}), old, current)
        with self.assertRaises(ValueError):
            verify.ci_execution_shard_origin("renderer", 3, dict(proof, cohort="companion"), old, current)


class CiRecoveryProjection(unittest.TestCase):
    def fixture(self, directory):
        source = directory / "crates/demo/src/lib.rs"
        source.parent.mkdir(parents=True); source.write_bytes(b"pub fn retained() {}\n")
        current = dict(commit="b"*40, tree="c"*40)
        proof = dict(source_sha="a"*40, recovery=dict(
            producer=dict(source_sha="a"*40, run_name="profiles-ci-11-1", coverage_base="d"*40),
            source_equivalence=dict(baseline_commit="a"*40, baseline_tree="e"*40,
                candidate_commit=current["commit"], candidate_tree=current["tree"],
                changes={"scripts/verify.py": {"before": ["100644", "1"*40], "after": ["100644", "2"*40]}})))
        original = b"original verifier\n"
        entries = b"100644 blob "+b"3"*40+b"\tcrates/demo/src/lib.rs\0"+b"100644 blob "+b"1"*40+b"\tscripts/verify.py\0"
        def command(argv, **kwargs):
            if argv[1:3] == ["rev-parse", "a"*40+"^{tree}"]:
                return subprocess.CompletedProcess(argv, 0, "e"*40+"\n")
            if argv[1:3] == ["ls-tree", "-rz"]:
                return subprocess.CompletedProcess(argv, 0, entries)
            if argv[1:3] == ["show", "a"*40+":scripts/verify.py"]:
                return subprocess.CompletedProcess(argv, 0, original)
            if argv[1:3] == ["cat-file", "-e"]:
                return subprocess.CompletedProcess(argv, 0, b"")
            if argv[:4] == ["git", "-c", "core.quotepath=false", "diff"]:
                self.assertEqual(argv[-4:], ["d"*40, "a"*40, "--", "*.rs"])
                return subprocess.CompletedProcess(argv, 0, b"--- a/crates/demo/src/lib.rs\n+++ b/crates/demo/src/lib.rs\n@@ -0,0 +1 @@\n+pub fn retained() {}\n")
            raise AssertionError(argv)
        return source, current, proof, original, command

    def test_original_git_source_and_changed_lines_remain_distinct_from_current_caller(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary); source, current, proof, original, command = self.fixture(directory)
            inputs = {"scripts/verify.py": "f"*64}
            with patch.object(verify, "ROOT", directory), patch.object(verify, "run", side_effect=command), patch.object(verify.profile_process, "remaining_budget"):
                result = verify.ci_recovery_projection(proof, current, inputs)
            self.assertEqual(result["source"]["commit"], "a"*40)
            self.assertEqual(result["source"]["tree"], "e"*40)
            self.assertEqual(result["source"]["files"], 2)
            self.assertEqual(result["source"]["bytes"], len(original)+source.stat().st_size)
            self.assertEqual(result["inputs"], {"scripts/verify.py": hashlib.sha256(original).hexdigest()})
            self.assertEqual(result["changed"], {"crates/demo/src/lib.rs": [1]})
            self.assertEqual(result["run"], "profiles-ci-11-1")
            self.assertEqual(current["commit"], "b"*40)
            self.assertEqual(inputs, {"scripts/verify.py": "f"*64})
            self.assertIs(result["proof"], proof)

    def test_recovery_refuses_wrong_current_source_and_unbound_coverage_input(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary); _, current, proof, _, command = self.fixture(directory)
            with patch.object(verify, "ROOT", directory), patch.object(verify, "run", side_effect=command), patch.object(verify.profile_process, "remaining_budget"):
                with self.assertRaisesRegex(ValueError, "checkout differs"):
                    verify.ci_recovery_projection(proof, dict(current, commit="f"*40), {})
                with self.assertRaisesRegex(ValueError, "input roster"):
                    verify.ci_recovery_projection(proof, current, {"invented-input": "0"*64})
                proof["recovery"]["producer"]["coverage_base"] = "0"*40
                with self.assertRaisesRegex(ValueError, "concrete coverage base"):
                    verify.ci_recovery_projection(proof, current, {})

    def test_normal_aggregation_does_not_project_or_read_git(self):
        with patch.object(verify, "run") as command:
            self.assertIsNone(verify.ci_recovery_projection({}, {"commit": "a"*40}, {}))
        command.assert_not_called()


class CiStageTiming(unittest.TestCase):
    @staticmethod
    def markers(output):
        return [json.loads(line.removeprefix("GZ_CI_STAGE_TIMING "))
                for line in output.getvalue().splitlines() if line.startswith("GZ_CI_STAGE_TIMING ")]

    def test_fixed_stage_timings_preserve_success_failure_and_do_not_log_exception_details(self):
        sentinel = object()
        for failure in (None, ValueError("secret URL/token/body"), KeyboardInterrupt("private detail")):
            with self.subTest(failure=type(failure).__name__):
                output = io.StringIO()
                with redirect_stdout(output), patch.object(verify.time, "monotonic", side_effect=[20.0, 23.25]):
                    def operation():
                        with verify.ci_stage_timing("raw_merge", profile="headless"):
                            if failure is not None:
                                raise failure
                            return sentinel
                    if failure is None:
                        self.assertIs(operation(), sentinel)
                    else:
                        with self.assertRaises(type(failure)) as raised:
                            operation()
                        self.assertIs(raised.exception, failure)
                self.assertEqual(self.markers(output), [dict(stage="raw_merge", profile="headless",
                    elapsed_seconds=3.25, outcome="returned" if failure is None else "raised")])
                self.assertNotIn("secret", output.getvalue())
                self.assertNotIn("private", output.getvalue())

    def test_timing_opt_out_and_broken_output_preserve_operation_semantics(self):
        output = io.StringIO()
        with redirect_stdout(output), patch.object(verify.time, "monotonic") as clock:
            with verify.ci_stage_timing("raw_merge", enabled=False):
                pass
            clock.assert_not_called()
        self.assertEqual(output.getvalue(), "")
        class BrokenOutput:
            def write(self, value):
                raise OSError("private sink detail")
            def flush(self):
                raise OSError("private sink detail")
        for failure in (None, RuntimeError("original failure")):
            with self.subTest(failure=failure), redirect_stdout(BrokenOutput()):
                if failure is None:
                    with verify.ci_stage_timing("decoded_object_validation"):
                        pass
                else:
                    with self.assertRaises(RuntimeError) as raised:
                        with verify.ci_stage_timing("decoded_object_validation"):
                            raise failure
                    self.assertIs(raised.exception, failure)

        for readings in ([OSError("private clock"), 20], [20, OSError("private clock")],
                         [20, 19], [20, float("nan")], [20, float("inf")], [None, 20]):
            for failure in (None, RuntimeError("original operation")):
                output = io.StringIO()
                with self.subTest(readings=readings, failure=failure), redirect_stdout(output), \
                        patch.object(verify.time, "monotonic", side_effect=readings):
                    if failure is None:
                        with verify.ci_stage_timing("raw_merge"):
                            pass
                    else:
                        with self.assertRaises(RuntimeError) as raised:
                            with verify.ci_stage_timing("raw_merge"):
                                raise failure
                        self.assertIs(raised.exception, failure)
                self.assertEqual(output.getvalue(), "")

    def test_timing_rejects_arbitrary_labels_profiles_and_unbounded_owner_counts(self):
        for kwargs in (dict(stage="https://secret.invalid/token"),
                       dict(stage="raw_merge", profile="secret"),
                       dict(stage="selected_object_decode", selected_owners=True),
                       dict(stage="selected_object_decode", selected_owners=-1),
                       dict(stage="selected_object_decode", selected_owners=5)):
            output = io.StringIO()
            with self.subTest(kwargs=kwargs), redirect_stdout(output), self.assertRaises(ValueError):
                with verify.ci_stage_timing(**kwargs):
                    self.fail("invalid timing metadata admitted the operation")
            self.assertEqual(output.getvalue(), "")

    def test_coverage_markers_enclose_actual_commands_without_claiming_audit_acceptance(self):
        for defect in (None, "merge", "json", "lcov", "audit", "audit_nonzero", "coverage", "local"):
            with self.subTest(defect=defect), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary).resolve(); (root / "raw").mkdir()
                (root / "raw/input.profraw").write_bytes(b"original RAW")
                source = root / "src/lib.rs"; source.parent.mkdir(); source.write_text("fn f() {}")
                binary = root / "controlled.elf"; binary.write_bytes(b"\x7fELForiginal coverage object")
                report = {"data": [{"files": [{"filename": str(source), "summary": {"lines": {"count": 1}}}]}]}
                output = io.StringIO(); elapsed = [0.0]; observed = []
                original = RuntimeError("private command detail")
                def command(argv, **kwargs):
                    label = "merge" if "merge" in argv else "lcov" if "-format=lcov" in argv else "json"
                    # Each previous operation has already emitted its own completed marker;
                    # the current marker cannot be emitted before its command returns.
                    self.assertEqual(len(self.markers(output)), 0 if defect == "local" else len(observed))
                    observed.append(label); elapsed[0] += 2
                    if label == defect: raise original
                    if label == "json": kwargs["stdout"].write(json.dumps(report))
                    return subprocess.CompletedProcess(argv, 0, b"SF:controlled\nDA:1,1\nend_of_record\n", b"")
                def audit(argv, **kwargs):
                    self.assertEqual(len(self.markers(output)), 0 if defect == "local" else 3)
                    observed.append("audit"); elapsed[0] += 2
                    if defect == "audit": raise original
                    return subprocess.CompletedProcess(argv, 9 if defect == "audit_nonzero" else 0)
                def coverage(*args):
                    self.assertEqual(len(self.markers(output)), 0 if defect == "local" else 4)
                    observed.append("coverage"); elapsed[0] += 3
                    if defect == "coverage": raise original
                    return {"workspace": {}}
                with ExitStack() as stack:
                    stack.enter_context(redirect_stdout(output))
                    stack.enter_context(redirect_stderr(io.StringIO()))
                    stack.enter_context(patch.object(verify, "ROOT", root))
                    stack.enter_context(patch.object(verify.time, "monotonic", side_effect=lambda: elapsed[0]))
                    stack.enter_context(patch.object(verify, "run", side_effect=command))
                    stack.enter_context(patch.object(verify.profile_process, "call", side_effect=audit))
                    stack.enter_context(patch.object(verify, "owned_coverage", return_value=(report, "controlled LCOV")))
                    stack.enter_context(patch.object(verify, "check_coverage", side_effect=coverage))
                    stack.enter_context(patch.object(verify, "check_changed_coverage", return_value={}))
                    stack.enter_context(patch.object(verify, "check_test_artifact_profiles"))
                    def finish():
                        return verify.finish_profile_coverage("headless", {"fixture": {source}}, [], root,
                            {}, root, "controlled compiler", [str(binary)], [dict(executable=str(binary))], {}, None, {}, None, None, None,
                            None, root / "auditor", None, None,
                            coverage_objects=None if defect == "local" else {str(binary): binary}, package_profiles={})
                    if defect in (None, "local"):
                        actual, zero = finish()
                        self.assertIs(actual, report); self.assertEqual(zero, frozenset())
                        evidence = json.loads((root / "evidence.json").read_text())
                        self.assertEqual(evidence["objects"][0]["sha256"], hashlib.sha256(binary.read_bytes()).hexdigest())
                    elif defect == "audit_nonzero":
                        with self.assertRaises(subprocess.CalledProcessError) as raised: finish()
                        self.assertEqual(raised.exception.returncode, 9)
                    else:
                        with self.assertRaises(RuntimeError) as raised: finish()
                        self.assertIs(raised.exception, original)
                labels = dict(merge="raw_merge", json="json_export", lcov="lcov_export", audit="production_audit",
                              coverage="strict_coverage_validation")
                records = self.markers(output)
                if defect == "local":
                    self.assertEqual(records, [])
                else:
                    expected_stages = [labels[name] for name in observed]
                    if defect in (None, "audit_nonzero"): expected_stages += ["object_evidence_hashing"]
                    self.assertEqual([r["stage"] for r in records], expected_stages)
                    self.assertTrue(all(r["elapsed_seconds"] == (3.0 if r["stage"] == "strict_coverage_validation"
                        else 0.0 if r["stage"] == "object_evidence_hashing" else 2.0)
                        and r["profile"] == "headless" for r in records))
                    self.assertEqual([r["outcome"] for r in records], ["returned"] * (len(records) - 1)
                        + ["raised" if defect in ("merge", "json", "lcov", "audit", "coverage") else "returned"])
                self.assertNotIn("private command detail", output.getvalue())

    def test_real_archive_boundaries_record_digest_extraction_and_decompress_failures(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary).resolve()
            body = b"\x7fELFtiny controlled object"
            plain = root / "plain.tar"
            with tarfile.open(plain, "w") as stream:
                member = tarfile.TarInfo("object-0000.elf")
                member.size = len(body); member.mode = 0o500
                stream.addfile(member, io.BytesIO(body))
            archive = root / "objects.tar.zst"; archive.write_bytes(b"controlled compressed input")
            payload = dict(object_bundle=dict(file=archive.name, bytes=archive.stat().st_size,
                sha256=hashlib.sha256(archive.read_bytes()).hexdigest(), objects=[dict(
                    path="/original/object", member="object-0000.elf", bytes=len(body),
                    sha256=hashlib.sha256(body).hexdigest())]))
            original_run = verify.profile_process.run
            for defect in (None, "archive_digest", "decompress", "member_digest"):
                with self.subTest(defect=defect):
                    modified = json.loads(json.dumps(payload))
                    if defect == "archive_digest": modified["object_bundle"]["sha256"] = "0" * 64
                    if defect == "member_digest": modified["object_bundle"]["objects"][0]["sha256"] = "0" * 64
                    def decompress(command, **kwargs):
                        source = ("import shutil,sys; shutil.copyfileobj(open(sys.argv[1],'rb'),sys.stdout.buffer); "
                                  "sys.stdout.buffer.flush(); sys.exit(int(sys.argv[2]))")
                        kwargs["termination_grace"] = .1
                        return original_run([sys.executable, "-c", source, str(plain),
                                             "7" if defect == "decompress" else "0"], **kwargs)
                    output = io.StringIO(); work = None
                    with redirect_stdout(output), patch.object(verify, "ci_object_guard"), \
                            patch.object(verify.profile_process, "remaining_budget", return_value=120), \
                            patch.object(verify.profile_process, "run", side_effect=decompress) as decompressor, \
                            patch.object(verify.shutil, "disk_usage", return_value=shutil._ntuple_diskusage(2**40, 0, 2**40)):
                        with verify.ci_object_directory("gz-ci-timing-test-") as work:
                            if defect is None:
                                mapping = verify.ci_unpack_objects(root, modified, work)
                                self.assertEqual(mapping["/original/object"].read_bytes(), body)
                                self.assertFalse((work / "objects.tar").exists())
                            else:
                                expected = subprocess.CalledProcessError if defect == "decompress" else ValueError
                                with self.assertRaises(expected): verify.ci_unpack_objects(root, modified, work)
                    self.assertFalse(work.exists())
                    records = self.markers(output)
                    stages = [row["stage"] for row in records]
                    expected = ["object_archive_authentication"]
                    if defect != "archive_digest": expected += ["object_stream_decode"]
                    self.assertEqual(stages, expected)
                    expected_outcomes = (["raised"] if defect == "archive_digest" else
                        ["returned", "returned" if defect is None else "raised"])
                    self.assertEqual([row["outcome"] for row in records], expected_outcomes)
                    self.assertEqual(decompressor.call_count, 0 if defect == "archive_digest" else 1)
                    self.assertTrue(all(row["elapsed_seconds"] >= 0 for row in records))


class CiStreamingObjects(unittest.TestCase):
    body = b"\x7fELFcontrolled streamed object"

    def archive(self, defect=None):
        output = io.BytesIO()
        with tarfile.open(fileobj=output, mode="w", format=tarfile.PAX_FORMAT) as stream:
            if defect != "missing":
                member = tarfile.TarInfo("../outside" if defect == "traversal" else "object-0000.elf")
                member.mode = 0o444 if defect == "mode" else 0o500
                member.size = len(self.body)
                if defect in ("symlink", "hardlink"):
                    member.type = tarfile.SYMTYPE if defect == "symlink" else tarfile.LNKTYPE
                    member.linkname = "/outside"; member.size = 0
                elif defect == "sparse": member.pax_headers = {"GNU.sparse.map": "0,1", "GNU.sparse.size": "1"}
                elif defect == "pax": member.pax_headers = {"unreviewed": "value"}
                elif defect == "pax_size": member.pax_headers = {"mtime": "1" * 4097}
                elif defect == "valid_pax": member.pax_headers = {"mtime": "1.5", "atime": "2.5", "ctime": "3.5"}
                elif defect == "size": member.size -= 1
                stream.addfile(member, io.BytesIO(self.body))
                if defect in ("duplicate", "extra"):
                    member.name = "object-0000.elf" if defect == "duplicate" else "foreign.elf"
                    stream.addfile(member, io.BytesIO(self.body))
        body = output.getvalue()
        if defect == "truncated_body": return body[:512+len(self.body)-1]
        if defect == "missing_end": return body[:1024]
        if defect == "one_end_block": return body[:1536]
        if defect == "bad_header": return body[:1024] + b"x" * 512 + body[1536:]
        if defect == "unaligned_end": return body[:-1]
        if defect == "nonzero_tail": return body + b"x" + b"\0" * 511
        if defect == "oversize_padding": return body + b"\0" * (9*1024**2)
        return body

    def decode(self, root, expanded, *, exit_code=0, stream_limit=None):
        plain = root / "input.tar"; plain.write_bytes(expanded)
        archive = root / "objects.tar.zst"; archive.write_bytes(b"authenticated compressed fixture")
        payload = dict(object_bundle=dict(file=archive.name, bytes=archive.stat().st_size,
            sha256=hashlib.sha256(archive.read_bytes()).hexdigest(), objects=[dict(path="/original/object",
                member="object-0000.elf", bytes=len(self.body), sha256=hashlib.sha256(self.body).hexdigest())]))
        original_run = verify.profile_process.run
        def decoder(command, **kwargs):
            self.assertTrue("-c" in command or "--stdout" in command)
            self.assertNotIn("-o", command)
            self.assertEqual(kwargs["stdout_limit"], len(self.body)+8*1024**2)
            if stream_limit is not None: kwargs["stdout_limit"] = stream_limit
            kwargs["termination_grace"] = .1
            source = ("import shutil,sys; "
                      "shutil.copyfileobj(open(sys.argv[1],'rb'),sys.stdout.buffer); "
                      "sys.stdout.buffer.flush(); sys.exit(int(sys.argv[2]))")
            return original_run([sys.executable, "-c", source, str(plain), str(exit_code)], **kwargs)
        work = None
        try:
            with redirect_stdout(io.StringIO()), patch.object(verify, "ci_object_guard"), \
                    patch.object(verify.shutil, "disk_usage", return_value=shutil._ntuple_diskusage(2**40, 0, 2**40)), \
                    patch.object(verify.tempfile, "tempdir", str(root)), \
                    patch.object(verify.profile_process, "run", side_effect=decoder):
                with verify.ci_object_directory("gz-ci-stream-test-") as work:
                    mapping = verify.ci_unpack_objects(root, payload, work)
                    self.assertFalse((work / "objects.tar").exists())
                    self.assertEqual(set(mapping), {"/original/object"})
                    target = mapping["/original/object"]
                    self.assertEqual(target.stat().st_mode & 0o777, 0o500)
                    return target.read_bytes()
        finally:
            if work is not None: self.assertFalse(work.exists())
            self.assertFalse((root / "outside").exists())
            self.assertEqual(archive.read_bytes(), b"authenticated compressed fixture")

    def test_streamed_object_equivalence_and_decoder_nonzero_after_valid_tar_eof(self):
        for exit_code, kind in ((0, None), (0, "valid_pax"), (9, None)):
            with self.subTest(exit_code=exit_code, kind=kind), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary).resolve()
                if exit_code == 0:
                    self.assertEqual(self.decode(root, self.archive(kind)), self.body)
                else:
                    with self.assertRaises(subprocess.CalledProcessError) as raised:
                        self.decode(root, self.archive(), exit_code=exit_code)
                    self.assertEqual(raised.exception.returncode, exit_code)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary).resolve(); original = RuntimeError("consumer still owns one workspace")
            with patch.object(verify.tempfile, "tempdir", str(root)):
                with self.assertRaises(RuntimeError) as raised:
                    with verify.ci_object_directory("outer-") as outer:
                        with verify.ci_object_directory("inner-") as inner:
                            (inner / "object-0000.elf").write_bytes(self.body)
                            original.preserve_profile_workspace = inner
                            raise original
            self.assertIs(raised.exception, original)
            self.assertFalse(outer.exists())
            self.assertEqual((inner / "object-0000.elf").read_bytes(), self.body)
            self.assertTrue(any("cleanup refused" in note for note in original.__notes__))
            (inner / "object-0000.elf").unlink(); inner.rmdir()

    def test_streamed_member_and_end_validation_refuse_malformed_archives(self):
        for defect in ("traversal", "symlink", "hardlink", "sparse", "pax", "pax_size", "size", "mode",
                       "duplicate", "extra", "missing", "truncated_body", "missing_end", "one_end_block",
                       "bad_header", "unaligned_end", "nonzero_tail", "oversize_padding"):
            with self.subTest(defect=defect), tempfile.TemporaryDirectory() as temporary:
                with self.assertRaises((ValueError, RuntimeError, tarfile.TarError, EOFError)):
                    self.decode(Path(temporary).resolve(), self.archive(defect))

    def test_expanded_limit_counts_headers_and_zero_padding_not_only_object_bytes(self):
        expanded = self.archive()
        self.assertGreater(len(expanded), len(self.body))
        for limit in (len(expanded), len(expanded)-1, len(self.body)):
            with self.subTest(limit=limit), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary).resolve()
                if limit == len(expanded):
                    self.assertEqual(self.decode(root, expanded, stream_limit=limit), self.body)
                else:
                    with self.assertRaises((RuntimeError, ValueError)):
                        self.decode(root, expanded, stream_limit=limit)


class CiCostAwareOwnership(unittest.TestCase):
    @staticmethod
    def unit(index, source="crates/gz-sim-cli/examples/unmeasured.rs", *, module=None, case=None):
        path = Path(source)
        crate = path.parts[1]
        group = "cli" if crate == "gz-sim-cli" and path.parts[2] == "examples" else "primary"
        if crate == "gz-sim-scene" and path.parts[2] == "examples":
            group = "scene"
        kind = "example" if path.parts[2] == "examples" else "lib" if path.name == "lib.rs" else "test"
        target = crate.replace("-", "_") if kind == "lib" else path.stem
        return dict(id=f"{index:064x}", source_sha256="a"*64, index=index,
            executable=f"/unchanged/unit-{index}", logical_module=None, logical_case=None,
            identity=dict(group=group, source=source, module=module, case=case,
                manifest=f"crates/{crate}/Cargo.toml", package=f"path+$SOURCE/crates/{crate}#2.0.0",
                target=target, kind=[kind], features=["retained-feature"]))

    def test_longest_work_is_balanced_without_changing_order_identity_or_payload(self):
        # IDs deliberately share the old hash bucket. The independent numeric
        # oracle includes shard zero's 100-second auxiliary reservation.
        policies = {
            "cli": ("crates/gz-sim-cli/examples/unmeasured.rs", (0,1,2,3), (1,2,3,0,0,3,2,1)),
            "primary": ("crates/gz-sim-scene/tests/unmeasured.rs", (0,2,3,1), (2,3,1,0,0,1,3,2)),
            "scene": ("crates/gz-sim-scene/examples/unmeasured.rs", (0,3,1,2), (3,1,2,0,0,2,1,3)),
        }
        self.assertEqual(verify.CI_GROUP_OWNER_MAP, {group:row[1] for group,row in policies.items()})
        for logical_owner in (1,2,3):
            self.assertEqual({row[1][logical_owner] for row in policies.values()}, {1,2,3})
        for group, (source, owner_map, oracle) in policies.items():
            with self.subTest(group=group):
                self.assertEqual(sorted(owner_map), [0,1,2,3])
                self.assertEqual(owner_map[0], 0)
                units = [self.unit(1+4*i, source) for i in range(8)]
                costs = dict(zip((u["id"] for u in units), (90000,80000,70000,60000,50000,40000,30000,20000)))
                original = json.dumps(units, sort_keys=True)
                expected = dict(zip((u["id"] for u in units), oracle))
                for ordering in (units, list(reversed(units)), units[3:]+units[:3]):
                    with patch.object(verify, "execution_unit_cost", side_effect=lambda u: costs[u["id"]]):
                        assigned = verify.assign_execution_unit_owners(ordering)
                    self.assertEqual([u["id"] for u in assigned], [u["id"] for u in ordering])
                    self.assertEqual({u["id"]:u["owner"] for u in assigned}, expected)
                    for before, after in zip(ordering, assigned):
                        self.assertEqual({k:v for k,v in after.items() if k != "owner"}, before)
                        self.assertIs(type(after["owner"]), int)
                self.assertEqual(json.dumps(units, sort_keys=True), original)
                loads = [10000,0,0,0]
                for unit in units:
                    loads[expected[unit["id"]]] += costs[unit["id"]]
                self.assertEqual(loads, [120000,110000,110000,110000])
                self.assertLess(max(loads), sum(costs.values()) / 2)

    def test_equal_cost_ties_follow_unit_id_and_numeric_shard_not_input_order(self):
        for source, oracle in (
                ("crates/gz-sim-cli/examples/unmeasured.rs", (1,2,3,0,1,2,3,0)),
                ("crates/gz-sim-scene/tests/unmeasured.rs", (2,3,1,0,2,3,1,0)),
                ("crates/gz-sim-scene/examples/unmeasured.rs", (3,1,2,0,3,1,2,0))):
            with self.subTest(source=source):
                units = [self.unit(i, source) for i in range(8)]
                with patch.object(verify, "execution_unit_cost", return_value=10000):
                    assigned = verify.assign_execution_unit_owners(list(reversed(units)))
                    repeated = verify.assign_execution_unit_owners(assigned)
                self.assertEqual({u["id"]:u["owner"] for u in assigned},
                                 {u["id"]:owner for u,owner in zip(units, oracle)})
                self.assertEqual(assigned, repeated)

    def test_unknown_units_keep_positive_cost_and_auxiliary_capacity_without_omission(self):
        self.assertEqual(verify.CI_UNKNOWN_UNIT_COST, 100)
        self.assertEqual(verify.CI_AUXILIARY_RESERVE, 10000)
        units = [self.unit(i) for i in range(4)]
        self.assertEqual([verify.execution_unit_cost(u) for u in units], [100]*4)
        with patch.object(verify.time, "time", side_effect=AssertionError("runtime timing consulted")):
            assigned = verify.assign_execution_unit_owners(units)
        self.assertEqual([u["owner"] for u in assigned], [1,2,3,1])
        self.assertEqual({u["id"] for u in assigned}, {u["id"] for u in units})
        with patch.object(verify, "CI_GROUP_OWNER_MAP", {}), \
                patch.object(verify, "execution_unit_cost", side_effect=AssertionError("empty group scheduled")):
            self.assertEqual(verify.assign_execution_unit_owners([]), [])

    def test_static_costs_match_exact_source_package_target_and_split_case(self):
        case = "tests::feedback_comparison_records_both_native_lanes_and_first_loaded_intervals"
        unit = self.unit(1, "crates/gz-sim-cli/examples/terrain_walk.rs", case=case)
        self.assertEqual(verify.execution_unit_cost(unit), 68209)
        variants = dict(manifest="crates/foreign/Cargo.toml", package="path+$SOURCE/crates/foreign#2.0.0",
                        source="crates/foreign/examples/terrain_walk.rs", target="foreign", kind=["test"],
                        group="primary", module="foreign", case="foreign::"+case)
        for key, value in variants.items():
            wrong = dict(unit, identity=dict(unit["identity"], **{key:value}))
            with self.subTest(key=key):
                self.assertEqual(verify.execution_unit_cost(wrong), 100)
        for package in ("registry+foreign#gz-sim-cli@2.0.0", "path+$SOURCE/crates/gz-sim-cli-other#2.0.0",
                        "path+$SOURCE/crates/gz-sim-cli#2.0.0/extra"):
            wrong = dict(unit, identity=dict(unit["identity"], package=package))
            self.assertEqual(verify.execution_unit_cost(wrong), 100)
        renamed_version = dict(unit, identity=dict(unit["identity"], package="path+$SOURCE/crates/gz-sim-cli#2.2.0"))
        self.assertEqual(verify.execution_unit_cost(renamed_version), 68209)
        # Whole-root estimates must not be charged to every newly split case.
        self.assertEqual(verify.execution_unit_cost(self.unit(2,
            "crates/gz-sim-cli/examples/terrain_walk.rs", case="new::case")), 100)
        self.assertEqual(verify.execution_unit_cost(self.unit(3,
            "crates/gz-sim-cli/examples/anchored_ankle.rs")), 824)
        self.assertEqual(verify.execution_unit_cost(self.unit(8,
            "crates/gz-sim-cli/examples/terrain_walk.rs")), 92581)
        fallback_source = "crates/gz-sim-scene/tests/new_measured_root.rs"
        with patch.dict(verify.PRIMARY_ROOT_WEIGHTS, {fallback_source: 2345}):
            self.assertEqual(verify.execution_unit_cost(self.unit(9, fallback_source)), 2345)
            self.assertEqual(verify.execution_unit_cost(self.unit(10, fallback_source, module="split")), 100)
        foreign_suffix = dict(unit, identity=dict(unit["identity"], source="crates/gz-sim-cli/examples/terrain_walk.txt"))
        self.assertEqual(verify.execution_unit_cost(foreign_suffix), 100)
        self.assertEqual(verify.execution_unit_cost(self.unit(4,
            "crates/gz-sim-scene/tests/walk_heading.rs")), 29405)
        self.assertEqual(verify.execution_unit_cost(self.unit(5,
            "crates/gz-sim-server/src/lib.rs")), 12698)
        self.assertEqual(verify.execution_unit_cost(self.unit(6,
            "crates/gz-sim-scene/examples/garment_grasp.rs")), 20468)
        self.assertEqual(verify.execution_unit_cost(self.unit(7,
            "crates/gz-sim-scene/tests/suites/scene_suite_00.rs", module="unmeasured")), 100)

    def test_refreshed_hosted_costs_keep_new_long_cases_separate_from_their_root(self):
        # v2.4 recorded this case at 158.06s; the old table treated it as 1s.
        source = "crates/gz-sim-cli/examples/terrain_walk.rs"
        case = "coverage_tests::long_support_tests::four_remaining_placements_preserve_both_feet_through_the_last_transfer"
        long_case = self.unit(41, source, case=case)
        short_case = self.unit(42, source, case="new::unmeasured")
        parked = self.unit(43, "crates/gz-sim-cli/examples/parked_spindle.rs")
        impact = self.unit(44, "crates/gz-sim-cli/examples/serial_impact_inertia.rs")
        self.assertEqual([verify.execution_unit_cost(u) for u in (long_case, short_case, parked, impact)],
                         [15806, 100, 26648, 24345])
        # Longest-first placement spreads the three real costly units. The
        # unknown case still executes and does not inherit its whole root cost.
        assigned = verify.assign_execution_unit_owners([short_case, impact, long_case, parked])
        self.assertEqual({u["id"]: u["owner"] for u in assigned},
                         {short_case["id"]: 0, impact["id"]: 2,
                          long_case["id"]: 3, parked["id"]: 1})
        self.assertEqual(len(verify.CI_UNIT_COSTS), 31)

    def test_cost_or_roster_corruption_is_refused_before_assignment(self):
        unit = self.unit(1)
        for cost in (0, -1, True, 1.5, None):
            with self.subTest(cost=cost), patch.object(verify, "execution_unit_cost", return_value=cost), \
                    self.assertRaises(ValueError):
                verify.assign_execution_unit_owners([unit])
        for group in ("foreign", "renderer", "", None):
            wrong = dict(unit, identity=dict(unit["identity"], group=group))
            with self.subTest(group=group), self.assertRaisesRegex(ValueError, "supported execution group"):
                verify.assign_execution_unit_owners([wrong])
        mixed = dict(self.unit(2), identity=dict(unit["identity"], group="primary"))
        for roster in ([unit, unit], [unit, mixed], [self.unit(i) for i in range(1025)]):
            with self.assertRaises(ValueError):
                verify.assign_execution_unit_owners(roster)
