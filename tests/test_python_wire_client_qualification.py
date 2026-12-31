# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Stdlib-only qualifier refusal/retention controls; no server/dependency import."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import signal
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("python_wire_qualification", ROOT / "scripts/qualify-python-wire-client.py")
qualifier = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(qualifier)


class Qualification(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name).resolve()

    def write(self, name, data=b"fixture"):
        path = self.base / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        return path

    def test_verbose_case_blocks_accept_multiline_diagnostics_but_require_final_ok(self):
        text = ('test_a (example.Case.test_a) ... ok\n'
                'test_b (example.Case.test_b)\nDescription of the actual case ... usage: tool --endpoint\n'
                'tool: error: endpoint required\n{"outcome":"unknown"}\nok\n\n'
                '----------------------------------------------------------------------\nRan 2 tests in 0.125s\n\nOK\n')
        result = qualifier.unittest_result(text, 2)
        self.assertEqual(result["cases"], ["example.Case.test_a", "example.Case.test_b"])
        self.assertEqual((result["count"], result["failures"], result["errors"], result["skipped"]), (2, 0, 0, 0))
        for broken in (text.replace('Ran 2', 'Ran 3'), text.replace('\nOK\n', '\nOK (skipped=1)\n'),
                       text.replace('... ok', '... ERROR'), text.replace('example.Case.test_b', 'example.Case.test_a'),
                       text.replace('\nok\n', '\nFAIL\n'), text.replace('\nOK\n', '\nFAILED (errors=1)\n')):
            with self.subTest(text=broken), self.assertRaises(ValueError):
                qualifier.unittest_result(broken, 2)

    def test_child_environment_mismatch_retains_only_key_names_and_value_digests(self):
        expected = {"PATH": "/safe/path", "MISSING": "expected-private", "SAME": "unchanged"}
        actual = {"PATH": "/unexpected/private", "ADDED": "unexpected-secret", "SAME": "unchanged"}
        value = dict(pid=123, starttime=456, uid=1000, pgid=123, sid=123,
                     exe="unexpected-private-executable", cmdline=["unexpected-private-argument"],
                     environment=actual)
        row = {}
        with self.assertRaisesRegex(ValueError, "actual child environment differs"):
            qualifier.retain_child_identity(row, value, expected, 123)
        diagnostic = row["environment_mismatch"]
        self.assertEqual((diagnostic["expected_keys"], diagnostic["actual_keys"],
                          diagnostic["differing_keys"], diagnostic["truncated"]), (3, 3, 3, False))
        entries = {entry["key"]: entry for entry in diagnostic["entries"]}
        self.assertEqual(set(entries), {"PATH", "MISSING", "ADDED"})
        self.assertIsNone(entries["MISSING"]["actual_sha256"])
        self.assertIsNone(entries["ADDED"]["expected_sha256"])
        self.assertEqual(entries["PATH"]["actual_sha256"], hashlib.sha256(actual["PATH"].encode()).hexdigest())
        self.assertEqual(entries["PATH"]["expected_sha256"], hashlib.sha256(expected["PATH"].encode()).hexdigest())
        self.assertEqual(row["observed_process_core"], dict(pid=123, starttime=456, uid=1000, pgid=123, sid=123))
        self.assertNotIn("process", row)
        for secret in [*expected.values(), *actual.values(), value["exe"], *value["cmdline"]]:
            self.assertNotIn(secret, json.dumps(row))

    def test_child_environment_diagnostics_bound_entries_and_hash_unsafe_keys(self):
        unsafe = "\nprivate-key\t"
        actual = {unsafe: "secret", **{f"KEY_{i:03}": "private" for i in range(80)}}
        value = dict(pid=123, starttime=456, uid=1000, pgid=123, sid=123, environment=actual)
        row = {}
        with self.assertRaisesRegex(ValueError, "actual child environment differs"):
            qualifier.retain_child_identity(row, value, {}, 123)
        diagnostic = row["environment_mismatch"]
        self.assertEqual(diagnostic["differing_keys"], 81)
        self.assertTrue(diagnostic["truncated"])
        self.assertEqual(len(diagnostic["entries"]), 64)
        self.assertEqual(diagnostic["entries"][0]["key_sha256"], hashlib.sha256(unsafe.encode()).hexdigest())
        self.assertNotIn("key", diagnostic["entries"][0])
        self.assertNotIn("private", json.dumps(row))
        self.assertNotIn("secret", json.dumps(row))

    def test_exact_child_environment_keeps_identity_and_foreign_session_still_fails(self):
        expected = {"PATH": "/safe/path"}
        value = dict(pid=123, starttime=456, uid=1000, pgid=123, sid=123, environment=dict(expected))
        row = {}
        qualifier.retain_child_identity(row, value, expected, 123)
        self.assertEqual(row, {"process": value})
        row = {}
        with self.assertRaisesRegex(ValueError, "owned child session differs"):
            qualifier.retain_child_identity(row, dict(value, pgid=999), expected, 123)
        self.assertEqual(row, {})

    def test_native_prerequisite_selects_only_actual_retained_non_test_role(self):
        root = self.base / "repo"
        fixture = self.write("repo/examples/m8_diff_drive.sdf")
        directory = root / "artifacts/coverage/rapier-runtime"
        binary = self.write("repo/artifacts/coverage/rapier-runtime/objects/server", b"\x7fELFretained")
        binary.chmod(0o755)
        self.write("repo/artifacts/coverage/rapier-runtime/result.json", b'{"state":"passed"}')
        item = dict(retained_path="objects/server", sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                    cargo_artifact=dict(target=dict(name="gz-sim-rs"), profile=dict(test=False)))
        proof = dict(objects_bound_after_execution=[item])
        validator = SimpleNamespace(validate_evidence=Mock(return_value=proof))
        with patch.object(qualifier, "load_script", return_value=validator):
            selected, actual_validator = qualifier.select_server(root, directory)
        validator.validate_evidence.assert_called_once_with(root, directory)
        self.assertIs(actual_validator, validator)
        self.assertEqual(selected["binary"]["path"], str(binary))
        self.assertEqual(selected["fixture"]["path"], str(fixture))
        for changed in ([], [item, item], [dict(item, cargo_artifact=dict(target=dict(name="gz-sim-rs"), profile=dict(test=True)))],
                        [dict(item, sha256="0"*64)]):
            validator.validate_evidence.return_value = dict(objects_bound_after_execution=changed)
            with patch.object(qualifier, "load_script", return_value=validator), self.assertRaises(ValueError):
                qualifier.select_server(root, directory)

    def test_failed_prerequisite_has_no_build_or_current_binary_fallback(self):
        validator = SimpleNamespace(validate_evidence=Mock(side_effect=ValueError("failed retained proof")))
        with patch.object(qualifier, "load_script", return_value=validator), \
                patch.object(qualifier.subprocess, "Popen") as launch:
            with self.assertRaisesRegex(ValueError, "failed retained proof"):
                qualifier.select_server(self.base, self.base / "proof")
            launch.assert_not_called()

    def baseline(self):
        prefix = self.base / "accepted-prefix"
        server = self.write("accepted-prefix/bin/gz-sim-rs", b"\x7fELFimmutable-v1")
        server.chmod(0o775)
        world = self.write("accepted-prefix/share/gz-sim/m8_diff_drive.sdf", b"exact-m8")
        info = self.write("accepted-prefix/BUILD-INFO", (qualifier.BASELINE + "\nrustc retained\n").encode())
        sums = self.write("accepted-prefix/SHA256SUMS", ''.join(
            qualifier.file_card(path)["sha256"] + "  ./" + path.relative_to(prefix).as_posix() + "\n"
            for path in (server, world)).encode())
        acceptance = self.write("acceptance.json", json.dumps(dict(state="R1_GAZEBO_RUST_1_0_ACCEPTED",
            runtime_commit=qualifier.BASELINE, runtime_tree=qualifier.BASELINE_TREE, all_six_anonymous_downloads_byte_exact=True)).encode())
        server_card = qualifier.file_card(server)
        location = dict(retained_runtime_identity=dict(runtime_commit=qualifier.BASELINE, runtime_tree=qualifier.BASELINE_TREE),
            acceptance=dict(candidate_receipt=qualifier.file_card(acceptance)), old_asset_inventory=dict(accepted=False),
            package=dict(preferred_existing_prefix=str(prefix),
                SHA256SUMS=dict(current_small_file_card=qualifier.file_card(sums)),
                BUILD_INFO=dict(current_small_file_card=qualifier.file_card(info)),
                selected_tools={"bin/gz-sim-rs": dict(recorded_sha256=server_card["sha256"],
                    bytes_observed=server_card["bytes"], mode_observed=server_card["mode"])},
                M8_fixture=dict(installed_card=qualifier.file_card(world))))
        locator = self.write("locator.json", json.dumps(location).encode())
        return prefix, locator, acceptance, location

    def test_explicit_baseline_uses_actual_acceptance_and_exact_manifest_bindings(self):
        prefix, locator, acceptance, location = self.baseline()
        selected, validator = qualifier.select_server(self.base, self.base / "unused", prefix=prefix,
            locator=locator, locator_sha=qualifier.file_card(locator)["sha256"])
        self.assertIsNone(validator)
        self.assertEqual(selected["mode"], "accepted-1.0")
        self.assertEqual(selected["binary"]["sha256"], location["package"]["selected_tools"]["bin/gz-sim-rs"]["recorded_sha256"])
        # The old asset inventory's false flag neither denies final acceptance nor
        # supplies it: the separately bound real acceptance record is mandatory.
        bad = json.loads(acceptance.read_bytes())
        bad["state"] = "DRAFT"
        acceptance.write_text(json.dumps(bad))
        with self.assertRaisesRegex(ValueError, "SHA differs"):
            qualifier.select_server(self.base, self.base / "unused", prefix=prefix,
                locator=locator, locator_sha=qualifier.file_card(locator)["sha256"])

    def test_baseline_refuses_unbound_locator_and_changed_server(self):
        prefix, locator, _, _ = self.baseline()
        with self.assertRaises(ValueError):
            qualifier.select_server(self.base, self.base / "unused", prefix=prefix, locator=locator)
        (prefix / "bin/gz-sim-rs").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "ELF differs"):
            qualifier.select_server(self.base, self.base / "unused", prefix=prefix,
                locator=locator, locator_sha=qualifier.file_card(locator)["sha256"])

    def test_inventory_preserves_real_modes_and_internal_standard_venv_links(self):
        root = self.base / "prefix"
        item = self.write("prefix/venv/lib/module.py")
        item.chmod(0o664)
        (root / "venv/lib64").symlink_to("lib", target_is_directory=True)
        result = qualifier.environment_inventory({"prefix": root})
        self.assertEqual(result["files"]["prefix/venv/lib/module.py"]["mode"], 0o664)
        self.assertEqual(result["symlinks"]["prefix/venv/lib64"]["target"], "lib")
        self.assertNotIn("prefix/venv/lib64/module.py", result["files"])
        (root / "venv/lib64").unlink()
        (root / "venv/lib64").symlink_to(self.base, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "leaves owned root"):
            qualifier.environment_inventory({"prefix": root})
        partial = qualifier.environment_inventory({"prefix": root}, partial=True)
        self.assertEqual(partial["symlinks"]["prefix/venv/lib64"]["target"], str(self.base))

    def test_nonregular_and_oversized_files_are_refused_before_reading(self):
        item = self.write("big", b"1234")
        with self.assertRaises(ValueError):
            qualifier.file_card(item, 3)
        fifo = self.base / "fifo"
        os.mkfifo(fifo)
        with self.assertRaises(ValueError):
            qualifier.file_card(fifo)

    def test_retention_closes_all_ordinary_files_excluding_only_five_scratch_roots_and_self(self):
        output = self.base / "output"
        keep = self.write("output/environment/generated/module.py")
        self.write("output/result.json", b"{}")
        self.write("output/retention.json", b"{}")
        for name in ("prefix", "prepare-work", "cwd", "tmp", "cache"):
            self.write("output/" + name + "/excluded")
        records = qualifier.retained_artifacts(output)
        self.assertEqual(set(records), {"environment/generated/module.py", "result.json"})
        self.assertEqual(records["environment/generated/module.py"], hashlib.sha256(keep.read_bytes()).hexdigest())
        self.write("output/unlisted-original", b"new")
        self.assertIn("unlisted-original", qualifier.retained_artifacts(output))
        (output / "linked").symlink_to(keep)
        with self.assertRaises(ValueError):
            qualifier.retained_artifacts(output)

    def test_public_validation_delegates_without_importing_runtime_or_launching(self):
        reader = SimpleNamespace(validate_evidence=Mock(return_value=dict(state="passed", artifacts_sha256={})))
        with patch.object(qualifier, "load_script", return_value=reader), patch.object(qualifier.subprocess, "Popen") as launch:
            actual = qualifier.validate_evidence(self.base, self.base / "proof")
        reader.validate_evidence.assert_called_once_with(self.base, self.base / "proof")
        launch.assert_not_called()
        self.assertEqual(actual["state"], "passed")

    def test_repeated_signals_inside_owned_cleanup_do_not_escape_wait_or_credit_success(self):
        output = self.base / "output"
        output.mkdir()
        result = dict(state="R9_PYTHON_WIRE_CLIENT_QUALIFICATION_CLEAR", signal=None, errors=[])
        stopped = threading.Event()
        phase = dict(launching=False, cleaning=True, finalizing=False)
        process = SimpleNamespace(pid=999999999, returncode=None)
        completed = []

        def wait(timeout):
            self.assertEqual(timeout, 15)
            qualifier.handle_signal(result, output, stopped, phase, signal.SIGINT, RuntimeError)
            qualifier.handle_signal(result, output, stopped, phase, signal.SIGTERM, RuntimeError)
            completed.append("owned wait completed after both controller signals")
            process.returncode = 0
            return 0

        process.wait = Mock(side_effect=wait)
        owner = SimpleNamespace(_retire=Mock())
        server = dict(process=process, pidfd=42, identity={"pid": process.pid})
        with patch.object(qualifier.os, "waitid", return_value=None), \
                patch.object(qualifier, "same_identity", return_value=True), \
                patch.object(qualifier.signal, "pidfd_send_signal") as sent:
            actual, errors = qualifier.retire_server(server, owner)
        self.assertEqual(completed, ["owned wait completed after both controller signals"])
        process.wait.assert_called_once_with(timeout=15)
        sent.assert_called_once_with(42, signal.SIGINT, None, 0)
        owner._retire.assert_not_called()
        self.assertEqual(errors, [])
        self.assertEqual(actual["actual_exit_code"], 0)
        self.assertIs(actual["reaped"], True)
        self.assertEqual(result["state"], "FAILED")
        self.assertEqual(result["observed_signals"], [signal.SIGINT, signal.SIGTERM])
        self.assertEqual(result["signal"], signal.SIGINT)
        self.assertTrue(stopped.is_set())
        self.assertEqual(json.loads((output / "stopped.json").read_text())["signal"], signal.SIGINT)
        phase["finalizing"] = True
        with self.assertRaises(SystemExit) as late:
            qualifier.handle_signal(result, output, stopped, phase, signal.SIGHUP, RuntimeError)
        self.assertEqual(late.exception.code, 1)

    def test_active_operation_signal_raises_but_launch_signal_is_deferred(self):
        output = self.base / "output"
        output.mkdir()
        result, stopped = dict(signal=None, errors=[]), threading.Event()
        phase = dict(launching=True, cleaning=False, finalizing=False)
        qualifier.handle_signal(result, output, stopped, phase, signal.SIGINT, RuntimeError)
        phase["launching"] = False
        with self.assertRaises(RuntimeError):
            qualifier.handle_signal(result, output, stopped, phase, signal.SIGTERM, RuntimeError)
        self.assertEqual(result["signal"], signal.SIGINT)
        self.assertEqual(result["state"], "FAILED")

    def test_exited_unreaped_server_needs_no_live_executable_or_pidfd_to_reap(self):
        process = SimpleNamespace(pid=999999999, returncode=None)

        def wait(timeout):
            process.returncode = 0
            return 0

        process.wait = Mock(side_effect=wait)
        owner = SimpleNamespace(_retire=Mock())
        with patch.object(qualifier.os, "waitid", return_value=SimpleNamespace(si_pid=process.pid)), \
                patch.object(qualifier, "same_identity", side_effect=AssertionError("zombie has no executable")):
            actual, errors = qualifier.retire_server(dict(process=process, pidfd=None, identity=None), owner)
        self.assertEqual(errors, [])
        self.assertIs(actual["reaped"], True)
        process.wait.assert_called_once_with(timeout=5)
        owner._retire.assert_not_called()

    def test_partial_spawn_uses_pinned_child_owner_but_lost_child_is_never_signalled(self):
        process = SimpleNamespace(pid=999999999, returncode=None, wait=Mock())

        def retire(child, grace):
            self.assertIs(child, process)
            self.assertEqual(grace, 1)
            child.returncode = -signal.SIGTERM

        owner = SimpleNamespace(_retire=Mock(side_effect=retire))
        with patch.object(qualifier.os, "waitid", return_value=None):
            actual, errors = qualifier.retire_server(dict(process=process, pidfd=None, identity=None), owner)
        self.assertEqual(errors, [])
        self.assertEqual(actual["actual_exit_code"], -signal.SIGTERM)
        self.assertIs(actual["reaped"], True)
        owner._retire.assert_called_once_with(process, 1)
        process.returncode = None
        owner._retire.reset_mock()
        with patch.object(qualifier.os, "waitid", side_effect=ChildProcessError("no longer owned")):
            actual, errors = qualifier.retire_server(dict(process=process, pidfd=None, identity=None), owner)
        self.assertEqual(actual["actual_exit_code"], "UNKNOWN")
        self.assertFalse(actual["reaped"])
        self.assertEqual(len(errors), 2)
        owner._retire.assert_not_called()


if __name__ == "__main__":
    unittest.main()
