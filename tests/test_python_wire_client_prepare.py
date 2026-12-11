# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Preparation refusal/custody controls; mocked tools establish no runtime proof."""
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
SPEC = importlib.util.spec_from_file_location("python_wire_prepare", ROOT / "scripts/prepare-python-wire-client.py")
prepare = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(prepare)


class Preparation(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.repo = self.base / "source"
        self.repo.mkdir()
        self.originals = self.base / "originals"
        self.originals.mkdir()
        self.prefix, self.work = self.base / "client", self.base / "work"
        paths = [prepare.EXAMPLE / "inputs.json", prepare.EXAMPLE / "requirements.txt",
                 prepare.SCHEMAS / "manifest.json", Path("crates/gz-sim-proto/schema-source.json"),
                 Path("scripts/profile_process.py"), Path("LICENSE"), Path("NOTICE")]
        paths += [prepare.SCHEMAS / f"gz/msgs/{n}.proto" for n in prepare.NAMES]
        for name in paths:
            dest = self.repo / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, dest)
        (self.repo / prepare.EXAMPLE / "client.py").write_text("# unit fixture; never executed\n")
        self.data = json.loads((self.repo / prepare.EXAMPLE / "inputs.json").read_text())
        self.pins = {}
        for item in self.data["artifacts"]:
            path = self.originals / item["filename"]
            with zipfile.ZipFile(path, "w") as archive:
                if item["role"] == "protoc":
                    archive.writestr("bin/protoc", b"unit compiler bytes; never executed")
                else:
                    role = item["role"]
                    name, version = ("eclipse-zenoh", "1.10.2") if role == "zenoh" else ("protobuf", "6.33.5")
                    archive.writestr(f"{name.replace('-', '_')}-{version}.dist-info/METADATA",
                                     f"Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n\n")
            item["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
            if item["bytes"] is not None:
                item["bytes"] = path.stat().st_size
            self.pins[item["role"]] = (item["filename"], item["sha256"], item["bytes"], item["max_bytes"])
        self.save_pins()
        self.commands = []

    def save_pins(self):
        (self.repo / prepare.EXAMPLE / "inputs.json").write_text(json.dumps(self.data))
        path = self.repo / prepare.EXAMPLE / "requirements.txt"
        path.write_text("# Copyright (C) 2026 Open Source Robotics Foundation\n"
                        "# SPDX-License-Identifier: Apache-2.0\n"
                        f"eclipse-zenoh==1.10.2 --hash=sha256:{self.pins['zenoh'][1]}\n"
                        f"protobuf==6.33.5 --hash=sha256:{self.pins['protobuf'][1]}\n")

    def fake_tools(self, argv, *, cwd, env, directory, label, **bounds):
        self.commands.append((label, argv, env.copy(), bounds))
        stdout = "libprotoc 33.5\n" if label == "protoc-version" else "ordinary tool output\n"
        (directory / f"{label}.stdout").write_text(stdout)
        (directory / f"{label}.stderr").write_text("")
        self.assertEqual(cwd, self.work)
        self.assertNotIn("PYTHONPATH", env)
        self.assertNotIn("LD_PRELOAD", env)
        self.assertNotIn("HOME", env)
        self.assertEqual(env["TMPDIR"], str(self.work / "tmp"))
        self.assertEqual(env["XDG_CACHE_HOME"], str(self.work / "cache"))
        self.assertEqual(env["PIP_CONFIG_FILE"], "/dev/null")
        if label.startswith("fetch-"):
            role = argv[argv.index("--fetch-artifact") + 1]
            Path(argv[-1]).write_bytes((self.originals / self.pins[role][0]).read_bytes())
        if label == "venv":
            target = self.prefix / "venv/bin/python"
            target.parent.mkdir(parents=True)
            target.write_bytes(b"unit interpreter bytes; never executed")
        if label == "generate":
            for name in prepare.NAMES:
                target = self.prefix / "generated/gz/msgs" / f"{name}_pb2.py"
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text("# generated-output fixture, not compiler evidence\n")
        return subprocess.CompletedProcess(argv, 0, stdout, "")

    def invoke(self, runner=None, online=False):
        with patch.object(prepare, "ROOT", self.repo), patch.object(prepare, "PINS", self.pins), \
                patch.object(prepare.sys, "version_info", (3, 12, 0)), \
                patch.object(prepare.platform, "python_implementation", return_value="CPython"), \
                patch.object(prepare.platform, "machine", return_value="x86_64"), \
                patch.object(prepare.profile_process, "run", side_effect=runner or self.fake_tools):
            return prepare.prepare(self.prefix, self.work, None if online else self.originals)

    def test_all_imports_local_wheels_copied_product_and_no_qualification_claim(self):
        result = self.invoke()
        self.assertEqual(result["state"], "PREPARED_NOT_QUALIFIED")
        self.assertIs(result["qualified"], False)
        self.assertEqual([r[0] for r in self.commands], ["protoc-version", "venv", "pip", "generate"])
        pip = next(argv for label, argv, _, _ in self.commands if label == "pip")
        for flag in ("--no-index", "--no-deps", "--require-hashes", "--no-cache-dir", "--only-binary=:all:"):
            self.assertIn(flag, pip)
        generation = self.commands[-1][1]
        self.assertEqual({Path(a).name for a in generation if a.endswith(".proto")},
                         {n + ".proto" for n in prepare.NAMES})
        self.assertEqual(len(result["generated"]), 11)
        self.assertEqual((self.prefix / "client.py").read_bytes(),
                         (self.repo / prepare.EXAMPLE / "client.py").read_bytes())
        self.assertFalse((self.prefix / "protoc").exists())
        self.assertFalse((self.work / "home").exists())
        self.assertTrue((self.work / "protoc").is_file())
        self.assertEqual(json.loads((self.work / "provenance.json").read_text()),
                         json.loads((self.prefix / "provenance.json").read_text()))
        for row in result["commands"]:
            self.assertEqual(row["actual_exit_code"], 0)
            self.assertIs(row["invocation_returned"], True)
            self.assertEqual(set(row["channels"]), {"stdout", "stderr"})

    def test_acquisition_is_only_three_pinned_bounded_roles(self):
        result = self.invoke(online=True)
        self.assertEqual(result["state"], "PREPARED_NOT_QUALIFIED")
        fetches = [argv for label, argv, _, _ in self.commands if label.startswith("fetch-")]
        self.assertEqual(len(fetches), 3)
        self.assertEqual({a[a.index("--fetch-artifact") + 1] for a in fetches}, set(self.pins))
        for argv in fetches:
            self.assertEqual(argv[1:3], ["-I", "-B"])
            self.assertIn("--destination", argv)
        for item in self.data["artifacts"]:
            self.assertEqual((self.work / "originals" / item["filename"]).read_bytes(),
                             (self.originals / item["filename"]).read_bytes())

    def test_https_body_bound_preserves_partial_and_never_overwrites_existing_file(self):
        response = io.BytesIO(b"abcdef")
        response.status = 200
        target = self.base / "download.part"
        with patch.object(prepare.urllib.request, "build_opener") as opener:
            opener.return_value.open.return_value = response
            with self.assertRaisesRegex(ValueError, "byte bound"):
                prepare.fetch_artifact({"role": "unit", "url": "https://example.invalid/file", "max_bytes": 4}, target)
            self.assertEqual(target.read_bytes(), b"abcd")
            before = target.read_bytes()
            with self.assertRaisesRegex(ValueError, "new absolute"):
                prepare.fetch_artifact({"role": "unit", "url": "https://example.invalid/file", "max_bytes": 4}, target)
            self.assertEqual(target.read_bytes(), before)

    def test_existing_prefix_nested_paths_and_symlink_paths_are_refused_without_changes(self):
        self.prefix.mkdir()
        marker = self.prefix / "keep"
        marker.write_bytes(b"old installation")
        with self.assertRaises(ValueError):
            prepare.fresh_paths(self.prefix, self.work)
        self.assertEqual(marker.read_bytes(), b"old installation")
        self.assertFalse(self.work.exists())
        with self.assertRaises(ValueError):
            prepare.fresh_paths(self.base / "new", self.base / "new/child")
        link = self.base / "link"
        link.symlink_to(self.repo, target_is_directory=True)
        with self.assertRaises(ValueError):
            prepare.fresh_paths(link / "new", self.work)

    def test_changed_schema_fails_before_any_prefix_or_command(self):
        schema = self.repo / prepare.SCHEMAS / "gz/msgs/time.proto"
        schema.write_bytes(schema.read_bytes() + b"\n// changed original\n")
        with self.assertRaisesRegex(ValueError, "canonical schema changed"):
            self.invoke()
        self.assertFalse(self.prefix.exists())
        self.assertFalse(self.work.exists())
        self.assertEqual(self.commands, [])

    def test_missing_import_and_altered_manifest_are_refused(self):
        path = self.repo / prepare.SCHEMAS / "gz/msgs/header.proto"
        path.unlink()
        with self.assertRaises(FileNotFoundError):
            prepare.schema_inputs(self.repo, self.data)
        manifest = self.repo / prepare.SCHEMAS / "manifest.json"
        manifest.write_bytes(manifest.read_bytes() + b" ")
        with self.assertRaisesRegex(ValueError, "manifest hash mismatch"):
            prepare.schema_inputs(self.repo, self.data)

    def test_extra_dependency_and_unpinned_url_or_requirements_are_refused(self):
        self.data["artifacts"][0]["url"] = "http://untrusted.invalid/wheel"
        self.save_pins()
        with patch.object(prepare, "PINS", self.pins), self.assertRaisesRegex(ValueError, "URL"):
            prepare.checked_inputs(self.repo)
        wheel = self.originals / self.pins["zenoh"][0]
        with zipfile.ZipFile(wheel, "w") as archive:
            archive.writestr("eclipse_zenoh-1.10.2.dist-info/METADATA",
                             "Name: eclipse-zenoh\nVersion: 1.10.2\nRequires-Dist: surprise>=1\n\n")
        with self.assertRaisesRegex(ValueError, "dependency closure"):
            prepare.wheel_metadata(wheel, "zenoh")
        self.data["artifacts"][0]["url"] = "https://files.pythonhosted.org/packages/x/" + self.pins["zenoh"][0]
        self.save_pins()
        with (self.repo / prepare.EXAMPLE / "requirements.txt").open("a") as output:
            output.write("unpinned\n")
        with patch.object(prepare, "PINS", self.pins), self.assertRaisesRegex(ValueError, "requirements"):
            prepare.checked_inputs(self.repo)

    def test_bad_original_hash_preserves_partial_without_tool_invocation(self):
        (self.originals / self.pins["zenoh"][0]).write_bytes(b"wrong body")
        result = self.invoke()
        self.assertEqual(result["state"], "FAILED")
        self.assertIn("hash/size mismatch", result["error"])
        self.assertEqual(self.commands, [])
        partial = self.work / "originals" / (self.pins["zenoh"][0] + ".part")
        self.assertEqual(partial.read_bytes(), b"wrong body")
        self.assertTrue((self.prefix / "provenance.json").exists())

    def test_nonzero_and_unknown_child_outcomes_retain_separate_partial_channels(self):
        def fail(argv, **options):
            completed = self.fake_tools(argv, **options)
            if options["label"] == "pip":
                (options["directory"] / "pip.stderr").write_text("specific installation failure\n")
                return subprocess.CompletedProcess(argv, 7, completed.stdout, "specific installation failure\n")
            return completed
        result = self.invoke(fail)
        self.assertEqual(result["state"], "FAILED")
        self.assertEqual(result["commands"][-1]["actual_exit_code"], 7)
        self.assertIn("specific installation failure", (self.work / "channels/pip.stderr").read_text())
        self.assertFalse((self.prefix / "generated").exists())
        self.prefix, self.work = self.base / "other-client", self.base / "other-work"

        def timeout(argv, **options):
            self.fake_tools(argv, **options)
            raise subprocess.TimeoutExpired(argv, 1)
        result = self.invoke(timeout)
        self.assertEqual(result["state"], "FAILED")
        self.assertEqual(result["commands"][-1]["actual_exit_code"], "UNKNOWN")
        self.assertIs(result["commands"][-1]["invocation_returned"], False)
        self.assertTrue((self.work / "channels/protoc-version.stdout").exists())

    def test_missing_generated_import_and_concurrent_source_change_never_complete(self):
        def missing(argv, **options):
            done = self.fake_tools(argv, **options)
            if options["label"] == "generate":
                (self.prefix / "generated/gz/msgs/header_pb2.py").unlink()
            return done
        result = self.invoke(missing)
        self.assertEqual(result["state"], "FAILED")
        self.assertIn("eleven-module", result["error"])
        self.prefix, self.work = self.base / "changed-client", self.base / "changed-work"

        def changed(argv, **options):
            done = self.fake_tools(argv, **options)
            if options["label"] == "generate":
                (self.repo / prepare.EXAMPLE / "client.py").write_text("changed Source\n")
            return done
        result = self.invoke(changed)
        self.assertEqual(result["state"], "FAILED")
        self.assertIn("Source inputs changed", result["error"])

    def test_compiler_symlink_and_duplicate_fixed_member_are_refused(self):
        archive = self.base / "compiler.zip"
        link = zipfile.ZipInfo("bin/protoc")
        link.external_attr = (stat.S_IFLNK | 0o777) << 16
        with zipfile.ZipFile(archive, "w") as output:
            output.writestr(link, "../../outside")
        with self.assertRaisesRegex(ValueError, "regular file"):
            prepare.compiler_binary(archive, self.base / "compiler")
        self.assertFalse((self.base / "compiler").exists())
        with zipfile.ZipFile(archive, "w") as output:
            output.writestr("bin/protoc", b"one")
            with self.assertWarns(UserWarning):
                output.writestr("bin/protoc", b"two")
        with self.assertRaisesRegex(ValueError, "exactly one"):
            prepare.compiler_binary(archive, self.base / "compiler")

    def test_regular_file_byte_and_deadline_bounds_are_fail_closed(self):
        file = self.base / "input"
        file.write_bytes(b"12345")
        with self.assertRaises(ValueError):
            prepare.read_file(file, 4)
        with self.assertRaises(TimeoutError):
            prepare.read_file(file, 5, deadline=0)
        link = self.base / "input-link"
        link.symlink_to(file)
        with self.assertRaises(ValueError):
            prepare.read_file(link, 5)


if __name__ == "__main__":
    unittest.main()
