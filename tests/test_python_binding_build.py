# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Pure/mocked admission controls. Never run Python probes, dpkg or Cargo here."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
spec = importlib.util.spec_from_file_location("binding_admission_tests", ROOT / "scripts/python_binding_build.py")
binding = importlib.util.module_from_spec(spec)
spec.loader.exec_module(binding)


def metadata():
    return {"implementation": "cpython", "version": [3, 12, 3], "machine": "x86_64",
            "platform": "linux", "executable": binding.INTERPRETER, "prefix": "/usr",
            "base_prefix": "/usr", "variables": {"Py_GIL_DISABLED": 0,
                "Py_ENABLE_SHARED": 1, "LDLIBRARY": "libpython3.12.so",
                "LIBDIR": "/usr/lib/x86_64-linux-gnu", "INCLUDEPY": "/usr/include/python3.12",
                "CONFINCLUDEPY": "/usr/include/python3.12", "SOABI": "cpython-312-x86_64-linux-gnu",
                "EXT_SUFFIX": ".cpython-312-x86_64-linux-gnu.so", "MULTIARCH": "x86_64-linux-gnu"},
            "config_h": "/usr/include/python3.12/pyconfig.h", "makefile": "/usr/lib/python3.12/config/Makefile",
            "sysconfig_data": "/usr/lib/python3.12/_sysconfigdata.py"}


def inventory():
    data = metadata()
    return sorted({binding.INTERPRETER, "/usr/include/python3.12/Python.h",
                   data["config_h"], data["makefile"], data["sysconfig_data"],
                   "/usr/lib/x86_64-linux-gnu/libpython3.12.so"})


class IncludeEntries:
    def __init__(self, paths):
        self.paths = paths

    def __enter__(self):
        return iter(SimpleNamespace(path=path, name=Path(path).name,
                                   is_dir=lambda **_kwargs: False) for path in self.paths)

    def __exit__(self, *_args):
        return False


class PythonBindingAdmission(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        for name in (binding.PROFILE, "planning/zenoh-native-lock.json", "planning/zenoh-native-packages.json"):
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes((ROOT / name).read_bytes())

    def profile(self):
        return json.loads((self.root / binding.PROFILE).read_text())

    def write_profile(self, value):
        (self.root / binding.PROFILE).write_text(json.dumps(value))

    def test_separate_profile_requires_same_signed_snapshot_and_coherent_exact_package_records(self):
        # Retain this original ID: exactness is now per independent profile,
        # not an equality between the independently pinned Python and native snapshots.
        native_path = self.root / "planning/zenoh-native-lock.json"
        pins_path = self.root / "planning/zenoh-native-packages.json"
        native_before = native_path.read_bytes()
        pins_before = pins_path.read_bytes()
        profile_before = (self.root / binding.PROFILE).read_bytes()
        self.assertEqual(len(binding.package_specs(self.root)), 7)
        original = self.profile()
        self.assertEqual(original["schema_version"], 2)
        self.assertEqual(original["platform"]["ubuntu_snapshot"], "20261201T150000Z")
        self.assertEqual(json.loads(native_before)["platform"]["ubuntu_snapshot"], "20261203T090000Z")
        self.assertEqual(set(original["packages"].values()), {"3.12.3-1ubuntu0.18"})
        self.assertEqual(len(original["records"]), 7)
        # Matching old native snapshot declarations are still refused: the Python
        # security profile remains exact and unchanged through this refusal.
        old_native = json.loads(native_before)
        old_pins = json.loads(pins_before)
        old_native["platform"]["ubuntu_snapshot"] = "20261202T090000Z"
        old_pins["snapshot"] = "20261202T090000Z"
        try:
            native_path.write_text(json.dumps(old_native))
            pins_path.write_text(json.dumps(old_pins))
            with self.assertRaises(ValueError):
                binding.package_specs(self.root)
            self.assertEqual((self.root / binding.PROFILE).read_bytes(), profile_before)
        finally:
            native_path.write_bytes(native_before)
            pins_path.write_bytes(pins_before)
        self.assertEqual(len(binding.package_specs(self.root)), 7)
        corruptions = []
        semantic = []
        for key, value in (("ubuntu_snapshot", "20261024T000000Z"), ("architecture", "arm64")):
            changed = copy.deepcopy(original)
            changed["platform"][key] = value
            semantic.append(changed)
        changed = copy.deepcopy(original)
        changed["packages"]["python3.12"] = "3.12.3-foreign"
        semantic.append(changed)
        changed = copy.deepcopy(original)
        changed["releases"][0]["index_sha256"] = "0" * 64
        corruptions.append(changed)
        changed = copy.deepcopy(original)
        changed["records"][-1]["fields"]["SHA256"] = "0" * 64
        corruptions.append(changed)
        changed = copy.deepcopy(original)
        changed["records"][-1]["fields"]["Depends"] += ", foreign-package"
        corruptions.append(changed)
        changed = copy.deepcopy(original)
        changed["records"][-1]["stanza_sha256"] = "0" * 64
        corruptions.append(changed)
        changed = copy.deepcopy(original)
        changed["records"].pop()
        semantic.append(changed)
        for field, value in (("Version", "3.12.3-1ubuntu0.17"), ("Filename", "pool/foreign.deb")):
            changed = copy.deepcopy(original)
            changed["records"][0]["fields"][field] = value
            semantic.append(changed)
        changed = copy.deepcopy(original)
        changed["packages"] = {name: "3.12.3-1ubuntu0.17" for name in binding.PACKAGES}
        semantic.append(changed)
        changed = copy.deepcopy(original)
        changed["records"][0]["suite"] = "noble-updates"
        semantic.append(changed)
        changed = copy.deepcopy(original)
        changed["releases"].append(copy.deepcopy(changed["releases"][0]))
        semantic.append(changed)
        for changed in corruptions + semantic:
            self.write_profile(changed)
            with self.assertRaises(ValueError):
                binding.package_specs(self.root)
        # A bad raw profile is rejected before attempting JSON parsing.
        with patch.object(binding.json, 'loads', side_effect=AssertionError('must hash first')):
            with self.assertRaises(ValueError):
                binding.package_specs(self.root)
        # Explicitly exercise shape/version/suite guards too. This synthetic pin
        # is test plumbing, not authentication of these deliberately bad inputs.
        for changed in semantic:
            self.write_profile(changed)
            digest = hashlib.sha256((self.root / binding.PROFILE).read_bytes()).hexdigest()
            with patch.object(binding, 'PROFILE_SHA256', digest), self.assertRaises(ValueError):
                binding.package_specs(self.root)
        (self.root / binding.PROFILE).write_bytes(profile_before)
        self.assertEqual(len(binding.package_specs(self.root)), 7)
        self.assertEqual(native_path.read_bytes(), native_before)
        self.assertEqual(pins_path.read_bytes(), pins_before)

    def test_python_security_apt_release_identity_is_bounded_nofollow_and_stable(self):
        # Only identity/custody logic: this payload is NOT a real signed release.
        directory = self.root / 'python-apt' / 'lists'
        directory.mkdir(parents=True)
        name = 'snapshot.ubuntu.com_ubuntu_20261201T150000Z_dists_noble-security_InRelease'
        release = directory / name
        payload = b'synthetic release bytes for an identity-only control\n'
        release.write_bytes(payload)
        profile = self.profile()
        profile['releases'][0]['size'] = len(payload)
        profile['releases'][0]['sha256'] = hashlib.sha256(payload).hexdigest()
        self.write_profile(profile)
        pin = hashlib.sha256((self.root / binding.PROFILE).read_bytes()).hexdigest()
        with patch.object(binding, 'PROFILE_SHA256', pin):
            expected = {'file': str(release), 'bytes': len(payload), 'sha256': hashlib.sha256(payload).hexdigest()}
            self.assertEqual(binding.verify_apt_release(self.root, directory), expected)
            release.write_bytes(payload + b'changed')
            with self.assertRaises(ValueError):
                binding.verify_apt_release(self.root, directory)
            release.write_bytes(payload)
            duplicate = directory / ('other_' + name)
            duplicate.write_bytes(payload)
            with self.assertRaises(ValueError):
                binding.verify_apt_release(self.root, directory)
            duplicate.unlink()
            release.unlink()
            with self.assertRaises(ValueError):
                binding.verify_apt_release(self.root, directory)
            target = self.root / 'target.InRelease'
            target.write_bytes(payload)
            release.symlink_to(target)
            with self.assertRaises((ValueError, OSError)):
                binding.verify_apt_release(self.root, directory)
            release.unlink()
            release.write_bytes(b'x' * (binding.APT_RELEASE_CAP + 1))
            with self.assertRaises(ValueError):
                binding.verify_apt_release(self.root, directory)
            release.write_bytes(payload)
            link = self.root / 'lists-alias'
            link.symlink_to(directory, target_is_directory=True)
            with self.assertRaises((ValueError, OSError)):
                binding.verify_apt_release(self.root, link)
            # Actual same-content inode replacement while the old descriptor is
            # open must fail, even though payload SHA and length would match.
            read = binding.os.read
            replaced = []
            def replace_during_read(fd, count):
                chunk = read(fd, count)
                if chunk == payload and not replaced:
                    replacement = directory / 'replacement'
                    replacement.write_bytes(payload)
                    replacement.replace(release)
                    replaced.append(True)
                return chunk
            with patch.object(binding.os, 'read', side_effect=replace_during_read):
                with self.assertRaises(ValueError):
                    binding.verify_apt_release(self.root, directory)
            self.assertTrue(replaced)
            self.assertEqual(binding.verify_apt_release(self.root, directory), expected)
            observed = {'yielded': 0}
            class ManyEntries:
                def __enter__(self):
                    return self
                def __exit__(self, *_args):
                    return False
                def __iter__(self):
                    for number in range(100000):
                        observed['yielded'] += 1
                        yield SimpleNamespace(name=f'unselected-{number}')
            with patch.object(binding.os, 'scandir', return_value=ManyEntries()):
                with self.assertRaises(ValueError):
                    binding.verify_apt_release(self.root, directory)
            self.assertEqual(observed['yielded'], binding.APT_LIST_MEMBERS + 1)

    def test_distribution_and_foreign_python_controls_cannot_enter_normal_environment(self):
        for name, value in (("PYO3_BUILD_EXTENSION_MODULE", "1"), ("PYO3_BUILD_EXTENSION_MODULE", ""),
                            ("PYO3_CONFIG_FILE", "/foreign"), ("PYO3_NO_PYTHON", "1"),
                            ("PYO3_CROSS_LIB_DIR", "/foreign"), ("PYTHONPATH", "/foreign"),
                            ("PYTHONHOME", ""), ("_PYTHON_SYSCONFIGDATA_NAME", ""),
                            ("VIRTUAL_ENV", "/foreign"), ("CONDA_PREFIX", "/foreign"),
                            ("LD_PRELOAD", "/foreign.so"), ("_PYTHON_HOST_PLATFORM", "foreign"),
                            ("PYO3_PYTHON", "/usr/bin/python3")):
            with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                binding.normal_environment({name: value})
        original = {"PATH": "/usr/bin", "RUSTFLAGS": "existing coverage flags",
                    "PYTHONUNBUFFERED": "1", "PYTHONDONTWRITEBYTECODE": "1"}
        admitted = binding.normal_environment(original)
        self.assertEqual(admitted["PYO3_PYTHON"], "/usr/bin/python3.12")
        self.assertEqual(admitted["RUSTFLAGS"], original["RUSTFLAGS"])
        self.assertEqual(admitted["PYTHONUNBUFFERED"], "1")
        self.assertEqual(admitted["PYTHONDONTWRITEBYTECODE"], "1")
        self.assertNotIn("PYO3_BUILD_EXTENSION_MODULE", admitted)
        self.assertNotIn("PYO3_PYTHON", original)

    def test_interpreter_and_link_configuration_reject_wrong_runtime_before_file_access(self):
        binding.validate_metadata(metadata())
        for field, value in (("implementation", "pypy"), ("version", [3, 13, 0]),
                             ("machine", "aarch64"), ("prefix", "/venv")):
            changed = metadata()
            changed[field] = value
            with self.assertRaises(ValueError):
                binding.validate_metadata(changed)
        for key, value in (("Py_GIL_DISABLED", 1), ("Py_ENABLE_SHARED", 0),
                           ("LDLIBRARY", "libpython3.12.a"), ("LIBDIR", "/foreign"),
                           ("SOABI", "cpython-312t-x86_64-linux-gnu")):
            changed = metadata()
            changed["variables"][key] = value
            with self.assertRaises(ValueError):
                binding.validate_metadata(changed)

    def test_installed_package_status_versions_duplicates_and_missing_packages_are_refusals(self):
        valid = "".join(f"{name}\t{binding.VERSION}\tamd64\tinstalled\n" for name in sorted(binding.PACKAGES))
        binding.package_versions(valid, self.profile())
        for changed in (valid.replace("installed", "unpacked", 1),
                        valid.replace(binding.VERSION, "foreign", 1),
                        valid + valid.splitlines()[0] + "\n", "\n".join(valid.splitlines()[:-1])):
            with self.assertRaises(ValueError):
                binding.package_versions(changed, self.profile())

    def test_header_directory_cap_stops_lazy_iteration_before_unbounded_worklist_growth(self):
        observed = {'yielded': 0, 'opened': 0, 'followed_symlinks': []}
        class Directories:
            def __enter__(self):
                observed['opened'] += 1
                return self
            def __exit__(self, *_args):
                return False
            def __iter__(self):
                return self
            def __next__(self):
                if observed['yielded'] == 100_000:
                    raise StopIteration
                observed['yielded'] += 1
                number = observed['yielded']
                class Entry:
                    name = f'directory-{number}'
                    path = f'/usr/include/python3.12/directory-{number}'
                    def is_dir(self, *, follow_symlinks):
                        observed['followed_symlinks'].append(follow_symlinks)
                        return True
                return Entry()
        with patch.object(Path, 'is_dir', return_value=True), \
             patch.object(Path, 'is_symlink', return_value=False), \
             patch.object(binding.os, 'scandir', return_value=Directories()):
            with self.assertRaisesRegex(ValueError, 'cap'):
                binding.metadata_files(metadata(), inventory())
        self.assertEqual(observed['opened'], 1)
        self.assertLessEqual(observed['yielded'], 2049)
        self.assertLess(observed['yielded'], 100_000)
        self.assertTrue(observed['followed_symlinks'])
        self.assertFalse(any(observed['followed_symlinks']))

    def test_file_capture_rejects_replacement_and_growth_with_pinned_descriptor(self):
        before = SimpleNamespace(st_dev=1, st_ino=2, st_mode=0o100644, st_size=3,
                                 st_mtime_ns=4, st_ctime_ns=5)
        changed = copy.copy(before)
        changed.st_ino = 9
        with patch.object(Path, "resolve", return_value=Path("/usr/lib/input")), \
             patch.object(Path, "lstat", return_value=before), \
             patch.object(Path, "stat", return_value=before), \
             patch.object(binding.os, "open", return_value=7), \
             patch.object(binding.os, "close") as close, \
             patch.object(binding.os, "fstat", side_effect=[before, changed]), \
             patch.object(binding.os, "read", side_effect=[b"abc", b""]):
            with self.assertRaisesRegex(ValueError, "changed"):
                binding.file_card(Path("/usr/lib/input"))
            close.assert_called_once_with(7)
        with patch.object(Path, "resolve", return_value=Path("/usr/lib/input")), \
             patch.object(Path, "lstat", return_value=before), \
             patch.object(binding.os, "open", return_value=7), \
             patch.object(binding.os, "close") as close, \
             patch.object(binding.os, "fstat", return_value=before), \
             patch.object(binding.os, "read") as read:
            with self.assertRaisesRegex(ValueError, "cap"):
                binding.file_card(Path("/usr/lib/input"), maximum=2)
            read.assert_not_called()
            close.assert_called_once_with(7)

    def test_metadata_nonzero_and_unobserved_exit_retain_partial_command_without_admitting(self):
        for result in (SimpleNamespace(returncode=1, stdout="{}", stderr="failure"),
                       RuntimeError("metadata timeout")):
            directory = self.root / ("failed-" + str(len(list(self.root.iterdir()))))
            directory.mkdir()
            with patch.object(binding.profile_process, "run", side_effect=(
                    result if isinstance(result, Exception) else [result])) as child:
                with self.assertRaises((ValueError, RuntimeError)):
                    binding.capture(self.root, directory, {}, "pre", self.profile())
            rows = json.loads((directory / "pre-commands.json").read_text())
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["actual_exit_code"], None if isinstance(result, Exception) else 1)
            self.assertEqual(child.call_args.kwargs["timeout"], 30)
            self.assertEqual(child.call_args.kwargs["output_limit"], 1024**2)
            self.assertEqual(child.call_args.args[0][1:4], ["-I", "-S", "-B"])

    def test_metadata_capture_requires_every_resolved_and_requested_input_owned_by_selected_packages(self):
        files = [Path("/usr/bin/python3.12"), Path("/usr/include/python3.12/Python.h"),
                 Path("/usr/lib/x86_64-linux-gnu/libpython3.12.so"), Path("/etc/os-release")]
        cards = [{"path": str(path), "resolved": str(path) + ".resolved", "bytes": 3,
                  "sha256": "nonexecuted fixture"} for path in files]
        versions = "".join(f"{name}\t{binding.VERSION}\tamd64\tinstalled\n" for name in sorted(binding.PACKAGES))
        ownership = "".join(f"libpython3.12-dev:amd64: {path}\n" for row in cards
                            if row["path"] != "/etc/os-release"
                            for path in (row["path"], row["resolved"]))
        for wrong in (False, True):
            directory = self.root / ("capture-wrong" if wrong else "capture-good")
            directory.mkdir()
            listed = "\n".join(value for row in cards if row["path"] != "/etc/os-release"
                               for value in (row["path"], row["resolved"])) + "\n"
            responses = [json.dumps(metadata()), versions, listed,
                         ownership.replace("libpython3.12-dev", "foreign-package", 1) if wrong else ownership]
            def child(command, **kwargs):
                self.assertEqual(kwargs["directory"], directory)
                self.assertEqual(kwargs["output_limit"], 1024**2)
                text = responses.pop(0)
                return SimpleNamespace(returncode=0, stdout=text, stderr="")
            with patch.object(binding.profile_process, "run", side_effect=child), \
                 patch.object(binding, "metadata_files", return_value=files), \
                 patch.object(binding, "file_card", side_effect=cards), \
                 patch.object(binding, "os_release", return_value={"ID": "ubuntu", "VERSION_ID": "24.04"}):
                if wrong:
                    with self.assertRaisesRegex(ValueError, "ownership"):
                        binding.capture(self.root, directory, {}, "pre", {"packages": {n: binding.VERSION for n in binding.PACKAGES}})
                else:
                    result = binding.capture(self.root, directory, {}, "pre", {"packages": {n: binding.VERSION for n in binding.PACKAGES}})
                    self.assertEqual(result["files"], cards)
                    self.assertEqual([r["actual_exit_code"] for r in result["commands"]], [0, 0, 0, 0])
            self.assertEqual(responses, [])

    def test_input_or_header_mutation_prevents_continuation_and_final_clear(self):
        directory = self.root / "artifacts/coverage/python-binding-fixture"
        directory.mkdir(parents=True)
        for name in binding.INPUTS:
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            if not path.exists():
                path.write_text("Source fixture, not executed")
        before = {"metadata": metadata(), "files": [{"path": "/usr/header", "bytes": 3, "sha256": "old"}],
                  "commands": [], "ownership_sha256": "fixture", "package_files": inventory()}
        with patch.object(binding, "capture", return_value=before):
            admitted = binding.admit(self.root, {})
        with patch.object(binding, "metadata_files", return_value=[Path("/usr/header")]), \
             patch.object(binding, "file_card", return_value={"path": "/usr/header", "bytes": 3, "sha256": "changed"}), \
             patch.object(binding, "capture") as no_capture:
            with self.assertRaisesRegex(ValueError, "custody"):
                binding.finish(self.root, admitted, {})
            no_capture.assert_not_called()
        self.assertEqual(admitted["state"], "PYTHON_BINDING_ADMISSION_FAILED")
        self.assertIn("custody", admitted["error"])
        retained = json.loads((Path(admitted["directory"]) / "admission.json").read_text())
        self.assertEqual(retained["state"], "PYTHON_BINDING_ADMISSION_FAILED")

    def test_final_package_change_cannot_be_a_successful_metadata_capture(self):
        # Metadata-only successful subprocess exits do not establish matching custody.
        admitted = {"directory": str(self.root / "artifacts/coverage/python-binding-fixture"),
                    "inputs": {}, "pre": {"metadata": {"version": "before"}, "files": [],
                        "ownership_sha256": "fixture"}, "post": None,
                    "state": "PYTHON_BINDING_ADMITTED_BUILD_INPUTS", "error": None}
        Path(admitted["directory"]).mkdir(parents=True)
        with patch.object(binding, "recheck"), \
             patch.object(binding, "capture", return_value={"metadata": {"version": "after"},
                "files": [], "ownership_sha256": "fixture"}):
            with self.assertRaisesRegex(ValueError, "changed"):
                binding.finish(self.root, admitted, {})
        self.assertEqual(admitted["state"], "PYTHON_BINDING_ADMISSION_FAILED")

    def test_cancellation_preserves_failure_without_launching_post_metadata(self):
        admission = {"directory": str(self.root / "artifacts/coverage/python-binding-cancelled"),
                     "state": "PYTHON_BINDING_ADMITTED_BUILD_INPUTS", "error": None}
        Path(admission["directory"]).mkdir(parents=True)
        with patch.object(binding.profile_process, "run") as no_child:
            binding.abort(admission, KeyboardInterrupt())
            no_child.assert_not_called()
        self.assertEqual(admission["state"], "PYTHON_BINDING_ADMISSION_FAILED")
        self.assertIn("KeyboardInterrupt", admission["error"])

    def test_package_owned_headers_coexist_with_foreign_neighbors_without_hashing_them(self):
        selected = inventory()
        foreign = ["/usr/include/python3.12/" + name for name in
                   ("ImDib.h", "ImPlatform.h", "Imaging.h", "ImagingUtils.h", "sip.h")]
        headers = [name for name in selected if name.endswith(".h")]
        versions = "".join(f"{name}\t{binding.VERSION}\tamd64\tinstalled\n"
                           for name in sorted(binding.PACKAGES))
        responses = [json.dumps(metadata()), versions, "\n".join(selected) + "\n",
                     "".join(f"libpython3.12-dev:amd64: {name}\n" for name in selected)]
        directory = self.root / "coexisting-neighbors"
        directory.mkdir()
        hashed = []
        def capture_file(path, _limit):
            hashed.append(str(path))
            self.assertNotIn(str(path), foreign)
            return dict(path=str(path), resolved=str(path), bytes=1, sha256="mocked")
        def child(command, **kwargs):
            self.assertEqual(kwargs["timeout"], 30)
            self.assertEqual(kwargs["output_limit"], 1024**2)
            return SimpleNamespace(returncode=0, stdout=responses.pop(0), stderr="")
        with patch.object(Path, "is_dir", return_value=True), \
             patch.object(Path, "is_symlink", return_value=False), \
             patch.object(binding.os, "scandir", side_effect=lambda path:
                 IncludeEntries(headers + foreign if str(path) == "/usr/include/python3.12" else [])), \
             patch.object(binding.profile_process, "run", side_effect=child), \
             patch.object(binding, "file_card", side_effect=capture_file), \
             patch.object(binding, "os_release", return_value={"ID": "ubuntu", "VERSION_ID": "24.04"}):
            captured = binding.capture(self.root, directory, {}, "pre", self.profile())
        self.assertEqual(set(hashed), set(selected) | {"/etc/os-release"})
        self.assertEqual(captured["package_files"], selected)
        self.assertEqual(captured["header_membership"], headers)
        self.assertEqual(captured["commands"][2]["command"],
                         ["/usr/bin/dpkg-query", "-L", *sorted(binding.PACKAGES)])
        self.assertEqual([row["actual_exit_code"] for row in captured["commands"]], [0, 0, 0, 0])
        self.assertEqual(responses, [])

    def test_inventory_cannot_hide_a_required_or_missing_selected_header(self):
        selected = inventory()
        python_h = "/usr/include/python3.12/Python.h"
        for missing in (python_h, metadata()["makefile"]):
            with self.assertRaisesRegex(ValueError, "inventory"):
                binding.metadata_files(metadata(), [name for name in selected if name != missing])
        # A real foreign neighbor is not a substitute for a missing listed file.
        with patch.object(Path, "is_dir", return_value=True), \
             patch.object(Path, "is_symlink", return_value=False), \
             patch.object(binding.os, "scandir", return_value=IncludeEntries(
                 ["/usr/include/python3.12/Imaging.h"])):
            with self.assertRaisesRegex(ValueError, "selected Python header is missing"):
                binding.metadata_files(metadata(), selected)

    def test_complete_package_inventory_is_bounded_and_rejects_noncanonical_paths(self):
        self.assertEqual(binding.package_files("/.\n/usr\n/usr\n"), ["/", "/usr"])
        for invalid in ("", "relative.h\n", "/usr/../foreign.h\n", "/usr//Python.h\n",
                        "/usr/Python.h\tother\n", "/usr/Python.h\x00\n"):
            with self.assertRaises(ValueError):
                binding.package_files(invalid)
        with self.assertRaisesRegex(ValueError, "rows.*cap"):
            binding.package_files("/usr\n" * (binding.PACKAGE_FILE_ROWS + 1))
        with self.assertRaisesRegex(ValueError, "output cap"):
            binding.package_files("x" * (1024**2 + 1))
        too_many = inventory() + [f"/usr/include/python3.12/owned-{n}.h"
                                  for n in range(binding.FILE_COUNT)]
        with self.assertRaisesRegex(ValueError, "header count.*cap"):
            binding.metadata_files(metadata(), too_many)

    def test_inventory_child_failure_retains_partial_phase_and_never_queries_ownership(self):
        versions = "".join(f"{name}\t{binding.VERSION}\tamd64\tinstalled\n"
                           for name in sorted(binding.PACKAGES))
        for number, failure in enumerate((SimpleNamespace(returncode=1, stdout="partial", stderr="error"),
                                          RuntimeError("inventory timeout"))):
            directory = self.root / f"inventory-failure-{number}"
            directory.mkdir()
            responses = [SimpleNamespace(returncode=0, stdout=json.dumps(metadata()), stderr=""),
                         SimpleNamespace(returncode=0, stdout=versions, stderr=""), failure]
            with patch.object(binding.profile_process, "run", side_effect=responses) as child, \
                 patch.object(binding, "metadata_files") as no_files:
                with self.assertRaises((ValueError, RuntimeError)):
                    binding.capture(self.root, directory, {}, "pre", self.profile())
                no_files.assert_not_called()
            retained = json.loads((directory / "pre-commands.json").read_text())
            self.assertEqual(child.call_count, 3)
            self.assertEqual([row["actual_exit_code"] for row in retained],
                             [0, 0, None if isinstance(failure, Exception) else 1])
            self.assertEqual(retained[2]["command"],
                             ["/usr/bin/dpkg-query", "-L", *sorted(binding.PACKAGES)])

    def test_final_inventory_and_membership_drift_cannot_keep_an_otherwise_stable_admission(self):
        before = dict(metadata=metadata(), files=[], ownership_sha256="same",
                      package_files=inventory(), package_files_sha256="a" * 64,
                      header_membership=["/usr/include/python3.12/Python.h"])
        for number, key in enumerate(("package_files", "package_files_sha256", "header_membership")):
            directory = self.root / f"inventory-drift-{number}"
            directory.mkdir()
            admitted = dict(directory=str(directory), state="PYTHON_BINDING_ADMITTED_BUILD_INPUTS",
                            inputs={}, pre=before, post=None, error=None)
            changed = copy.deepcopy(before)
            changed[key] = "b" * 64 if key.endswith("sha256") else changed[key] + ["/usr/changed"]
            with patch.object(binding, "recheck"), patch.object(binding, "capture", return_value=changed):
                with self.assertRaisesRegex(ValueError, "changed"):
                    binding.finish(self.root, admitted, {})
            self.assertEqual(admitted["state"], "PYTHON_BINDING_ADMISSION_FAILED")
            self.assertIn("changed", admitted["error"])

    def test_partial_inventory_streams_are_retained_without_a_false_custody_clear(self):
        verification_spec = importlib.util.spec_from_file_location(
            "header_retention_verification", ROOT / "scripts/verify.py")
        verification = importlib.util.module_from_spec(verification_spec)
        verification_spec.loader.exec_module(verification)
        directory = self.root / "artifacts/coverage/python-binding-partial"
        directory.mkdir(parents=True)
        admission = dict(directory=str(directory), state="PYTHON_BINDING_ADMISSION_FAILED",
                         error="inventory timeout", pre=None, post=None)
        binding.persist(admission)
        (directory / "pre-package-files.stdout").write_bytes(b"/usr/include/python3.12/Python.h\n")
        (directory / "pre-package-files.stderr").write_bytes(b"partial diagnostic\n")
        (directory / "pre-commands.json").write_text(json.dumps([
            dict(command=["/usr/bin/dpkg-query", "-L", *sorted(binding.PACKAGES)], actual_exit_code=None)]))
        output = self.root / "retained"
        hashes, missing = {}, []
        verification.retain_python_binding(self.root, output, hashes, missing)
        for name in ("pre-package-files.stdout", "pre-package-files.stderr", "pre-commands.json"):
            relative = "python-binding-partial/" + name
            self.assertEqual((output / relative).read_bytes(), (directory / name).read_bytes())
            self.assertIn(relative, hashes)
        self.assertIn("Python binding input custody", missing)
        self.assertIn("python-binding-partial/post-package-files.stdout", missing)

    def test_seven_package_lists_allow_only_exact_empty_separators_within_the_row_cap(self):
        # Representative real first/last paths of the seven retained dpkg -L
        # groups. Shared directories and '/.' are legitimate repeated members.
        groups = [
            ["/.", "/usr", "/usr/lib/x86_64-linux-gnu/libpython3.12.so",
             "/usr/share/doc/libpython3.12-dev"],
            ["/.", "/etc", "/etc/python3.12", "/usr/lib/python3.12/sitecustomize.py"],
            ["/.", "/usr", "/usr/lib/python3.12/_sysconfigdata__linux_x86_64-linux-gnu.py",
             "/usr/share/doc/libpython3.12-stdlib"],
            ["/.", "/usr", "/usr/lib/x86_64-linux-gnu/libpython3.12.so.1",
             "/usr/share/doc/libpython3.12t64"],
            ["/.", "/usr", "/usr/bin", "/usr/share/doc/python3.12/changelog.gz"],
            ["/.", "/usr", "/usr/bin", "/usr/share/man/man1/python3.12-config.1.gz"],
            ["/.", "/usr", "/usr/bin", "/usr/share/man/man1/python3.12.1.gz"],
        ]
        output = "\n\n".join("\n".join(group) for group in groups) + "\n"
        self.assertEqual(output.splitlines().count(""), 6)
        self.assertEqual(binding.package_files(output),
                         sorted({"/" if value == "/." else value for group in groups for value in group}))
        for invalid in ("\n" * 6, "\n \n", "\n\t\n", "\n\r\n",
                        output.replace("\n\n", "\n/usr/../foreign.h\n", 1)):
            with self.assertRaises(ValueError):
                binding.package_files(invalid)
        with patch.object(binding, "PACKAGE_FILE_ROWS", 4):
            self.assertEqual(binding.package_files("\n\n\n/usr\n"), ["/usr"])
            with self.assertRaisesRegex(ValueError, "rows.*cap"):
                binding.package_files("\n" * 4 + "/usr\n")
