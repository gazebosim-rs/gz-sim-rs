# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import local_release_scope as gate


class LocalReleaseScopeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name).resolve()
        (self.root / "Cargo.lock").write_text("package=[]\n")
        self.covered = gate.UPSTREAM | gate.LOCAL | {"additional-local-physics"}
        self.packages = []
        for name in sorted(self.covered | {gate.TEST_SUPPORT}):
            path = self.root / "crates" / name / "Cargo.toml"
            path.parent.mkdir(parents=True)
            path.touch()
            self.packages.append(dict(name=name, id=name, manifest_path=str(path),
                                      dependencies=[], targets=[], features={}))
        gpu = next(p for p in self.packages if p["name"] == "gz-physics-gpu")
        path = self.root / "crates/gz-physics-gpu/src/bin/gz_pair_worker.rs"
        path.parent.mkdir(parents=True)
        path.touch()
        gpu["targets"].append(dict(name="gz_pair_worker", kind=["bin"], src_path=str(path)))
        self.data = {"workspace_members": [p["id"] for p in self.packages],
                     "packages": self.packages}

    def check(self):
        gate.check_inventory(self.root, self.data, self.covered)

    def test_all_shipped_crates_stay_in_the_inventory(self):
        self.check()
        with self.assertRaisesRegex(ValueError, "union"):
            gate.check_inventory(self.root, self.data, self.covered - {"additional-local-physics"})
        self.data["workspace_members"].remove("gz-physics-gpu")
        with self.assertRaisesRegex(ValueError, "missing required"):
            self.check()

    def test_unregistered_source_and_worker_behind_optional_feature_are_rejected(self):
        path = self.root / "crates" / "forgotten" / "Cargo.toml"
        path.parent.mkdir()
        path.touch()
        with self.assertRaisesRegex(ValueError, "unregistered"):
            self.check()
        path.unlink()
        (self.root / "crates" / gate.WORKER).mkdir()
        with self.assertRaisesRegex(ValueError, "source is present"):
            self.check()
        (self.root / "crates" / gate.WORKER).rmdir()
        self.packages[0]["dependencies"].append(dict(name=gate.WORKER, optional=True))
        with self.assertRaisesRegex(ValueError, "dependency"):
            self.check()

    def test_integrated_inventory_requires_the_locked_worker_and_its_real_binary(self):
        def check():
            gate.check_inventory(self.root, self.data, self.covered | {gate.WORKER}, integrated=True)

        with self.assertRaisesRegex(ValueError, "integrated physics worker missing"):
            check()
        manifest = self.root / "crates" / gate.WORKER / "Cargo.toml"
        binary = manifest.parent / "src/bin/physics_worker.rs"
        binary.parent.mkdir(parents=True)
        manifest.touch()
        binary.touch()
        worker = dict(name=gate.WORKER, id=gate.WORKER, manifest_path=str(manifest),
                      targets=[dict(name="physics_worker", kind=["bin"], src_path=str(binary))])
        self.packages.append(worker)
        self.data["workspace_members"].append(gate.WORKER)
        with self.assertRaisesRegex(ValueError, "integrated physics worker missing"):
            check()
        (self.root / "Cargo.lock").write_text(f'[[package]]\nname="{gate.WORKER}"\n')
        check()
        worker["targets"][0]["src_path"] = str(manifest)
        with self.assertRaisesRegex(ValueError, "integrated physics worker missing"):
            check()

    def test_integrated_renderer_reinstates_both_distributed_cases(self):
        ports = json.loads((ROOT / gate.CASE_FILE).read_text())["ports"]
        roster = gate.case_roster(ROOT, "renderer")
        self.assertEqual({source: roster[source] for source in ports}, ports)
        self.assertTrue(set(gate.DISTRIBUTED_CASES) <= set(roster[gate.SCENE_LIB]))

    def test_registered_pressure_cases_are_bound_to_a_real_harness(self):
        source = self.root / gate.SERIAL
        source.parent.mkdir(parents=True, exist_ok=True)
        functions = ["#[test] #[ignore] fn " + name.split("::")[-1] + "() {}"
                     for name in gate.PRESSURE]
        source.write_text("mod carry {mod tests {mod pressure_tests {\n" +
                          "\n".join(functions) + "\n}}}")
        target = self.root / "target"
        target.mkdir()
        exe = target / "fixture"
        raw = self.root / "raw"
        raw.mkdir()
        subprocess.run(["rustc", "--test", "-C", "instrument-coverage", source, "-o", exe], check=True)
        env = dict(os.environ, CARGO_TARGET_DIR=str(target), LLVM_PROFILE_FILE=str(raw / "%p-%m.profraw"))
        items = [dict(profile={"test": True}, target={"src_path": str(source), "kind": ["example"]},
                      executable=str(exe), filenames=[str(exe)])]
        gate.pressure_cases(self.root, self.root, env, items)
        self.assertEqual(json.loads((self.root / "local-pressure.json").read_text())["cases"],
                         list(gate.PRESSURE))
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            gate.pressure_cases(self.root, self.root, env, items * 2)
        with self.assertRaisesRegex(ValueError, "identity"):
            gate.require_cases("test other ... ok\ntest result: ok. 2 passed; 0 failed; 0 ignored;",
                               gate.PRESSURE)

    def test_local_inventory_requires_every_retained_case_and_the_immutable_worker_results(self):
        baseline = json.loads((ROOT / gate.CASE_FILE).read_text())["ports"]
        original = {source: names[:] for source, names in baseline.items()}
        retained = gate.retained_port_cases(ROOT, baseline)
        self.assertEqual(original, baseline)
        self.assertEqual(set(original), set(retained))
        self.assertEqual(sum(map(len, retained.values())), 1085)
        for source, names in original.items():
            self.assertEqual(set(names) - set(retained[source]),
                             set(gate.DISTRIBUTED_CASES) if source == gate.SCENE_LIB else set())
        missing = retained[gate.SCENE_LIB][0]
        baseline[gate.SCENE_LIB].remove(missing)
        with self.assertRaisesRegex(ValueError, "integration scene cases differ"):
            gate.retained_port_cases(ROOT, baseline)
        baseline[gate.SCENE_LIB].append(missing)
        proof = self.root / gate.PORT_PROOF
        shutil.copytree(ROOT / gate.PORT_PROOF, proof)
        with (proof / "scene.stdout").open("a") as log:
            log.write("test invented ... ok\n")
        with self.assertRaisesRegex(ValueError, "integration scene output differs"):
            gate.retained_port_cases(self.root, baseline)

    def test_distributed_case_cannot_return_in_a_local_crate(self):
        source = self.root / "crates/gz-sim-core/moved.rs"
        name = gate.DISTRIBUTED_CASES[0].rsplit("::", 1)[1]
        source.write_text("mod moved { fn " + name + "() {} }")
        with self.assertRaisesRegex(ValueError, "definition returned"):
            self.check()

    def test_all_published_vulkan_cases_are_required_and_new_cases_are_allowed(self):
        reference = json.loads((ROOT / gate.GPU_REFERENCE).read_text())["hardware_targets"]
        receipt = {"targets": [dict(source=r["source"], passed=r["tests"][:]) for r in reference]}
        receipt["targets"][0]["passed"].append("new_local_case")
        gate.check_gpu_roster(ROOT, receipt)
        receipt["targets"][0]["passed"].pop(0)
        with self.assertRaisesRegex(ValueError, "missing Vulkan cases"):
            gate.check_gpu_roster(ROOT, receipt)

    def test_incomplete_stage_keeps_expected_files_and_refuses_external_local_results(self):
        required = gate.receipt_files(ROOT, self.root, "headless")
        for name in ("local-pressure.stdout", "production-coverage.json", "production-selection.json",
                     "local-scene-courses/verified-foot-contacts.json", "registered-local-cases.json",
                     "registered-gz-sim-cli-examples-humanoid_stand.stdout"):
            self.assertIn(name, required)
        (self.root / "local-pressure.stdout").symlink_to(ROOT / "Cargo.toml")
        with self.assertRaisesRegex(ValueError, "unsafe staged local result"):
            gate.receipt_files(ROOT, self.root, "headless")
