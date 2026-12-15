# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Use the real bounded owner to check independent workload admission and joins."""
from contextlib import ExitStack
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("scheduled_verify", ROOT / "scripts/verify.py")
verify = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verify)


@unittest.skipIf(verify.profile_process._parallel_process_limit() < 2, "overlap requires two available command slots")
class ProfileWorkloadScheduling(unittest.TestCase):
    def exercise(self, fail=False):
        temporary = tempfile.TemporaryDirectory(prefix="registered scheduling ")
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name).resolve()
        observed = []
        env = dict(os.environ, CARGO_TARGET_DIR=str(root / "target"))
        artifacts = []
        proof = {"fixture": "unchanged proof object"}
        examples = [{"fixture": "unchanged ordinary object"}]
        def actual(label, body):
            result = verify.profile_process.run(
                [sys.executable, "-I", "-B", "-c", body], cwd=root, env=env,
                directory=root, label=label, timeout=8, termination_grace=.02,
                output_limit=64 * 1024, on_start=observed.append)
            result.check_returncode()
            return result
        def pressure(actual_root, directory, actual_env, actual_artifacts):
            self.assertEqual(actual_root, root)
            self.assertEqual(directory, root)
            self.assertIs(actual_env, env)
            self.assertIs(actual_artifacts, artifacts)
            actual("fixture-pressure", "from pathlib import Path; import time; "
                   "Path('pressure.started').touch(); until=time.monotonic()+5\n"
                   "while not Path('registered.started').exists():\n"
                   " assert time.monotonic()<until\n time.sleep(.005)\n"
                   "Path('pressure.observed-registered').touch()\n"
                   "print('pressure original',flush=True)\n" +
                   ("raise SystemExit(7)\n" if fail else ""))
        def registered(actual_root, directory, actual_env, actual_artifacts, profile):
            self.assertEqual(actual_root, root)
            self.assertEqual(directory, root)
            self.assertIs(actual_env, env)
            self.assertIs(actual_artifacts, artifacts)
            self.assertEqual(profile, "headless")
            actual("fixture-registered", "from pathlib import Path; import time; "
                   "Path('registered.started').touch(); until=time.monotonic()+5\n"
                   "while not Path('pressure.started').exists():\n"
                   " assert time.monotonic()<until\n time.sleep(.005)\n"
                   "Path('registered.completed').touch()\n"
                   "print('registered original',flush=True)\n" +
                   ("raise SystemExit(9)\n" if fail else ""))
        def courses(actual_root, directory, actual_env, command, actual_artifacts, profile):
            self.assertEqual((actual_root, directory), (root, root))
            self.assertIs(actual_env, env)
            self.assertIs(actual_artifacts, artifacts)
            self.assertEqual((command, profile), (["cargo", "test", "unchanged"], "headless"))
            actual("fixture-courses", "from pathlib import Path; Path('courses.completed').touch(); print('course original')")
            return examples
        stack = ExitStack(); self.addCleanup(stack.close)
        stack.enter_context(patch.object(verify, "ROOT", root))
        stack.enter_context(patch.object(verify, "check_gpu_module_dependencies", return_value=proof))
        stack.enter_context(patch.object(verify.local_release_scope, "pressure_cases", side_effect=pressure))
        stack.enter_context(patch.object(verify.local_release_scope, "registered_cases", side_effect=registered))
        stack.enter_context(patch.object(verify.local_scene_courses, "qualify", side_effect=courses))
        def run():
            return verify.qualify_profile_workloads("headless", {"gz-sim-cli": [], "gz-sim-scene": []},
                                                    ["cargo", "test", "unchanged"], root, env, artifacts, [])
        return root, observed, examples, proof, run

    def test_registered_process_starts_before_pressure_finishes_and_return_objects_are_preserved(self):
        root, observed, expected_examples, expected_proof, run = self.exercise()
        examples, proof = run()
        self.assertIs(examples, expected_examples)
        self.assertIs(proof, expected_proof)
        self.assertTrue((root / "pressure.observed-registered").exists())
        self.assertTrue((root / "registered.completed").exists())
        self.assertTrue((root / "courses.completed").exists())
        self.assertEqual(len(observed), 3)
        self.assertTrue(all(process.returncode == 0 for process in observed))
        self.assertEqual((root / "fixture-pressure.stdout").read_text(), "pressure original\n")
        self.assertEqual((root / "fixture-registered.stdout").read_text(), "registered original\n")

    def test_independent_nonzero_courses_are_all_collected_and_reaped_before_failure_escapes(self):
        root, observed, _, _, run = self.exercise(fail=True)
        with self.assertRaises(subprocess.CalledProcessError) as caught:
            run()
        self.assertEqual(caught.exception.returncode, 7)
        self.assertTrue(any("CalledProcessError(9," in note for note in caught.exception.__notes__))
        self.assertEqual(len(observed), 3)
        self.assertEqual(sorted(process.returncode for process in observed), [0, 7, 9])
        self.assertTrue((root / "registered.completed").exists())
        self.assertTrue((root / "courses.completed").exists())
        self.assertEqual((root / "fixture-pressure.stdout").read_text(), "pressure original\n")
        self.assertEqual((root / "fixture-registered.stdout").read_text(), "registered original\n")
        self.assertEqual((root / "fixture-courses.stdout").read_text(), "course original\n")
