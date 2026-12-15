# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Use the real bounded owner to check independent workload admission and joins."""
from contextlib import ExitStack
import importlib.util
import os
import signal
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

    def renderer_exercise(self, fail=False):
        with tempfile.TemporaryDirectory(prefix="GPU pressure scheduling ") as directory:
            root = Path(directory).resolve()
            target = root / "target"; target.mkdir()
            (root / "raw").mkdir()
            source = root / "crates/gz-physics-gpu/tests/hardware_qualification.rs"
            source.parent.mkdir(parents=True)
            # A controlled instrumented native boundary, never a GPU/product
            # qualification. It checks the unchanged selected GPU argv and
            # emits REAL LLVM counters while the actual CPU owner overlaps it.
            source.write_text(r'''
use std::{env,fs,path::PathBuf,thread,time::{Duration,Instant}};
fn main() {
    assert_eq!(env::args().skip(1).collect::<Vec<_>>(), vec![
        String::from("--ignored"),String::from("--exact"),String::from("selected_software_physics")]);
    let directory=PathBuf::from(env::var_os("GZ_GPU_PROFILE_EVIDENCE").unwrap());
    fs::write(directory.join("gpu.started"),b"started").unwrap();
    let until=Instant::now()+Duration::from_secs(5);
    while !directory.join("pressure.observed-gpu").exists() {
        assert!(Instant::now()<until,"CPU pressure waited for GPU completion");
        thread::sleep(Duration::from_millis(5));
    }
    if env::var("FAIL_GPU").unwrap()=="1" { std::process::exit(13); }
    fs::write(directory.join("gpu.finished"),b"finished").unwrap();
    fs::write(directory.join("gpu-software.json"),r#"{"controlled":true}"#).unwrap();
    println!("controlled native boundary finished");
}
''')
            harness = target / "hardware-qualification"
            subprocess.run(["rustc", "--edition=2024", "-C", "instrument-coverage", str(source), "-o", str(harness)], check=True)
            env = {key: value for key, value in os.environ.items() if key != "GZ_GPU_ADAPTER"}
            env.update(CARGO_TARGET_DIR=str(target), LLVM_PROFILE_FILE=str(root / "raw/%p-%m.profraw"),
                       FAIL_GPU=str(int(fail)))
            artifacts = [dict(executable=str(harness), profile=dict(test=True),
                              target=dict(src_path=str(source), kind=["test"]))]
            observed = []
            original = verify.profile_process.run
            def captured(*args, **kwargs):
                kwargs["on_start"] = observed.append
                kwargs.update(timeout=8, termination_grace=.02)
                return original(*args, **kwargs)
            def pressure(actual_root, output, actual_env, actual_artifacts):
                self.assertEqual((actual_root, output), (root, root))
                self.assertIs(actual_env, env); self.assertIs(actual_artifacts, artifacts)
                body = ("from pathlib import Path; import os,signal,time; until=time.monotonic()+5\n"
                        "signal.signal(signal.SIGTERM,signal.SIG_IGN)\n"
                        "Path('pressure.started').touch()\n"
                        "while not Path('gpu.started').exists():\n"
                        " assert time.monotonic()<until\n time.sleep(.005)\n"
                        "assert not Path('gpu.finished').exists()\n"
                        "print('CPU pressure original',flush=True)\nPath('pressure.observed-gpu').touch()\n"
                        "if os.environ['FAIL_GPU']=='1': time.sleep(30)\n")
                result = verify.profile_process.run([sys.executable, "-I", "-B", "-c", body], cwd=root,
                    env=env, directory=root, label="fixture-pressure")
                result.check_returncode()
            proof = {"controlled": "Source-module proof; no GPU qualification claim"}
            with patch.object(verify, "ROOT", root), \
                    patch.object(verify, "check_gpu_module_dependencies", return_value=proof) as ownership, \
                    patch.object(verify.local_release_scope, "check_gpu_roster") as roster, \
                    patch.object(verify.local_release_scope, "pressure_cases", side_effect=pressure), \
                    patch.object(verify.local_release_scope, "registered_cases"), \
                    patch.object(verify.local_scene_courses, "qualify", return_value=[]), \
                    patch.object(verify.profile_process, "run", side_effect=captured):
                def qualify():
                    return verify.qualify_profile_workloads("renderer",
                        {"gz-sim-cli": [], "gz-sim-scene": [], "gz-physics-gpu": []},
                        ["cargo", "test", "unchanged"], root, env, artifacts, [])
                if fail:
                    with self.assertRaisesRegex(ValueError, "gpu-software qualification failed"):
                        qualify()
                else:
                    examples, actual_proof = qualify()
                    self.assertEqual(examples, [])
                    self.assertIs(actual_proof, proof)
            ownership.assert_called_once_with("renderer", [], target)
            self.assertTrue((root / "pressure.observed-gpu").exists())
            self.assertEqual(len(observed), 2)
            self.assertTrue(all(process.returncode is not None for process in observed))
            if fail:
                roster.assert_not_called()
                self.assertFalse((root / "gpu.finished").exists())
                self.assertEqual(sorted(process.returncode for process in observed), [-signal.SIGKILL, 13])
                self.assertIn("CPU pressure original", (root / "fixture-pressure.stdout").read_text())
            else:
                roster.assert_called_once_with(root, {"controlled": True})
                self.assertTrue((root / "gpu.finished").exists())
                self.assertTrue(all(process.returncode == 0 for process in observed))
                self.assertTrue(any(path.stat().st_size for path in (root / "raw").glob("gpu-software-*.profraw")))

    def test_cpu_pressure_starts_while_the_gpu_boundary_is_still_running(self):
        self.renderer_exercise()

    def test_gpu_failure_cancels_and_reaps_resistant_overlapping_pressure_before_escape(self):
        self.renderer_exercise(fail=True)
