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

    def early_pressure_exercise(self, fail_full=False):
        import json
        import time
        with tempfile.TemporaryDirectory(prefix="early pressure context ") as directory:
            root = Path(directory).resolve()
            cli = root / "crates/gz-sim-cli"; extra = root / "crates/fixture-extra"
            (cli / "examples").mkdir(parents=True); (extra / "src").mkdir(parents=True)
            (root / "Cargo.toml").write_text('[workspace]\nmembers=["crates/gz-sim-cli","crates/fixture-extra"]\nresolver="2"\n')
            (cli / "Cargo.toml").write_text('[package]\nname="gz-sim-cli"\nversion="1.2.0"\nedition="2024"\n[features]\nenabled=[]\n')
            (extra / "Cargo.toml").write_text('[package]\nname="fixture-extra"\nversion="1.0.0"\nedition="2024"\n')
            (extra / "src/lib.rs").write_text('#[test] fn remaining_target() { assert_eq!(2+2,4); }\n')
            (cli / "examples/serial_transfer.rs").write_text(r'''
use std::{env,fs,path::PathBuf,thread,time::{Duration,Instant}};
fn course() {
 assert!(cfg!(feature="enabled"));
 let root=PathBuf::from(env::var_os("PROFILE_FIXTURE_DIR").unwrap());
 fs::write(root.join("pressure.started"),b"started").unwrap();
 let until=Instant::now()+Duration::from_secs(5);
 while !root.join("full.compiler.started").exists() {
  assert!(Instant::now()<until,"full compiler did not overlap pressure");
  thread::sleep(Duration::from_millis(5));
 }
 fs::write(root.join("pressure.observed-compiler"),b"overlapped").unwrap();
}
mod carry { mod tests { mod pressure_tests {
__PRESSURE_CELLS__
}}}
fn main() {}
'''.replace('__PRESSURE_CELLS__', '\n'.join(
                '#[test] #[ignore] fn '+case.rsplit('::', 1)[1]+'() { crate::course(); }'
                for case in verify.local_release_scope.PRESSURE)))
            wrapper = root / "compiler-wrapper"
            wrapper.write_text('#!/usr/bin/python3\n' + r'''
import os,sys,time
from pathlib import Path
args=sys.argv[1:]
if '--crate-name' in args and args[args.index('--crate-name')+1]=='fixture_extra' and '--test' in args:
 root=Path(os.environ['PROFILE_FIXTURE_DIR'])
 (root/'full.compiler.started').write_text('started')
 until=min(float(os.environ.get('GZ_VERIFY_DEADLINE','inf'))-1,time.monotonic()+5)
 while not (root/'pressure.observed-compiler').exists():
  assert time.monotonic()<until,'pressure did not overlap full compiler'
  time.sleep(.005)
 (root/'compiler.observed-pressure').write_text('overlapped')
os.execvp(args[0],[*args,'-C','instrument-coverage'])
''')
            wrapper.chmod(0o700)
            target = root / "target"; output = root / "profile"; output.mkdir(mode=0o700)
            (output / "raw").mkdir()
            env = {key:value for key,value in os.environ.items() if not key.startswith(("CARGO_","RUST","LLVM_"))}
            env.update(CARGO_TARGET_DIR=str(target), CARGO_NET_OFFLINE="true", CARGO_INCREMENTAL="0",
                CARGO_BUILD_JOBS="2", CARGO_PROFILE_TEST_OPT_LEVEL="1", CARGO_PROFILE_TEST_DEBUG="0",
                CARGO_PROFILE_TEST_DEBUG_ASSERTIONS="true", CARGO_PROFILE_TEST_OVERFLOW_CHECKS="true",
                RUSTUP_TOOLCHAIN="1.97.1", RUSTC_WORKSPACE_WRAPPER=str(wrapper),
                LLVM_PROFILE_FILE=str(output / "raw/%p-%m.profraw"), PROFILE_FIXTURE_DIR=str(root),
                GZ_VERIFY_DEADLINE=str(min(float(os.environ.get("GZ_VERIFY_DEADLINE","inf")),time.monotonic()+60)))
            subprocess.run(["cargo","generate-lockfile","--offline"], cwd=root, env=env,
                           capture_output=True, check=True, timeout=10)
            command = ["cargo","test","--workspace","--all-targets","--locked","--offline",
                       "--features","gz-sim-cli/enabled"]
            with patch.object(verify, "ROOT", root):
                early = verify.prepare_early_pressure(command, output, env, "headless")
                self.assertEqual(early["command"], [arg for arg in command if arg!="--all-targets"] +
                                 ["--example","serial_transfer","--no-run","--message-format=json"])
                self.assertEqual(early["artifact"]["features"], ["enabled"])
                self.assertEqual(Path(early["prepared"]).stat().st_mode & 0o777, 0o500)
                self.assertEqual(Path(early["prepared"]).read_bytes(), Path(early["artifact"]["executable"]).read_bytes())
                if fail_full:
                    (extra / "src/lib.rs").write_text('#[cfg(test)] compile_error!("controlled complete-build failure");\n')
                observed = []
                original = verify.profile_process.run
                def captured(*args, **kwargs):
                    kwargs.update(timeout=15, termination_grace=.05, on_start=observed.append)
                    return original(*args, **kwargs)
                def full():
                    result = verify.profile_process.run([*command,"--no-run","--message-format=json"],
                        cwd=root, env=env, directory=output, label="full-build")
                    result.check_returncode()
                    return verify.cargo_build_rows(result.stdout)
                with patch.object(verify.profile_process, "run", side_effect=captured):
                    jobs = [lambda: verify.local_release_scope.pressure_cases(root,output,env,[early["artifact"]],
                                    prepared=Path(early["prepared"])), full]
                    if fail_full:
                        with self.assertRaises(subprocess.CalledProcessError):
                            verify.profile_process.run_many(jobs, workers=2)
                    else:
                        _, rows = verify.profile_process.run_many(jobs, workers=2)
                        verify.validate_early_pressure(early, rows, output)
                self.assertEqual(len(observed), len(verify.local_release_scope.PRESSURE)+1)
                self.assertTrue(all(child.returncode is not None for child in observed))
                self.assertTrue((root / "compiler.observed-pressure").is_file())
                self.assertTrue((root / "pressure.observed-compiler").is_file())
                if not fail_full:
                    self.assertEqual(len(list((output / "raw").glob("local-pressure-*.profraw"))), len(verify.local_release_scope.PRESSURE))
                if fail_full:
                    self.assertFalse((output / "early-pressure.json").exists())
                else:
                    self.assertTrue((output / "early-pressure.json").is_file())
                    self.assertTrue(any(row["target"]["name"]=="fixture_extra" for row in rows))
                    # These were compiled in the complete graph, with an extra
                    # selected package that has no named serial example.
                    final = verify.pressure_artifact("\n".join(json.dumps(row) for row in rows), target)
                    self.assertEqual(final["features"], ["enabled"])
                    for field, wrong in (("features", []), ("package_id", "wrong-owner")):
                        altered = [dict(row, **{field:wrong}) if row.get("executable")==final["executable"] else row for row in rows]
                        with self.subTest(field=field), self.assertRaisesRegex(ValueError, "artifacts differ"):
                            verify.validate_early_pressure(early, altered, output)
                    # No mismatched binary may be used to qualify fresh RAW.
                    copied = Path(early["prepared"]); copied.chmod(0o700)
                    copied.write_bytes(copied.read_bytes()+b"changed")
                    with self.assertRaisesRegex(ValueError, "artifacts differ"):
                        verify.validate_early_pressure(early, rows, output)
                    refused = root / "refused-early"; refused.mkdir()
                    without_cli = ["cargo","test","--package","fixture-extra","--all-targets","--locked","--offline"]
                    with self.assertRaises(subprocess.CalledProcessError):
                        verify.prepare_early_pressure(without_cli, refused, env, "headless")
                    self.assertFalse((refused / "pressure-prepared").exists())
                    self.assertFalse((refused / "early-pressure.json").exists())

    def test_actual_narrow_and_complete_cargo_graphs_match_while_pressure_overlaps_compilation(self):
        self.early_pressure_exercise()

    def test_failed_complete_cargo_build_cannot_qualify_overlapping_pressure(self):
        self.early_pressure_exercise(fail_full=True)

    def test_actual_cargo_fifo_reclaims_only_reaped_pressure_slots_without_exceeding_four(self):
        import json
        import time
        if verify.profile_process._parallel_process_limit() < 3:
            self.skipTest("three owned children required for Cargo/pressure slot control")
        with tempfile.TemporaryDirectory(prefix="gz-cargo-fifo-") as temporary:
            root = Path(temporary).resolve()
            (root / "Cargo.toml").write_text('[workspace]\nmembers=["slot0","slot1","slot2","slot3"]\nresolver="2"\n')
            for index in range(4):
                member = root / f"slot{index}"; (member / "src").mkdir(parents=True)
                (member / "Cargo.toml").write_text(f'[package]\nname="slot{index}"\nversion="0.1.0"\nedition="2024"\n')
                (member / "src/lib.rs").write_text(f'pub fn value() -> usize {{ {index} }}\n')
            wrapper = root / "compiler-wrapper"
            wrapper.write_text('#!/usr/bin/python3\n'+r'''
import os,sys,time
from pathlib import Path
args=sys.argv[1:]
if '--crate-name' in args and args[args.index('--crate-name')+1].startswith('slot'):
 root=Path(os.environ['SLOT_FIXTURE'])
 name=args[args.index('--crate-name')+1]
 (root/(name+'.started')).write_text(str(os.getpid()))
 leased=sum(not (root/f'pressure{i}.reaped').exists() for i in range(2))
 assert len(list(root.glob('slot*.started')))+leased<=4,'compiler/pressure allocation exceeded four'
 until=min(float(os.environ['GZ_VERIFY_DEADLINE'])-1,time.monotonic()+8)
 while not (root/'compilers.go').exists():
  assert time.monotonic()<until,'compiler slot barrier expired'
  time.sleep(.005)
os.execvp(args[0],args)
''')
            wrapper.chmod(0o700)
            environment = {k:v for k,v in os.environ.items() if not k.startswith(("CARGO_","RUST","LLVM_"))
                           and k not in ("MAKEFLAGS","MFLAGS")}
            environment.update(CARGO_BUILD_JOBS="4", CARGO_TARGET_DIR=str(root/"target"),
                CARGO_NET_OFFLINE="true", CARGO_INCREMENTAL="0", RUSTUP_TOOLCHAIN="1.97.1",
                RUSTC_WORKSPACE_WRAPPER=str(wrapper), SLOT_FIXTURE=str(root),
                GZ_VERIFY_DEADLINE=str(min(float(os.environ.get("GZ_VERIFY_DEADLINE","inf")),time.monotonic()+60)))
            subprocess.run(["cargo","generate-lockfile","--offline"],cwd=root,env=environment,
                           capture_output=True,check=True,timeout=10)
            pressure_children = {}; transitions = []
            def wait_until(predicate):
                until=min(float(environment["GZ_VERIFY_DEADLINE"])-2,time.monotonic()+8)
                while not predicate():
                    self.assertLess(time.monotonic(),until,"actual Cargo slot transition did not occur")
                    time.sleep(.005)
            with patch.object(verify,"available_processors",return_value=4):
                with verify.pressure_compiler_allocation(environment,root) as (cargo_env,reaped):
                    self.assertEqual(environment["CARGO_BUILD_JOBS"],"4")
                    self.assertNotIn("CARGO_MAKEFLAGS",environment)
                    self.assertNotIn("CARGO_BUILD_JOBS",cargo_env)
                    fifo=Path(cargo_env["CARGO_MAKEFLAGS"].split('fifo:',1)[1])
                    self.assertEqual(fifo.stat().st_mode & 0o777,0o600)
                    def pressure(index):
                        result=verify.profile_process.run([sys.executable,"-I","-B","-c",
                            "from pathlib import Path; import os,time; r=Path(os.environ['SLOT_FIXTURE']); "
                            f"r.joinpath('pressure{index}.started').touch(); until=time.monotonic()+8\n"
                            f"while not r.joinpath('pressure{index}.stop').exists():\n"
                            " assert time.monotonic()<until\n time.sleep(.005)\n"],
                            cwd=root,env=environment,directory=root,label=f"pressure-{index}",
                            timeout=10,termination_grace=.05,on_start=lambda child:pressure_children.setdefault(index,child))
                        result.check_returncode()
                        self.assertEqual(pressure_children[index].returncode,0)
                        (root/f"pressure{index}.reaped").touch()
                        reaped(index)
                    def cargo():
                        result=verify.profile_process.run(["cargo","build","--workspace","--locked","--offline","--message-format=json"],
                            cwd=root,env=cargo_env,directory=root,label="compiler",timeout=20,termination_grace=.05)
                        result.check_returncode()
                        return verify.cargo_build_rows(result.stdout)
                    def control():
                        count=lambda:len(list(root.glob('slot*.started')))
                        wait_until(lambda:all((root/f'pressure{i}.started').exists() for i in range(2)) and count()>=2)
                        # With both leases live, a third compiler cannot start.
                        time.sleep(.05); self.assertEqual(count(),2); transitions.append((2,2))
                        (root/'pressure0.stop').touch()
                        wait_until(lambda:(root/'pressure0.reaped').exists() and count()>=3)
                        self.assertEqual(count(),3); transitions.append((3,1))
                        (root/'pressure1.stop').touch()
                        wait_until(lambda:(root/'pressure1.reaped').exists() and count()==4)
                        transitions.append((4,0)); (root/'compilers.go').touch()
                    _,_,rows,_=verify.profile_process.run_many([
                        lambda:pressure(0),lambda:pressure(1),cargo,control],workers=4)
                    self.assertEqual(len(rows),4)
                    self.assertTrue(all(not row['fresh'] for row in rows))
                self.assertFalse(fifo.exists())
                self.assertFalse(list(root.glob('cargo-cpu-*')))
            self.assertEqual(transitions,[(2,2),(3,1),(4,0)])
            self.assertTrue(all(sum(pair)==4 for pair in transitions))
            self.assertTrue(all(child.returncode==0 for child in pressure_children.values()))

    def test_cargo_fifo_refuses_foreign_context_and_preserves_other_host_policy(self):
        import time
        with tempfile.TemporaryDirectory(prefix="gz-cargo-fifo-guards-") as temporary:
            root=Path(temporary).resolve()
            base={"CARGO_BUILD_JOBS":"4","GZ_VERIFY_DEADLINE":str(min(
                float(os.environ.get("GZ_VERIFY_DEADLINE","inf")),time.monotonic()+30))}
            with patch.object(verify,"available_processors",return_value=4):
                for name in ("CARGO_MAKEFLAGS","MAKEFLAGS","MFLAGS"):
                    with self.subTest(name=name),self.assertRaisesRegex(ValueError,"foreign"):
                        with verify.pressure_compiler_allocation(dict(base,**{name:'--jobserver-auth=fifo:/foreign'}),root):
                            self.fail("foreign jobserver admitted")
                self.assertFalse(list(root.iterdir()))
                for error in (RuntimeError("owned cleanup failed"),verify.profile_process.CommandInterrupted(signal.SIGTERM)):
                    with self.subTest(error=type(error).__name__),self.assertRaises(type(error)):
                        with verify.pressure_compiler_allocation(base,root) as (_,reaped):
                            reaped(0)
                            raise error  # The unconfirmed second child keeps its lease until batch abort.
                    self.assertFalse(list(root.iterdir()))
                with self.assertRaisesRegex(ValueError,"repeated"):
                    with verify.pressure_compiler_allocation(base,root) as (_,reaped):
                        reaped(0);reaped(0)
                self.assertFalse(list(root.iterdir()))
            with patch.object(verify,"available_processors",return_value=32):
                with verify.pressure_compiler_allocation(dict(base,CARGO_BUILD_JOBS='8'),root) as (env,reaped):
                    self.assertEqual(env,dict(base,CARGO_BUILD_JOBS='8'))
                    self.assertIsNone(reaped)
                self.assertFalse(list(root.iterdir()))

    def test_pressure_reap_callback_does_not_free_an_unconfirmed_failed_cleanup(self):
        from unittest.mock import Mock
        with tempfile.TemporaryDirectory(prefix="gz-reap-callback-") as temporary:
            root=Path(temporary).resolve();source=root/verify.local_release_scope.SERIAL
            source.parent.mkdir(parents=True);source.write_text('// controlled source\n')
            target=root/'target';target.mkdir();exe=target/'serial';exe.write_bytes(b'controlled executable')
            artifact={'profile':{'test':True},'target':{'src_path':str(source),'kind':['example']},
                      'executable':str(exe),'filenames':[str(exe)]}
            env=dict(os.environ,CARGO_TARGET_DIR=str(target),LLVM_PROFILE_FILE=str(root/'raw/%p.profraw'))
            for failure in (RuntimeError('owned cleanup failed'),verify.profile_process.CommandInterrupted(signal.SIGTERM)):
                callback=Mock()
                with self.subTest(failure=type(failure).__name__),patch.object(verify.profile_process,'run',side_effect=failure):
                    with self.assertRaises(type(failure)):
                        verify.local_release_scope.pressure_cases(root,root,env,[artifact],on_reaped=callback)
                callback.assert_not_called()
                self.assertFalse((root/'local-pressure.json').exists())
            failure = RuntimeError('batch retirement could not be confirmed')
            callback = Mock()
            with patch.object(verify.profile_process, 'run_many', side_effect=failure):
                with self.assertRaises(RuntimeError) as raised:
                    verify.local_release_scope.pressure_cases(root, root, env, [artifact], on_reaped=callback)
            self.assertIs(raised.exception, failure)
            callback.assert_not_called()
            # Controlled completed-owner records isolate observational clocks;
            # the separate real harness tests authenticate actual LLVM output.
            import json
            (root / 'raw').mkdir()
            def completed(jobs, *, workers):
                self.assertEqual(workers, 2)
                self.assertEqual(len(jobs), 9)
                callback.assert_not_called()
                results = []
                for job in jobs:
                    case = job['command'][-1]
                    stdout = f'test {case} ... ok\ntest result: ok. 1 passed; 0 failed; 0 ignored;\n'
                    (root / (job['label']+'.stdout')).write_text(stdout)
                    (root / (job['label']+'.stderr')).write_text('')
                    (root / 'raw' / (job['label']+'-1.profraw')).write_bytes(b'controlled unit fixture')
                    results.append(subprocess.CompletedProcess(job['command'], 0, stdout, ''))
                callback.assert_not_called()
                return results
            for readings, expected in (([10., 13.25], 3.25), ([10., 9.], None),
                    ([10., float('inf')], None), ([10., float('nan')], None),
                    ([RuntimeError('clock unavailable')], None), ([10., RuntimeError('clock unavailable')], None)):
                callback = Mock()
                with self.subTest(readings=readings), \
                        patch.object(verify.profile_process, 'run_many', side_effect=completed), \
                        patch.object(verify.local_release_scope.time, 'monotonic', side_effect=readings):
                    verify.local_release_scope.pressure_cases(root, root, env, [artifact], on_reaped=callback)
                self.assertEqual([call.args for call in callback.call_args_list], [(0,), (1,)])
                receipt = json.loads((root / 'local-pressure.json').read_text())
                if expected is None: self.assertNotIn('batch_elapsed_seconds', receipt)
                else: self.assertEqual(receipt['batch_elapsed_seconds'], expected)
                verify.local_release_scope.check_pressure_receipt(root, receipt)
