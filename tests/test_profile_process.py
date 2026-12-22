# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Actual bounded child-process controls; no Cargo, SDK or product execution."""
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("profile_process", ROOT / "scripts/profile_process.py")
profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profile)


class ProfileProcessTests(unittest.TestCase):
    def invoke(self, source, directory, **bounds):
        return profile.run([sys.executable, "-c", source], cwd=directory,
                           env=dict(os.environ, PROFILE_CONTROL="preserved"),
                           directory=directory, label="control", **bounds)

    def test_success_and_failure_keep_channels_exit_environment_and_cwd(self):
        for code in (0, 7):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as directory:
                source = ("import os,sys; from pathlib import Path; "
                          "print(os.environ['PROFILE_CONTROL']); print(Path.cwd()); "
                          f"print('diagnostic',file=sys.stderr); sys.exit({code})")
                result = self.invoke(source, directory, timeout=10)
                self.assertEqual(result.returncode, code)
                self.assertEqual(result.stdout, f"preserved\n{directory}\n")
                self.assertEqual(result.stderr, "diagnostic\n")
                for name in ("stdout", "stderr"):
                    self.assertEqual((Path(directory) / f"control.{name}").read_text(),
                                     getattr(result, name))

    def test_timeout_retains_partial_output_and_reaps_a_child_ignoring_term(self):
        with tempfile.TemporaryDirectory() as directory:
            source = ("import os,signal,time; from pathlib import Path; "
                      "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                      "Path('pid').write_text(str(os.getpid())); "
                      "print('ready',flush=True); time.sleep(60)")
            with self.assertRaises(subprocess.TimeoutExpired):
                self.invoke(source, directory, timeout=2, termination_grace=0.1)
            pid = int((Path(directory) / "pid").read_text())
            self.assertEqual((Path(directory) / "control.stdout").read_text(), "ready\n")
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)

    def test_output_overflow_is_failure_and_retained_channel_has_a_hard_bound(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(RuntimeError, "exceeded"):
                self.invoke("import os; os.write(1,b'x'*8192)", directory,
                            timeout=10, output_limit=1024, termination_grace=0)
            self.assertEqual((Path(directory) / "control.stdout").read_bytes(), b"x" * 1024)

    def test_both_pipes_are_drained_without_waiting_for_the_other_channel(self):
        with tempfile.TemporaryDirectory() as directory:
            source = "import os; os.write(2,b'e'*1048576); os.write(1,b'o'*1048576)"
            result = self.invoke(source, directory, timeout=10)
            self.assertEqual(result.returncode, 0)
            self.assertEqual(result.stdout, "o" * 1048576)
            self.assertEqual(result.stderr, "e" * 1048576)

    def test_closed_pipes_do_not_turn_a_live_child_into_success(self):
        with tempfile.TemporaryDirectory() as directory:
            source = ("import os,time; from pathlib import Path; "
                      "Path('pid').write_text(str(os.getpid())); "
                      "os.close(1); os.close(2); time.sleep(60)")
            with self.assertRaises(subprocess.TimeoutExpired):
                self.invoke(source, directory, timeout=2, termination_grace=0.1)
            pid = int((Path(directory) / "pid").read_text())
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)

    def test_existing_transcript_is_never_replaced(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "control.stdout"
            path.write_text("original")
            with self.assertRaises(FileExistsError):
                self.invoke("raise SystemExit('must not execute')", directory)
            self.assertEqual(path.read_text(), "original")

    def test_start_observer_sees_the_owned_child_before_its_handshake(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            observations = []
            source = ("import os,time; from pathlib import Path; "
                      "deadline=time.monotonic()+5\n"
                      "while not Path('observed').exists():\n"
                      " if time.monotonic()>=deadline: raise SystemExit(17)\n"
                      " time.sleep(0.01)\n"
                      "print(os.getpid())")

            def observed(process):
                observations.append((process.pid, os.getpgid(process.pid), process.returncode))
                (root / "observed").write_text(str(process.pid))

            result = self.invoke(source, directory, timeout=10, on_start=observed)
            self.assertEqual(result.returncode, 0)
            pid = int(result.stdout.strip())
            self.assertEqual(observations, [(pid, pid, None)])
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)

    def test_start_observer_failure_retires_and_reaps_its_child(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            observed = []

            def refused(process):
                observed.append(process)
                deadline = time.monotonic() + 5
                while not (root / "printed").exists():
                    self.assertLess(time.monotonic(), deadline)
                    time.sleep(0.01)
                raise ValueError("identity observation failed")

            with self.assertRaisesRegex(ValueError, "identity observation failed"):
                self.invoke("import os,time; from pathlib import Path; "
                            "os.write(1,b'partial before observation failed\\n'); "
                            "Path('printed').write_text('ready'); time.sleep(60)", directory, timeout=10,
                            termination_grace=0.1, on_start=refused)
            self.assertEqual(len(observed), 1)
            self.assertIsNotNone(observed[0].returncode)
            with self.assertRaises(ProcessLookupError):
                os.kill(observed[0].pid, 0)
            self.assertTrue((Path(directory) / "control.stdout").is_file())
            self.assertTrue((Path(directory) / "control.stderr").is_file())
            self.assertEqual((root / "control.stdout").read_text(),
                             "partial before observation failed\n")

    def test_controller_term_and_repeated_hup_retire_the_child_before_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            helper = str(ROOT / "scripts/profile_process.py")
            child = ("import os,signal,time; from pathlib import Path; "
                     "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                     "Path('pid').write_text(str(os.getpid())); print('ready',flush=True); time.sleep(60)")
            controller = f"""import importlib.util,os,sys
from pathlib import Path
spec=importlib.util.spec_from_file_location('profile_process',{helper!r})
profile=importlib.util.module_from_spec(spec); spec.loader.exec_module(profile)
retire=profile._retire
def observed_retire(process,grace):
    Path('retiring').write_text(str(process.pid))
    retire(process,grace)
profile._retire=observed_retire
try:
    profile.run([sys.executable,'-c',{child!r}],cwd=Path.cwd(),env=os.environ.copy(),directory=Path.cwd(),label='control',timeout=60,termination_grace=1)
except profile.CommandInterrupted as error:
    print(str(error),flush=True)
    raise SystemExit(23)
raise SystemExit(99)
"""
            command = subprocess.Popen([sys.executable, "-c", controller], cwd=root,
                                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            pid, identity = None, None
            def until_file(name):
                deadline = time.monotonic() + 5
                while not (root / name).exists():
                    self.assertIsNone(command.poll(), "controller exited before checkpoint")
                    self.assertLess(time.monotonic(), deadline, name)
                    time.sleep(0.01)
            try:
                until_file("pid")
                pid = int((root / "pid").read_text())
                identity = Path(f"/proc/{pid}/stat").read_text().split(") ", 1)[1].split()[19]
                command.send_signal(signal.SIGTERM)
                until_file("retiring")
                command.send_signal(signal.SIGHUP)
                stdout, stderr = command.communicate(timeout=10)
                self.assertEqual(command.returncode, 23, stderr.decode())
                self.assertIn(f"interrupted by signal {signal.SIGTERM}", stdout.decode())
                with self.assertRaises(ProcessLookupError):
                    os.kill(pid, 0)
                self.assertEqual((root / "control.stdout").read_text(), "ready\n")
            finally:
                if command.poll() is None:
                    command.kill()
                command.communicate(timeout=5)
                status = Path(f"/proc/{pid}/stat") if pid else None
                if status is not None and status.exists():
                    actual = status.read_text().split(") ", 1)[1].split()[19]
                    if actual == identity:
                        os.killpg(pid, signal.SIGKILL)

    def test_signal_after_normal_reap_never_signals_an_unpinned_group(self):
        with tempfile.TemporaryDirectory() as directory:
            spawn = profile.subprocess.Popen
            def finish_then_signal(*args, **kwargs):
                process = spawn(*args, **kwargs)
                wait = process.wait
                def interrupted_wait(*wait_args, **wait_kwargs):
                    result = wait(*wait_args, **wait_kwargs)
                    os.kill(os.getpid(), signal.SIGTERM)
                    return result
                process.wait = interrupted_wait
                return process
            previous = {number: signal.getsignal(number)
                        for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
            with patch.object(profile.subprocess, "Popen", side_effect=finish_then_signal), \
                 patch.object(profile.os, "killpg") as group_signal:
                with self.assertRaises(profile.CommandInterrupted):
                    self.invoke("print('complete')", directory, timeout=10)
                group_signal.assert_not_called()
            self.assertEqual({number: signal.getsignal(number) for number in previous}, previous)

    def test_successful_private_deadline_preserves_direct_and_nested_sibling_budget(self):
        import threading
        for nested in (False, True):
            with self.subTest(nested=nested), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                common = time.monotonic() + 20
                private = time.monotonic() + 7.5
                child_deadline = private - .2 if nested else private
                finished = threading.Event()
                observed = []
                child = dict(command=[sys.executable, "-c",
                    "import os; print(os.environ['GZ_VERIFY_DEADLINE'])"],
                    cwd=root, env=dict(os.environ, GZ_VERIFY_DEADLINE=str(child_deadline)),
                    directory=root, label="short", termination_grace=0)
                if nested:
                    # The child owns an earlier self-deadline while its capture
                    # keeps the later private cleanup deadline, below common.
                    child["supervisor_deadline"] = private

                def short():
                    result = profile.run_many([child], workers=1)[0] if nested else profile.run(**child)
                    self.assertEqual(result.returncode, 0)
                    self.assertEqual(float(result.stdout), child_deadline)
                    finished.set()
                    return result

                def sibling():
                    self.assertTrue(finished.wait(5), "short child never completed")
                    observed.append(profile._PARALLEL.context.deadline)
                    # Cross the short command's work cutoff (private minus its
                    # unchanged five-second cleanup allowance), not common's.
                    source = ("import time; "
                              f"time.sleep(max(0,{private - 5 + .4!r}-time.monotonic())); "
                              "print('sibling finished')")
                    return profile.run([sys.executable, "-c", source], cwd=root,
                        env=dict(os.environ, GZ_VERIFY_DEADLINE=str(common)),
                        directory=root, label="sibling", timeout=10, termination_grace=0)

                with patch.dict(os.environ, GZ_VERIFY_DEADLINE=str(common)):
                    results = profile.run_many([short, sibling], workers=2)
                self.assertEqual([r.returncode for r in results], [0, 0])
                self.assertEqual(results[1].stdout, "sibling finished\n")
                self.assertEqual(observed, [common])

    def test_queued_private_deadline_expires_before_launch_and_reaps_its_sibling(self):
        import threading
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            common = time.monotonic() + 20
            started = threading.Event()
            observed = []
            source = ("import os,signal,time; from pathlib import Path; "
                      "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                      "Path('blocker.pid').write_text(str(os.getpid())); "
                      "print('blocker ready',flush=True); time.sleep(60)")

            def blocker():
                return profile.run([sys.executable, "-c", source], cwd=root,
                    env=dict(os.environ), directory=root, label="blocker", timeout=30,
                    termination_grace=.1, on_start=lambda process: started.set())

            def queued():
                self.assertTrue(started.wait(5), "blocker never acquired its slot")
                observed.append(profile._PARALLEL.context.deadline)
                return profile.run([sys.executable, "-c",
                    "from pathlib import Path; Path('queued-launched').touch()"], cwd=root,
                    env=dict(os.environ, GZ_VERIFY_DEADLINE=str(time.monotonic() + 7.1)),
                    directory=root, label="queued", termination_grace=.1)

            began = time.monotonic()
            with patch.dict(os.environ, GZ_VERIFY_DEADLINE=str(common)), \
                    patch.object(profile, "_parallel_process_limit", return_value=1):
                with self.assertRaises(subprocess.TimeoutExpired):
                    profile.run_many([blocker, queued], workers=2)
            self.assertLess(time.monotonic() - began, 6)
            self.assertEqual(observed, [common])
            self.assertFalse((root / "queued-launched").exists())
            self.assertFalse((root / "queued.stdout").exists())
            pid = int((root / "blocker.pid").read_text())
            with self.assertRaises(ProcessLookupError):
                os.kill(pid, 0)
            self.assertEqual((root / "blocker.stdout").read_text(), "blocker ready\n")

    def test_expired_running_private_child_still_cancels_and_reaps_siblings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            common = time.monotonic() + 20
            private = time.monotonic() + 7.5
            source = ("import os,signal,sys,time; from pathlib import Path; "
                      "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                      "Path(sys.argv[1]+'.pid').write_text(str(os.getpid())); "
                      "print(sys.argv[1]+' ready',flush=True); time.sleep(60)")
            jobs = [dict(command=[sys.executable, "-c", source, label], cwd=root,
                         env=dict(os.environ, GZ_VERIFY_DEADLINE=str(cap)),
                         directory=root, label=label, timeout=30, termination_grace=.1)
                    for label, cap in (("short", private), ("sibling", common))]
            began = time.monotonic()
            with patch.dict(os.environ, GZ_VERIFY_DEADLINE=str(common)), \
                    patch.object(profile, "_parallel_process_limit", return_value=2):
                with self.assertRaises(subprocess.TimeoutExpired):
                    profile.run_many(jobs, workers=2)
            self.assertLess(time.monotonic() - began, 6)
            for label in ("short", "sibling"):
                pid = int((root / (label + ".pid")).read_text())
                with self.assertRaises(ProcessLookupError):
                    os.kill(pid, 0)
                self.assertEqual((root / (label + ".stdout")).read_text(), label + " ready\n")


class BinaryProfileProcessTests(unittest.TestCase):
    @staticmethod
    def consume(reader):
        body = bytearray()
        while block := reader.read(65536):
            body.extend(block)
        return bytes(body)

    def invoke(self, source, directory, consumer, **bounds):
        return profile.run([sys.executable, "-c", source], cwd=directory,
            env=dict(os.environ, PROFILE_CONTROL="preserved"), directory=directory,
            label="binary", stdout_consumer=consumer, stdout_limit=bounds.pop("stdout_limit", 2**20),
            timeout=bounds.pop("timeout", 10), termination_grace=.1, **bounds)

    def assert_reaped(self, processes):
        self.assertTrue(processes)
        for process in processes:
            self.assertIsNotNone(process.returncode)
            with self.assertRaises(ProcessLookupError): os.kill(process.pid, 0)

    def test_binary_stream_preserves_bytes_and_drains_stderr_before_stdout(self):
        for code in (0, 7):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as directory:
                bodies = []; processes = []
                source = ("import os,sys; from pathlib import Path; "
                    "assert os.environ['PROFILE_CONTROL']=='preserved'; "
                    "assert Path.cwd()==Path(" + repr(directory) + "); "
                    "os.write(2,b'e'*262144); "
                    "sys.stdout.buffer.write(bytes(range(256))*1024); sys.stdout.buffer.flush(); "
                    f"os.close(1); sys.exit({code})")
                result = self.invoke(source, directory, lambda reader: bodies.append(self.consume(reader)),
                                     on_start=processes.append)
                self.assertEqual(bodies, [bytes(range(256))*1024])
                self.assertEqual(result.stdout, "")
                self.assertEqual(result.stderr, "e"*262144)
                self.assertEqual(result.returncode, code)
                self.assertEqual((Path(directory)/"binary.stderr").read_bytes(), b"e"*262144)
                self.assert_reaped(processes)

    def test_parser_failure_and_early_return_cannot_leave_a_streaming_child_alive(self):
        for mode in ("failure", "early", "oversize_read", "unbounded_read"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                processes = []; original = ValueError("controlled parser refusal")
                source = ("import os,signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                          "os.write(1,b'x'*262144); time.sleep(60)")
                def parser(reader):
                    self.assertEqual(reader.read(1), b"x")
                    if mode == "failure": raise original
                    if mode == "oversize_read": reader.read(8*1024**2+1)
                    if mode == "unbounded_read": reader.read(-1)
                with self.assertRaises((ValueError, RuntimeError)) as raised:
                    self.invoke(source, directory, parser, on_start=processes.append)
                if mode == "failure": self.assertIs(raised.exception, original)
                self.assert_reaped(processes)
        with tempfile.TemporaryDirectory() as directory:
            processes = []; original = RuntimeError("controlled consumer launch refusal")
            with patch.object(profile.threading.Thread, "start", side_effect=original):
                with self.assertRaises(RuntimeError) as raised:
                    self.invoke("import time; time.sleep(60)", directory, self.consume, on_start=processes.append)
            self.assertIs(raised.exception, original)
            self.assert_reaped(processes)

    def test_binary_and_stderr_limits_are_hard_failures_with_owned_reaping(self):
        for channel in (1, 2):
            with self.subTest(channel=channel), tempfile.TemporaryDirectory() as directory:
                processes = []; delivered = []
                def parser(reader):
                    while block := reader.read(128): delivered.append(block)
                source = f"import os,time; os.write({channel},b'x'*262144); time.sleep(60)"
                with self.assertRaises((RuntimeError, ValueError)):
                    self.invoke(source, directory, parser, stdout_limit=1024, output_limit=1024,
                                on_start=processes.append)
                self.assertLessEqual(sum(map(len, delivered)), 1024)
                self.assertLessEqual((Path(directory)/"binary.stderr").stat().st_size, 1024)
                self.assert_reaped(processes)

    def test_stream_eof_does_not_override_live_child_timeout_or_expired_common_budget(self):
        with tempfile.TemporaryDirectory() as directory:
            processes = []
            source = ("import os,signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                      "os.close(1); os.close(2); time.sleep(60)")
            with self.assertRaises(subprocess.TimeoutExpired):
                self.invoke(source, directory, self.consume, timeout=2, on_start=processes.append)
            self.assert_reaped(processes)
        with tempfile.TemporaryDirectory() as directory, \
                patch.dict(os.environ, GZ_VERIFY_DEADLINE=str(time.monotonic()-1)), \
                patch.object(profile.subprocess, "Popen") as launch:
            with self.assertRaises(subprocess.TimeoutExpired):
                self.invoke("raise AssertionError('must not launch')", directory, self.consume)
            launch.assert_not_called()

    def test_parallel_parser_failure_cancels_and_reaps_streaming_sibling(self):
        for mode in ("read", "guard"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                ready = threading.Event(); processes = []; original = ValueError("controlled peer failure")
                def parser(reader):
                    ready.set()
                    if mode == "read": return self.consume(reader)
                    while True:
                        profile.check_budget(os.environ)
                        time.sleep(.01)
                def stream_job():
                    return self.invoke("import os,time; os.write(1,b'x'); time.sleep(60)", directory,
                                       parser, on_start=processes.append)
                def failure():
                    self.assertTrue(ready.wait(5), "stream consumer was never admitted")
                    raise original
                with self.assertRaises(ValueError) as raised:
                    profile.run_many([stream_job, failure], workers=2)
                self.assertIs(raised.exception, original)
                self.assert_reaped(processes)

    def test_owner_signal_during_binary_launch_preserves_signal_and_reaps_child(self):
        with tempfile.TemporaryDirectory() as directory:
            processes = []
            previous = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
            def started(process):
                processes.append(process)
                os.kill(os.getpid(), signal.SIGTERM)
            with self.assertRaises(profile.CommandInterrupted):
                self.invoke("import time; time.sleep(60)", directory, self.consume, on_start=started)
            self.assert_reaped(processes)
            self.assertEqual({number: signal.getsignal(number) for number in previous}, previous)


if __name__ == "__main__":
    unittest.main()
