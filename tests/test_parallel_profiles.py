# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Actual child-process controls for the maintained parallel capture owner."""
import contextlib
import importlib.util
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("parallel_profile_process", ROOT / "scripts/profile_process.py")
PROFILE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PROFILE)


class ParallelProfiles(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="parallel profiles ")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)

    def job(self, label, body, **options):
        return dict(command=[sys.executable, "-I", "-B", "-c", body], cwd=self.root,
                    env=dict(os.environ), directory=self.root, label=label,
                    timeout=options.pop("timeout", 10), output_limit=options.pop("output_limit", 512 * 1024),
                    termination_grace=options.pop("termination_grace", .02), **options)

    def barrier(self, label, labels, tail):
        return ("import os,signal,time; from pathlib import Path; "
                "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                f"Path({label + '.ready'!r}).write_text(str(os.getpid())); "
                "deadline=time.monotonic()+5\n"
                f"while not all(Path(p).exists() for p in {[x + '.ready' for x in labels]!r}):\n"
                " assert time.monotonic()<deadline\n time.sleep(.005)\n" + tail)

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires four available CPUs")
    def test_two_children_overlap_drain_both_channels_and_nonzero_does_not_skip_pending(self):
        first = self.barrier("first", ["first", "second"],
                             "import sys; sys.stdout.write('o'*131072); sys.stderr.write('e'*131072); sys.exit(3)")
        second = self.barrier("second", ["first", "second"],
                              "import sys; sys.stdout.write('p'*131072); sys.stderr.write('q'*131072)")
        third = "from pathlib import Path; Path('third.started').write_text('yes')"
        result = PROFILE.run_many([self.job("first", first), self.job("second", second),
                                   self.job("third", third)], workers=2)
        self.assertEqual([row.returncode for row in result], [3, 0, 0])
        self.assertEqual((result[0].stdout, result[0].stderr), ("o" * 131072, "e" * 131072))
        self.assertEqual((result[1].stdout, result[1].stderr), ("p" * 131072, "q" * 131072))
        self.assertTrue((self.root / "third.started").exists())

    def test_callable_checked_nonzero_collects_other_jobs_before_raising(self):
        def failed():
            PROFILE.run(**self.job("failed", "raise SystemExit(7)")).check_returncode()
        def other():
            return PROFILE.run(**self.job("other", "print('other completed')"))
        with self.assertRaises(subprocess.CalledProcessError) as caught:
            PROFILE.run_many([failed, other, self.job("last", "print('last completed')")])
        self.assertEqual(caught.exception.returncode, 7)
        self.assertEqual((self.root / "other.stdout").read_text(), "other completed\n")
        self.assertEqual((self.root / "last.stdout").read_text(), "last completed\n")

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "nested overlap requires two affinity CPUs")
    def test_nested_callables_share_deadline_and_global_affinity_bounded_eight_capacity(self):
        observed = []
        maximum = 0
        lock = threading.Lock()
        deadline = time.monotonic() + 30
        # Keep the original eight-job control; the full expanded ceiling has
        # a separate actual-process boundary control below.
        capacity = min(PROFILE._parallel_process_limit(), 8)
        def started(process):
            nonlocal maximum
            # Observer records ownership only; never polls, reaps or signals.
            with lock:
                observed.append(process)
                maximum = max(maximum, sum(p.returncode is None for p in observed))
                (self.root / f"{process.pid}.observed").touch()
        def batch(prefix):
            jobs = []
            for i in range(4):
                label = prefix + str(i)
                body = ("import os,time; from pathlib import Path; "
                        f"Path({label + '.ready'!r}).write_text('ready'); "
                        "limit=time.monotonic()+5\n"
                        f"while len(list(Path('.').glob('*.ready')))<{capacity} or len(list(Path('.').glob('*.observed')))<{capacity}:\n"
                        " assert time.monotonic()<limit\n time.sleep(.005)\n"
                        f"print(os.environ[{PROFILE.DEADLINE_ENV!r}])")
                job = self.job(label, body, on_start=started)
                job["env"][PROFILE.DEADLINE_ENV] = str(deadline)
                jobs.append(job)
            return PROFILE.run_many(jobs, workers=4)
        old = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        results = PROFILE.run_many([lambda: batch("a"), lambda: batch("b")], workers=2)
        self.assertEqual(maximum, capacity)
        self.assertEqual(len(observed), 8)
        self.assertTrue(all(p.returncode == 0 for p in observed))
        stamps = {float(row.stdout) for group in results for row in group}
        self.assertEqual(len(stamps), 1)
        self.assertLessEqual(stamps.pop(), deadline)
        self.assertEqual(old, {number: signal.getsignal(number) for number in old})

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires four available CPUs")
    def test_timeout_and_overflow_cancel_pending_and_reap_each_owned_resistant_child(self):
        for mode in ("timeout", "overflow"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory(dir=self.root) as directory:
                root = Path(directory)
                observed = []
                descriptors = []
                def observer(label):
                    def started(process):
                        observed.append(process)
                        descriptors.append(os.pidfd_open(process.pid))
                        (root / (label + ".observed")).touch()
                    return started
                first = self.barrier("one", ["one", "two"],
                                     "print('first partial',flush=True)\n"
                                     "while not all(Path(p).exists() for p in ['one.observed','two.observed']) or 'second partial' not in Path('two.stdout').read_text():\n"
                                     " assert time.monotonic()<deadline\n time.sleep(.005)\n" +
                                     ("time.sleep(10)" if mode == "timeout" else "os.write(1,b'x'*2048); time.sleep(10)"))
                second = self.barrier("two", ["one", "two"],
                                      "print('second partial',flush=True); time.sleep(10)")
                jobs = [self.job("one", first, timeout=2 if mode == "timeout" else 10,
                                 output_limit=1024 if mode == "overflow" else 4096, on_start=observer("one")),
                        self.job("two", second, on_start=observer("two")),
                        self.job("pending", "from pathlib import Path; Path('pending.started').touch()")]
                for job in jobs:
                    job.update(cwd=root, directory=root)
                try:
                    with self.assertRaises(subprocess.TimeoutExpired if mode == "timeout" else RuntimeError):
                        PROFILE.run_many(jobs, workers=2)
                    self.assertEqual(len(observed), 2)
                    self.assertTrue(all(p.returncode is not None for p in observed))
                    self.assertFalse((root / "pending.started").exists())
                    self.assertFalse((root / "pending.stdout").exists())
                    for process in observed:
                        with self.assertRaises(ProcessLookupError):
                            os.kill(process.pid, 0)
                    self.assertLessEqual((root / "one.stdout").stat().st_size, jobs[0]["output_limit"])
                    self.assertIn("second partial", (root / "two.stdout").read_text())
                finally:
                    for descriptor in descriptors:
                        try:
                            signal.pidfd_send_signal(descriptor, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        finally:
                            os.close(descriptor)

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires four available CPUs")
    def test_main_sigterm_joins_all_children_before_error_and_restores_handler(self):
        module = ROOT / "scripts/profile_process.py"
        child = ("import os,signal,time; from pathlib import Path; "
                 "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                 "Path(os.environ['LABEL']+'.pid').write_text(str(os.getpid())); "
                 "print('partial',flush=True); time.sleep(20)")
        script = self.root / "batch.py"
        script.write_text(
            "import importlib.util,os,signal,sys; from pathlib import Path\n"
            f"spec=importlib.util.spec_from_file_location('owner',{str(module)!r})\n"
            "owner=importlib.util.module_from_spec(spec); spec.loader.exec_module(owner)\n"
            "before=signal.getsignal(signal.SIGTERM)\njobs=[]\n"
            "for label in ['one','two','pending']:\n"
            f" jobs.append(dict(command=[sys.executable,'-I','-B','-c',{child!r}],cwd=Path.cwd(),"
            "env=dict(os.environ,LABEL=label),directory=Path.cwd(),label=label,timeout=15,termination_grace=.02))\n"
            "try:\n owner.run_many(jobs,workers=2)\n"
            "except owner.CommandInterrupted as error:\n print('interrupted',error.signal,flush=True)\n"
            "else:\n raise AssertionError('signal failed to interrupt batch')\n"
            "assert signal.getsignal(signal.SIGTERM)==before\nprint('all joined and restored',flush=True)\n")
        process = subprocess.Popen([sys.executable, "-I", "-B", str(script)], cwd=self.root,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        descriptors = []
        try:
            until = time.monotonic() + 8
            pids = []
            while len(pids) != 2:
                pids = []
                for name in ("one", "two"):
                    path = self.root / (name + ".pid")
                    output = self.root / (name + ".stdout")
                    digits = path.read_text() if path.exists() else ""
                    if (digits.isdecimal() and output.exists()
                            and "partial\n" in output.read_text()):
                        pids.append(int(digits))
                self.assertIsNone(process.poll())
                self.assertLess(time.monotonic(), until)
                time.sleep(.01)
            descriptors = [os.pidfd_open(pid) for pid in pids]
            process.send_signal(signal.SIGTERM)
            stdout, stderr = process.communicate(timeout=8)
            self.assertEqual(process.returncode, 0, stderr)
            self.assertIn("interrupted 15", stdout)
            self.assertIn("all joined and restored", stdout)
            self.assertFalse((self.root / "pending.pid").exists())
            self.assertFalse((self.root / "pending.stdout").exists())
            for pid in pids:
                with self.assertRaises(ProcessLookupError):
                    os.kill(pid, 0)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate(timeout=5)
            for descriptor in descriptors:
                try:
                    signal.pidfd_send_signal(descriptor, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                finally:
                    os.close(descriptor)

    def test_invalid_inputs_and_expired_shared_budget_refuse_before_launch(self):
        marker = self.job("marker", "from pathlib import Path; Path('started').touch()")
        for jobs, workers in [([marker], 0), ([marker], 5), ([marker], True),
                              ([marker, marker], 2), ([dict(marker, unknown=True)], 2),
                              ([marker] * 4097, 2)]:
            with self.subTest(workers=workers, count=len(jobs)), self.assertRaises(ValueError):
                PROFILE.run_many(jobs, workers=workers)
        expired = dict(marker, env={PROFILE.DEADLINE_ENV: str(time.monotonic() - 1)})
        with self.assertRaises(subprocess.TimeoutExpired):
            PROFILE.run_many([expired])
        self.assertFalse((self.root / "started").exists())
        self.assertFalse((self.root / "marker.stdout").exists())

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires four available CPUs")
    def test_fatal_cancellation_is_published_before_owned_cleanup(self):
        observed = []
        published = []
        original = PROFILE._retire
        first_pid = []
        def first_started(process):
            observed.append(process)
            first_pid.append(process.pid)
        def other_started(process):
            observed.append(process)
        def retiring(process, grace):
            if first_pid and process.pid == first_pid[0]:
                published.append(PROFILE._PARALLEL.context.cancelled.is_set())
                (self.root / "cleanup.entered").touch()
            return original(process, grace)
        first = self.barrier("one", ["one", "two"], "time.sleep(10)")
        other = self.barrier("two", ["one", "two"],
                             "while not Path('cleanup.entered').exists():\n"
                             " assert time.monotonic()<deadline\n time.sleep(.005)\n")
        with mock.patch.object(PROFILE, "_retire", side_effect=retiring):
            with self.assertRaises(subprocess.TimeoutExpired):
                PROFILE.run_many([
                    self.job("one", first, timeout=1, on_start=first_started),
                    self.job("two", other, on_start=other_started),
                    self.job("pending", "from pathlib import Path; Path('pending.started').touch()")])
        self.assertEqual(published, [True])
        self.assertEqual(len(observed), 2)
        self.assertTrue(all(process.returncode is not None for process in observed))
        self.assertFalse((self.root / "pending.started").exists())
        self.assertFalse((self.root / "pending.stdout").exists())

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires four available CPUs")
    def test_active_child_reserves_cleanup_after_nested_private_deadline_expires(self):
        observed = []
        shortened = []
        def started(process):
            observed.append(process)
        active = self.job("active", "import signal,time; from pathlib import Path; "
                          "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                          "print('active',flush=True); Path('active.ready').touch(); time.sleep(20)",
                          timeout=20, termination_grace=.1, on_start=started)
        def shorten():
            until = time.monotonic() + 5
            while not (self.root / "active.ready").exists():
                self.assertLess(time.monotonic(), until)
                time.sleep(.005)
            deadline = time.monotonic() + 6.5
            shortened.append(deadline)
            job = self.job("short", "print('nested active',flush=True); "
                           "import time; time.sleep(20)")
            job["env"][PROFILE.DEADLINE_ENV] = str(deadline)
            return PROFILE.run_many([job])
        with self.assertRaises(subprocess.TimeoutExpired):
            PROFILE.run_many([active, shorten])
        self.assertEqual(len(shortened), 1)
        self.assertLess(time.monotonic(), shortened[0] - 3)
        self.assertEqual(len(observed), 1)
        self.assertIsNotNone(observed[0].returncode)
        self.assertEqual((self.root / "active.stdout").read_text(), "active\n")
        self.assertEqual((self.root / "short.stdout").read_text(), "nested active\n")

    def test_repeated_signal_handler_never_acquires_event_condition(self):
        module = ROOT / "scripts/profile_process.py"
        script = (
            "import importlib.util,os,signal,time\n"
            f"spec=importlib.util.spec_from_file_location('owner',{str(module)!r})\n"
            "owner=importlib.util.module_from_spec(spec); spec.loader.exec_module(owner)\n"
            "context=owner._ParallelContext(time.monotonic()+10)\n"
            "old={n:signal.getsignal(n) for n in (signal.SIGTERM,signal.SIGHUP)}\n"
            "try:\n"
            " for n in old: signal.signal(n,context.interrupted)\n"
            " with context.cancelled._cond:\n"
            "  os.kill(os.getpid(),signal.SIGTERM)\n"
            "  os.kill(os.getpid(),signal.SIGHUP)\n"
            " assert context.first_signal==signal.SIGTERM\n"
            " assert not context.cancelled.is_set()\n"
            " context.cancelled.set()\n"
            " os.kill(os.getpid(),signal.SIGHUP)\n"
            " assert context.first_signal==signal.SIGTERM\n"
            "finally:\n"
            " for n,handler in old.items(): signal.signal(n,handler)\n"
            "print('lock-free first signal retained')\n")
        result = subprocess.run([sys.executable, "-I", "-B", "-c", script],
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, "lock-free first signal retained\n")

    def test_call_forwards_cleanup_and_separate_child_supervisor_deadlines(self):
        # The inner owner's deadline is intentionally too short to include this
        # monitor's cleanup reserve. An explicit later supervisor must preserve it.
        child_deadline = time.monotonic() + 2
        environment = dict(os.environ, **{PROFILE.DEADLINE_ENV: str(child_deadline)})
        def captured():
            return PROFILE.call([sys.executable, "-I", "-B", "-c",
                                 f"import os; print(os.environ[{PROFILE.DEADLINE_ENV!r}])"],
                                cwd=self.root, env=environment, capture_output=True, text=True,
                                termination_grace=.1, supervisor_deadline=time.monotonic() + 9)
        result = PROFILE.run_many([captured])[0]
        self.assertEqual(result.returncode, 0)
        self.assertEqual(float(result.stdout), child_deadline)
        body = ("import signal,time\n"
                "def stop(n,f):\n time.sleep(.08)\n print('cleanup complete',flush=True)\n raise SystemExit(0)\n"
                "signal.signal(signal.SIGTERM,stop)\nprint('ready',flush=True)\ntime.sleep(10)\n")
        output = io.StringIO()
        with contextlib.redirect_stdout(output), self.assertRaises(subprocess.TimeoutExpired):
            PROFILE.call([sys.executable, "-I", "-B", "-c", body], cwd=self.root,
                         timeout=1, termination_grace=.3, supervisor_deadline=time.monotonic() + 9)
        self.assertIn("ready\n", output.getvalue())
        self.assertIn("cleanup complete\n", output.getvalue())
        with self.assertRaises(subprocess.TimeoutExpired):
            PROFILE.call([sys.executable, "-I", "-B", "-c",
                          "from pathlib import Path; Path('too-late').touch()"], cwd=self.root,
                         termination_grace=.2, supervisor_deadline=time.monotonic() + .1)
        self.assertFalse((self.root / "too-late").exists())


    def test_exactly_five_nested_levels_keep_one_context_and_sixth_refuses_before_spawn(self):
        observed = []
        contexts = []
        deadlines = []
        def nested(level, limit):
            context = getattr(PROFILE._PARALLEL, "context", None)
            if context is not None:
                contexts.append(context)
                deadlines.append(context.deadline)
            if level == limit:
                return PROFILE.run_many([self.job("depth" + str(limit),
                    "import os; print('owned child completed'); " +
                    f"print(os.environ[{PROFILE.DEADLINE_ENV!r}])", on_start=observed.append)], workers=1)
            return PROFILE.run_many([lambda: nested(level + 1, limit)], workers=1)
        # Root->profile->work->qualifications->pressure is five run_many levels.
        value = nested(1, 5)
        for _ in range(4):
            value = value[0]
        self.assertEqual(value[0].returncode, 0)
        self.assertEqual(value[0].stdout.splitlines()[0], "owned child completed")
        self.assertEqual(float(value[0].stdout.splitlines()[1]), deadlines[0])
        self.assertEqual(len(observed), 1)
        self.assertEqual(observed[0].returncode, 0)
        self.assertEqual(len({id(context) for context in contexts}), 1)
        self.assertEqual(len(set(deadlines)), 1)
        with self.assertRaisesRegex(ValueError, "five levels"):
            nested(1, 6)
        self.assertFalse((self.root / "depth6.stdout").exists())
        self.assertEqual(len(observed), 1)
        self.assertEqual(PROFILE.MAX_BATCH_WORKERS, 4)
        self.assertEqual(PROFILE.MAX_OWNED_COMMANDS, 16)
        self.assertLessEqual(PROFILE._parallel_process_limit(), 16)

    def test_cpu_affinity_capacity_table_keeps_four_workers_and_bounded_lane_scaling(self):
        for cpus, expected in ((1, 1), (2, 2), (4, 4), (8, 8), (16, 8),
                               (17, 8), (23, 11), (24, 12), (31, 15), (32, 16), (64, 16)):
            with self.subTest(cpus=cpus), mock.patch.object(PROFILE.os, 'cpu_count', return_value=64), \
                    mock.patch.object(PROFILE.os, 'sched_getaffinity', return_value=set(range(cpus))):
                self.assertEqual(PROFILE._parallel_process_limit(), expected)
        self.assertEqual(PROFILE.MAX_BATCH_WORKERS, 4)
        self.assertEqual(PROFILE.MAX_OWNED_COMMANDS, 16)
        with self.assertRaisesRegex(ValueError, 'between one and four'):
            PROFILE.run_many([self.job('never-five-workers', 'pass')], workers=5)
        self.assertFalse((self.root / 'never-five-workers.stdout').exists())

    def test_fifo_queued_child_starts_before_later_arrival_without_poll_barging(self):
        order = []
        def observer(label):
            return lambda _: order.append(label)
        def wait_for_queue(count):
            context = PROFILE._PARALLEL.context
            until = time.monotonic() + 5
            while True:
                with context.admission:
                    if len(context.waiters) >= count:
                        return
                self.assertLess(time.monotonic(), until)
                time.sleep(.005)
        def first():
            until = time.monotonic() + 5
            while not (self.root / 'holder.ready').exists():
                self.assertLess(time.monotonic(), until)
                time.sleep(.005)
            return PROFILE.run(**self.job('first-queued', "print('first')", on_start=observer('first')))
        def later():
            wait_for_queue(1)
            return PROFILE.run(**self.job('later-arrival', "print('later')", on_start=observer('later')))
        def unblock_holder():
            wait_for_queue(2)
            (self.root / 'holder.release').touch()
        holder = self.job('holder', "import time; from pathlib import Path; Path('holder.ready').touch(); "
                          "limit=time.monotonic()+5\n"
                          "while not Path('holder.release').exists():\n"
                          " assert time.monotonic()<limit\n time.sleep(.005)\n"
                          "print('holder')", on_start=observer('holder'))
        with mock.patch.object(PROFILE, '_parallel_process_limit', return_value=1):
            results = PROFILE.run_many([holder, first, later, unblock_holder], workers=4)
        self.assertEqual(order, ['holder', 'first', 'later'])
        self.assertEqual([row.returncode for row in results[:3]], [0, 0, 0])
        self.assertEqual([row.stdout for row in results[:3]], ['holder\n', 'first\n', 'later\n'])

    def test_expired_or_cancelled_waiters_leave_fifo_without_leaking_capacity(self):
        with mock.patch.object(PROFILE, '_parallel_process_limit', return_value=1):
            context = PROFILE._ParallelContext(time.monotonic() + 30)
        context.acquire(0)
        expired = threading.Event()
        admitted = threading.Event()
        failures = []
        def expiring():
            try:
                context.acquire(20)
            except subprocess.TimeoutExpired:
                expired.set()
            except BaseException as error:
                failures.append(error)
        def following():
            try:
                context.acquire(0)
                admitted.set()
                context.release()
            except BaseException as error:
                failures.append(error)
        first = threading.Thread(target=expiring)
        second = threading.Thread(target=following)
        held = True
        try:
            first.start()
            until = time.monotonic() + 2
            while True:
                with context.admission:
                    if context.waiters:
                        break
                self.assertLess(time.monotonic(), until)
                time.sleep(.001)
            second.start()
            until = time.monotonic() + 2
            while True:
                with context.admission:
                    if len(context.waiters) == 2:
                        break
                self.assertLess(time.monotonic(), until)
                time.sleep(.001)
            # Shorten the shared budget after both tickets are observable; do
            # not rely on winning a subsecond enqueue/expiry race or renew it.
            context.shorten(time.monotonic() + 5)
            self.assertTrue(expired.wait(2), 'expired ticket did not retire')
            self.assertFalse(admitted.is_set())
            context.release()
            held = False
            first.join(2); second.join(2)
            self.assertFalse(first.is_alive() or second.is_alive())
            self.assertEqual(failures, [])
            self.assertTrue(admitted.is_set())
            self.assertEqual(context.available, context.capacity)
            self.assertEqual(list(context.waiters), [])
        finally:
            context.cancelled.set()
            if held:
                context.release()
            for worker in (first, second):
                if worker.ident is not None:
                    worker.join(2)

        with mock.patch.object(PROFILE, '_parallel_process_limit', return_value=1):
            cancelled = PROFILE._ParallelContext(time.monotonic() + 10)
        cancelled.acquire(0)
        errors = []
        def waiting():
            try:
                cancelled.acquire(0)
            except BaseException as error:
                errors.append(error)
        workers = [threading.Thread(target=waiting) for _ in range(2)]
        try:
            for worker in workers:
                worker.start()
            until = time.monotonic() + 2
            while True:
                with cancelled.admission:
                    if len(cancelled.waiters) == 2:
                        break
                self.assertLess(time.monotonic(), until)
                time.sleep(.005)
            cancelled.cancelled.set()
        finally:
            cancelled.cancelled.set()
            cancelled.release()
            for worker in workers:
                if worker.ident is not None:
                    worker.join(2)
        self.assertTrue(all(not worker.is_alive() for worker in workers))
        self.assertEqual(len(errors), 2)
        self.assertTrue(all(isinstance(error, PROFILE._BatchCancelled) for error in errors))
        self.assertEqual(list(cancelled.waiters), [])
        self.assertEqual(cancelled.available, cancelled.capacity)

    @unittest.skipIf(PROFILE._parallel_process_limit() < 2, "overlap requires two command slots")
    def test_shared_channel_budget_bounds_concurrent_output_and_cleanup_drains(self):
        lock = threading.Lock()
        reserved = {"stdout": 0, "stderr": 0}
        limit = 32768
        def budget(channel, requested):
            with lock:
                allowed = min(requested, limit - reserved[channel])
                reserved[channel] += allowed
                return allowed
        observed = []
        descriptors = []
        def started(process):
            observed.append(process)
            descriptors.append(os.pidfd_open(process.pid))
        jobs = [self.job(label, self.barrier(label, ["one", "two"],
                    "os.write(1,b'o'*24000); os.write(2,b'e'*24000); time.sleep(10)"),
                    channel_budget=budget, on_start=started) for label in ("one", "two")]
        jobs.append(self.job("pending", "from pathlib import Path; Path('pending.started').touch()"))
        try:
            with self.assertRaises(RuntimeError):
                PROFILE.run_many(jobs, workers=2)
            self.assertEqual(len(observed), 2)
            self.assertTrue(all(process.returncode is not None for process in observed))
            self.assertFalse((self.root / "pending.started").exists())
            for channel in reserved:
                actual = sum((self.root / (label + "." + channel)).stat().st_size for label in ("one", "two"))
                self.assertEqual(actual, reserved[channel])
                self.assertLessEqual(actual, limit)
            self.assertEqual(reserved["stdout"], limit)
        finally:
            for descriptor in descriptors:
                try:
                    signal.pidfd_send_signal(descriptor, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                finally:
                    os.close(descriptor)

    def test_invalid_shared_allowance_keeps_partial_failure_and_reaps_child(self):
        observed = []
        for value in (-1, True, 999999):
            with self.subTest(value=value):
                label = "invalid-" + str(value)
                with self.assertRaisesRegex(ValueError, "shared channel allowance"):
                    PROFILE.run(**self.job(label, "import os,time; os.write(1,b'actual'); time.sleep(10)",
                                          on_start=observed.append, channel_budget=lambda _channel, _size: value))
                self.assertEqual((self.root / (label + ".stdout")).read_bytes(), b"")
                self.assertIsNotNone(observed[-1].returncode)

    def sixteen_boundary(self, failure=False):
        observed = []
        contexts = []
        errors = []
        maximum = 0
        lock = threading.Lock()
        stop = threading.Event()
        def started(label):
            def actual(process):
                nonlocal maximum
                with lock:
                    observed.append((label, process))
                    maximum = max(maximum, sum(p.returncode is None for _, p in observed))
                    if not contexts:
                        contexts.append(PROFILE._PARALLEL.context)
            return actual
        def coordinate():
            try:
                until = time.monotonic() + 5
                while not stop.is_set():
                    with lock:
                        context = contexts[0] if contexts else None
                        count = len(observed)
                    queued = 0
                    if context is not None:
                        with context.admission:
                            queued = len(context.waiters)
                    if count >= 16 and len(list(self.root.glob('*.ready'))) >= 16 and queued:
                        with lock:
                            self.assertEqual(len(observed), 16)
                            self.assertEqual(maximum, 16)
                            label = observed[0][0]
                        if failure:
                            (self.root / 'overflow-owner').write_text(label)
                        else:
                            (self.root / 'release').touch()
                        return
                    self.assertLess(time.monotonic(), until, 'sixteen owners/queued ceiling not observed')
                    time.sleep(.005)
            except BaseException as error:
                errors.append(error)
                (self.root / 'release').touch()
        def inner(group, lane):
            jobs = []
            for number in range(4):
                label = f'owner-{group}-{lane}-{number}'
                body = ("import os,signal,time; from pathlib import Path; "
                        "signal.signal(signal.SIGTERM,signal.SIG_IGN); "
                        f"print('partial {label}',flush=True); Path({label + '.ready'!r}).touch(); "
                        "until=time.monotonic()+5\n"
                        "while not Path('release').exists():\n"
                        f" if Path('overflow-owner').exists() and Path('overflow-owner').read_text()=={label!r}:\n"
                        "  os.write(1,b'x'*2048); time.sleep(30)\n"
                        " assert time.monotonic()<until\n time.sleep(.005)\n"
                        "print('completed',flush=True)\n")
                jobs.append(self.job(label, body, on_start=started(label), output_limit=1024))
            return PROFILE.run_many(jobs, workers=4)
        def middle(group):
            return PROFILE.run_many([lambda lane=lane: inner(group, lane) for lane in range(2)], workers=2)
        coordinator = threading.Thread(target=coordinate)
        coordinator.start()
        try:
            # Simulate the 32-CPU allocation on every standard CI host. These
            # are tiny blocked children, not a claim about host CPU capacity.
            with mock.patch.object(PROFILE, '_parallel_process_limit', return_value=16):
                if failure:
                    with self.assertRaises(RuntimeError):
                        PROFILE.run_many([lambda group=group: middle(group) for group in range(4)], workers=4)
                else:
                    PROFILE.run_many([lambda group=group: middle(group) for group in range(4)], workers=4)
        finally:
            stop.set()
            coordinator.join(2)
        self.assertFalse(coordinator.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(maximum, 16)
        self.assertEqual(len(observed), 16 if failure else 32)
        self.assertTrue(all(process.returncode is not None for _, process in observed))
        self.assertEqual(contexts[0].available, 16)
        self.assertEqual(list(contexts[0].waiters), [])
        for label, process in observed:
            self.assertIn('partial ' + label, (self.root / (label + '.stdout')).read_text())
            self.assertLessEqual((self.root / (label + '.stdout')).stat().st_size, 1024)
            if not failure:
                self.assertEqual(process.returncode, 0)

    def test_sixteen_actual_owners_overlap_but_queued_jobs_never_exceed_the_ceiling(self):
        self.sixteen_boundary()

    def test_sixteen_owner_overflow_cancels_pending_and_reaps_all_resistant_children(self):
        self.sixteen_boundary(failure=True)
