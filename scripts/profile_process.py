# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Bound a coverage command while preserving separate, partial output files."""
import os
from collections import deque
import math
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import tempfile
import threading
import time


# Forty-five minutes is the performance goal, not the fault-watchdog bound.
# Current jobs have a finite sixty-minute watchdog; inherited deadlines and
# operation/cleanup reserves still shorten it. This is not a claimed speedup.
VERIFICATION_SECONDS = 60 * 60
DEADLINE_ENV = "GZ_VERIFY_DEADLINE"


def start_budget(env):
    """Start once; exported snapshots and nested qualifiers may only shorten it."""
    deadline = time.monotonic() + VERIFICATION_SECONDS
    if DEADLINE_ENV in env:
        inherited = float(env[DEADLINE_ENV])
        if not math.isfinite(inherited) or inherited <= 0:
            raise ValueError("invalid verification deadline")
        deadline = min(deadline, inherited)
    env[DEADLINE_ENV] = str(deadline)
    return deadline


def remaining_budget(env, reserve=0):
    value = env.get(DEADLINE_ENV)
    if value is None:
        return None
    deadline = float(value)
    if not math.isfinite(deadline) or deadline <= 0:
        raise ValueError("invalid verification deadline")
    available = deadline - time.monotonic() - reserve
    if available <= 0:
        raise subprocess.TimeoutExpired("verification budget exhausted", VERIFICATION_SECONDS)
    return available


class CommandInterrupted(RuntimeError):
    """A controller signal must escape selectors' ordinary EINTR retry path."""
    def __init__(self, number):
        self.signal = number
        super().__init__(f"profile command interrupted by signal {number}")


def _retire(process, grace):
    # A signal can arrive just after wait() reaps a normally completed child.
    # Its PID is no longer pinned, so never signal that process group again.
    if process.returncode is not None:
        return
    # Do not reap before the final group signal: retaining our direct child's
    # PID prevents an unrelated process group from reusing this identity.
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    time.sleep(grace)
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait(timeout=5)


_STREAM = threading.local()


def check_budget(env, reserve=0):
    """Check the original deadline and any owned streaming/batch cancellation."""
    reader = getattr(_STREAM, "reader", None)
    if reader is not None:
        reader.check()
    context = getattr(_PARALLEL, "context", None)
    if context is not None:
        context.check(reserve)
    return remaining_budget(env, reserve)


class _BinaryReader:
    """One trusted consumer owns the pipe; the supervisor owns child cleanup."""
    def __init__(self, stream, limit, deadline, command, timeout, parallel):
        self.stream = stream
        self.limit = limit
        self.deadline = deadline
        self.command = command
        self.timeout = timeout
        self.parallel = parallel
        self.cancelled = threading.Event()
        self.position = 0
        self.eof = False

    def check(self):
        if self.cancelled.is_set():
            raise RuntimeError("binary profile consumer cancelled")
        if self.parallel is not None:
            self.parallel.check()
        if time.monotonic() >= self.deadline:
            raise subprocess.TimeoutExpired(self.command, self.timeout)

    def tell(self):
        return self.position

    def read(self, size=-1):
        if type(size) is not int or not 0 <= size <= 8 * 1024**2:
            raise ValueError("binary profile read bound exceeded")
        self.check()
        blocks = []; total = 0
        with selectors.DefaultSelector() as selector:
            selector.register(self.stream, selectors.EVENT_READ)
            while total < size and not self.eof:
                self.check()
                if not selector.select(min(.1, max(0, self.deadline - time.monotonic()))):
                    continue
                try:
                    block = os.read(self.stream.fileno(), min(65536, size - total))
                except BlockingIOError:
                    continue
                if not block:
                    self.eof = True
                    break
                self.position += len(block)
                if self.position > self.limit:
                    raise RuntimeError("binary profile stdout exceeded expanded byte limit")
                blocks.append(block); total += len(block)
        self.check()
        return b"".join(blocks)


def _run(command, *, cwd, env, directory, label, timeout=3600,
        output_limit=64 * 1024 * 1024, termination_grace=5, on_start=None,
        supervisor_deadline=None, channel_budget=None, stdout_consumer=None, stdout_limit=None, _parallel=None):
    """Return ordinary captured output; timeout or overflow is always failure.

    Both pipes are drained concurrently into exclusive files before command
    completion. Bounds apply to these transcripts, not Cargo's object files.
    No tests, assertions, environment choices or coverage thresholds change.
    An optional trusted channel_budget(name, requested_bytes) reserves a shared
    prefix allowance before EVERY write, including failure cleanup. A shortened
    allowance fails the command through the normal owned cancellation path.
    An optional trusted observer may record the assigned child's identity after
    exec. It must not reap, signal or mutate the child. Observer failure uses the
    same owned cleanup path and can never produce successful command evidence.
    With stdout_consumer/stdout_limit a trusted cooperative parser consumes a
    bounded binary pipe; the stdout transcript stays empty and stderr remains
    bounded. Parser EOF and actual child exit are independent requirements;
    callers retain their ordinary return-code policy.
    """
    if ((stdout_consumer is None) != (stdout_limit is None)
            or (stdout_consumer is not None and (not callable(stdout_consumer)
                or type(stdout_limit) is not int or stdout_limit <= 0))):
        raise ValueError("invalid binary profile consumer or byte bound")
    if channel_budget is not None and not callable(channel_budget):
        raise ValueError("channel budget must be a trusted callable")
    if timeout <= 0 or output_limit <= 0 or termination_grace < 0:
        raise ValueError("invalid profile command bounds")
    if not label or Path(label).name != label:
        raise ValueError("profile command label must be a filename")
    # Cleanup is part of the shared budget, not a new timeout after each phase.
    budget_environment = env
    if supervisor_deadline is not None:
        if not math.isfinite(supervisor_deadline) or supervisor_deadline > time.monotonic() + VERIFICATION_SECONDS:
            raise ValueError("invalid supervisor deadline")
        budget_environment = {DEADLINE_ENV: str(supervisor_deadline)}
    available = remaining_budget(budget_environment, termination_grace + 5)
    if available is not None:
        timeout = min(timeout, available)
    paths = {name: Path(directory) / f"{label}.{name}" for name in ("stdout", "stderr")}
    process = None
    first_signal = None
    launching = False
    retiring = False
    reaping = False
    previous_handlers = {}
    consumer_thread = None
    binary_reader = None
    consumer_done = threading.Event()
    consumer_errors = []

    def consume():
        _STREAM.reader = binary_reader
        try:
            stdout_consumer(binary_reader)
            binary_reader.check()
            if not binary_reader.eof:
                raise ValueError("binary profile consumer returned before EOF")
        except BaseException as error:
            consumer_errors.append(error)
        finally:
            del _STREAM.reader
            consumer_done.set()

    def interrupted(number, _frame):
        nonlocal first_signal
        if first_signal is None:
            first_signal = number
            if not launching and not retiring and not reaping:
                raise CommandInterrupted(number)

    def allowance(name, requested):
        if channel_budget is None:
            return requested
        allowed = channel_budget(name, requested)
        if type(allowed) is not int or not 0 <= allowed <= requested:
            raise ValueError("invalid trusted shared channel allowance")
        return allowed

    deadline = time.monotonic() + timeout
    if _parallel is not None:
        _parallel.check(termination_grace + 5)
    with paths["stdout"].open("xb") as stdout, paths["stderr"].open("xb") as stderr:
        files = {"stdout": stdout, "stderr": stderr}
        sizes = {name: 0 for name in files}
        with selectors.DefaultSelector() as selector:
            try:
                if _parallel is None:
                    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                        previous_handlers[number] = signal.getsignal(number)
                        signal.signal(number, interrupted)
                else:
                    _parallel.check(termination_grace + 5)
                # Defer raising during Popen construction until its child has
                # been assigned to our cleanup owner. No signal mask is passed
                # to Cargo or its children.
                launching = True
                if _parallel is not None:
                    _parallel.check(termination_grace + 5)
                process = subprocess.Popen(command, cwd=cwd, env=env,
                                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                           start_new_session=True)
                launching = False
                if _parallel is not None:
                    _parallel.check(termination_grace + 5)
                if first_signal is not None:
                    raise CommandInterrupted(first_signal)
                for name in files:
                    stream = getattr(process, name)
                    os.set_blocking(stream.fileno(), False)
                    if name != "stdout" or stdout_consumer is None:
                        selector.register(stream, selectors.EVENT_READ, name)
                if on_start is not None:
                    on_start(process)
                if stdout_consumer is not None:
                    binary_reader = _BinaryReader(process.stdout, stdout_limit, deadline,
                                                  command, timeout, _parallel)
                    consumer_thread = threading.Thread(target=consume, name="profile-binary-consumer", daemon=True)
                    consumer_thread.start()
                while selector.get_map() or (consumer_thread is not None and not consumer_done.is_set()):
                    if consumer_errors:
                        raise consumer_errors[0]
                    if _parallel is not None:
                        _parallel.check(termination_grace + 5)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise subprocess.TimeoutExpired(command, timeout)
                    for key, _ in selector.select(min(remaining, 0.1)):
                        chunk = os.read(key.fd, 65536)
                        if not chunk:
                            selector.unregister(key.fileobj)
                            continue
                        name = key.data
                        available = allowance(name, min(len(chunk), output_limit - sizes[name]))
                        files[name].write(chunk[:available])
                        files[name].flush()
                        sizes[name] += available
                        if len(chunk) > available:
                            raise RuntimeError(f"profile {name} exceeded {output_limit} bytes; partial files: {paths}")
                if consumer_thread is not None:
                    consumer_thread.join(max(0, min(5, deadline - time.monotonic())))
                    if consumer_thread.is_alive():
                        raise subprocess.TimeoutExpired(command, timeout)
                    if consumer_errors:
                        raise consumer_errors[0]
                # Observe without reaping so an interruption cannot invalidate
                # the process-group PID pin between waitpid and returncode.
                while os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT) is None:
                    if _parallel is not None:
                        _parallel.check(termination_grace + 5)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise subprocess.TimeoutExpired(command, timeout)
                    time.sleep(min(remaining, 0.01))
                reaping = True
                result = process.wait(timeout=5)
                reaping = False
                if _parallel is not None:
                    _parallel.check()
                if first_signal is not None:
                    raise CommandInterrupted(first_signal)
            except BaseException as error:
                # Publish guard failure BEFORE cleanup: a sibling finishing now
                # must not admit pending work during this child's grace period.
                if _parallel is not None:
                    _parallel.cancelled.set()
                retiring = True
                if binary_reader is not None:
                    binary_reader.cancelled.set()
                if process is not None:
                    try:
                        _retire(process, termination_grace)
                    except BaseException as cleanup_error:
                        error.add_note(f"owned cleanup failed: {cleanup_error!r}")
                    # An observer can fail before the regular drain loop starts.
                    # Preserve already-available partial bytes without waiting on
                    # a surviving descendant or exceeding either channel bound.
                    for key in list(selector.get_map().values()):
                        name = key.data
                        while sizes[name] < output_limit:
                            try:
                                chunk = os.read(key.fd, min(65536, output_limit - sizes[name] + 1))
                            except BlockingIOError:
                                break
                            except OSError as capture_error:
                                error.add_note(f"partial {name} capture failed: {capture_error!r}")
                                break
                            if not chunk:
                                break
                            try:
                                available = allowance(name, min(len(chunk), output_limit - sizes[name]))
                            except BaseException as capture_error:
                                error.add_note(f"partial {name} shared budget failed: {capture_error!r}")
                                break
                            try:
                                files[name].write(chunk[:available])
                                files[name].flush()
                            except OSError as capture_error:
                                error.add_note(f"partial {name} write failed: {capture_error!r}")
                                break
                            sizes[name] += available
                            if len(chunk) > available:
                                error.add_note(f"partial {name} exceeded {output_limit} bytes")
                                break
                if consumer_thread is not None and consumer_thread.ident is not None:
                    # This allowance is the original reserved cleanup tail, not
                    # a renewed consumer deadline. Never delete its workspace
                    # if an uninterruptible filesystem operation has not ended.
                    consumer_thread.join(max(0, min(5, deadline + termination_grace + 5 - time.monotonic())))
                    if consumer_thread.is_alive():
                        error.preserve_profile_workspace = Path(cwd).resolve()
                        error.add_note("binary consumer did not retire; workspace must be preserved")
                if first_signal is not None:
                    error.add_note(f"first profile interruption signal: {first_signal}")
                raise
            finally:
                for number, handler in previous_handlers.items():
                    signal.signal(number, handler)
                if process is not None:
                    for name in files:
                        stream = getattr(process, name)
                        if stream is not None and not (name == "stdout" and consumer_thread is not None
                                                       and consumer_thread.is_alive()):
                            stream.close()
    # Preserve the previous subprocess.run(text=True) channel semantics and the
    # existing caller's stdout+stderr test-output.log representation.
    return subprocess.CompletedProcess(command, result,
                                       paths["stdout"].read_text(), paths["stderr"].read_text())



_PARALLEL = threading.local()
MAX_BATCH_WORKERS = 4
MAX_OWNED_COMMANDS = 16


def _parallel_process_limit():
    cpus = os.cpu_count() or 1
    if hasattr(os, "sched_getaffinity"):
        try:
            cpus = min(cpus, len(os.sched_getaffinity(0)))
        except OSError:
            pass
    cpus = max(1, cpus)
    # Preserve the existing bound through sixteen CPUs. Larger hosts receive
    # one scaled aggregate FIFO bound, at most half their CPUs and absolute16.
    return min(MAX_OWNED_COMMANDS, cpus, max(8, cpus // 2))


class _BatchCancelled(RuntimeError):
    pass


class _ParallelContext:
    def __init__(self, deadline):
        self.deadline = deadline
        self.deadline_lock = threading.Lock()
        self.cancelled = threading.Event()
        self.first_signal = None
        self.capacity = _parallel_process_limit()
        self.available = self.capacity
        self.admission = threading.Condition()
        self.waiters = deque()

    def acquire(self, reserve, *, deadline=None):
        # A queued command keeps its place rather than racing new arrivals every
        # 50ms. Signal handlers remain lock-free; normal waiters observe flags.
        ticket = object()
        with self.admission:
            self.waiters.append(ticket)
            admitted = False
            try:
                while True:
                    self.check(reserve, deadline=deadline)
                    if self.waiters[0] is ticket and self.available:
                        self.waiters.popleft()
                        self.available -= 1
                        admitted = True
                        self.admission.notify_all()
                        return
                    self.admission.wait(.05)
            finally:
                if not admitted:
                    self.waiters.remove(ticket)
                    self.admission.notify_all()

    def release(self):
        with self.admission:
            if self.available >= self.capacity:
                raise ValueError("parallel admission released without ownership")
            self.available += 1
            self.admission.notify_all()

    def shorten(self, deadline):
        with self.deadline_lock:
            self.deadline = min(self.deadline, deadline)

    def check(self, reserve=0, *, deadline=None):
        if self.first_signal is not None:
            raise CommandInterrupted(self.first_signal)
        if self.cancelled.is_set():
            raise _BatchCancelled("parallel profile batch cancelled")
        effective = self.deadline if deadline is None else min(self.deadline, deadline)
        remaining_budget({DEADLINE_ENV: str(effective)}, reserve)

    def interrupted(self, number, _frame):
        # Never raise through join or take a worker's child ownership. Workers
        # observe this flag and retire/reap only their own assigned process.
        if self.first_signal is None:
            self.first_signal = number
        # Signal handlers never acquire Event/Condition or worker locks.
        # first_signal is the cancellation flag; normal code sets the Event.


def run(command, *, cwd, env, directory, label, timeout=3600,
        output_limit=64 * 1024 * 1024, termination_grace=5, on_start=None,
        supervisor_deadline=None, channel_budget=None, stdout_consumer=None, stdout_limit=None):
    """Capture one command; a trusted run_many worker inherits cancellation."""
    context = getattr(_PARALLEL, "context", None)
    arguments = dict(cwd=cwd, env=env, directory=directory, label=label,
                     timeout=timeout, output_limit=output_limit,
                     termination_grace=termination_grace, on_start=on_start,
                     supervisor_deadline=supervisor_deadline, channel_budget=channel_budget,
                     stdout_consumer=stdout_consumer, stdout_limit=stdout_limit)
    if context is None:
        return _run(command, **arguments)
    environment = dict(env)
    deadline = context.deadline
    child_deadline = None
    if DEADLINE_ENV in environment:
        child_deadline = float(environment[DEADLINE_ENV])
        if not math.isfinite(child_deadline) or child_deadline <= 0:
            raise ValueError("invalid verification deadline")
        if supervisor_deadline is None:
            deadline = min(deadline, child_deadline)
    if supervisor_deadline is not None:
        if not math.isfinite(supervisor_deadline) or supervisor_deadline <= 0:
            raise ValueError("invalid supervisor deadline")
        deadline = min(deadline, supervisor_deadline)
    # A command-local cap must not change the shared deadline of its siblings.
    # A nested owner may intentionally receive an EARLIER self-deadline while
    # this capture reserves a later supervisor deadline for that owner's cleanup.
    environment[DEADLINE_ENV] = str(min(deadline, child_deadline)
                                   if child_deadline is not None else deadline)
    arguments.update(env=environment, supervisor_deadline=deadline)
    context.check(termination_grace + 5, deadline=deadline)
    context.acquire(termination_grace + 5, deadline=deadline)
    try:
        context.check(termination_grace + 5, deadline=deadline)
        return _run(command, **arguments, _parallel=context)
    finally:
        context.release()


def run_many(jobs, workers=2):
    """Run a finite batch of command dictionaries or zero-argument callables.

    Result order is input order. Nonzero command results do not skip other jobs.
    Guard exceptions, budget exhaustion and signals cancel pending work; ALL started
    workers finish owned cleanup before any error escapes. Nested batches inherit
    the same cancellation, deadline and affinity-aware command cap (at most sixteen),
    without signal handlers. Callables must be trusted cooperative verifier
    functions; their enclosing process guardian supplies the outer deadline.
    """
    if type(workers) is not int or not 1 <= workers <= MAX_BATCH_WORKERS:
        raise ValueError("parallel workers must be between one and four")
    if not isinstance(jobs, (list, tuple)) or len(jobs) > 4096:
        raise ValueError("parallel jobs must be a bounded list or tuple")
    inherited = getattr(_PARALLEL, "context", None)
    depth = getattr(_PARALLEL, "depth", 0)
    if depth >= 5:
        raise ValueError("parallel nesting exceeds five levels")
    if inherited is None and threading.current_thread() is not threading.main_thread():
        raise RuntimeError("parallel batch requires the main signal owner")
    # The enclosing environment owns the common batch budget. Dictionary jobs
    # may have earlier private caps; those are validated here and enforced by run.
    deadline = start_budget(os.environ.copy())
    prepared = []
    outputs = set()
    required = {"command", "cwd", "env", "directory", "label"}
    allowed = required | {"timeout", "output_limit", "termination_grace", "on_start",
                          "supervisor_deadline", "channel_budget"}
    for job in jobs:
        if callable(job):
            prepared.append(job)
            continue
        if not isinstance(job, dict) or not required <= job.keys() or job.keys() - allowed:
            raise ValueError("invalid parallel command arguments")
        item = dict(job, env=dict(job["env"]))
        label = item["label"]
        if not label or Path(label).name != label:
            raise ValueError("profile command label must be a filename")
        for channel in ("stdout", "stderr"):
            output = (Path(item["directory"]) / (label + "." + channel)).resolve()
            if output in outputs:
                raise ValueError("parallel command outputs overlap")
            outputs.add(output)
        if DEADLINE_ENV in item["env"]:
            child_deadline = float(item["env"][DEADLINE_ENV])
            if not math.isfinite(child_deadline) or child_deadline <= 0:
                raise ValueError("invalid verification deadline")
        if item.get("supervisor_deadline") is not None:
            value = item["supervisor_deadline"]
            if not math.isfinite(value) or value <= 0:
                raise ValueError("invalid supervisor deadline")
        prepared.append(item)
    # Nested batches retain the original owner, cancellation and command cap.
    # No completed or pending command can permanently shorten unrelated work.
    context = inherited or _ParallelContext(deadline)
    context.check()
    results = [None] * len(prepared)
    errors = [None] * len(prepared)
    next_job = 0
    lock = threading.Lock()

    def work():
        nonlocal next_job
        previous = getattr(_PARALLEL, "context", None)
        previous_depth = getattr(_PARALLEL, "depth", 0)
        _PARALLEL.context, _PARALLEL.depth = context, depth + 1
        try:
            while True:
                with lock:
                    if (context.first_signal is not None or context.cancelled.is_set()
                            or next_job == len(prepared)):
                        return
                    index = next_job
                    next_job += 1
                try:
                    context.check()
                    job = prepared[index]
                    results[index] = job() if callable(job) else run(**job)
                except subprocess.CalledProcessError as error:
                    # A callable may use check_returncode(). Collect ordinary
                    # nonzero exits across the batch, just like dict job results.
                    errors[index] = error
                except BaseException as error:
                    errors[index] = error
                    context.cancelled.set()
                    return
        finally:
            _PARALLEL.context, _PARALLEL.depth = previous, previous_depth

    previous_handlers = {}
    threads = []
    failure = None
    timed_out = False
    try:
        if inherited is None:
            for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                previous_handlers[number] = signal.getsignal(number)
                signal.signal(number, context.interrupted)
        for _ in range(min(workers, len(prepared))):
            thread = threading.Thread(target=work)
            thread.start()
            threads.append(thread)
        for thread in threads:
            while thread.is_alive():
                if context.first_signal is not None:
                    context.cancelled.set()
                if time.monotonic() >= context.deadline:
                    timed_out = True
                    context.cancelled.set()
                thread.join(.05)
    except BaseException as error:
        failure = error
        context.cancelled.set()
    finally:
        # Handlers only set cancellation while joining, including repeated late
        # signals. No worker's group is signalled or reaped by this thread.
        for thread in threads:
            while thread.is_alive():
                thread.join(.05)
        for number, handler in previous_handlers.items():
            signal.signal(number, handler)
    if context.first_signal is not None:
        failure = CommandInterrupted(context.first_signal)
    elif timed_out:
        failure = subprocess.TimeoutExpired("parallel verification budget", VERIFICATION_SECONDS)
    if failure is None:
        failure = next((error for error in errors
                        if error is not None and not isinstance(error, _BatchCancelled)), None)
    if failure is None:
        failure = next((error for error in errors if error is not None), None)
    if failure is not None:
        for index, error in enumerate(errors):
            if error is not None and error is not failure:
                failure.add_note(f"parallel job {index}: {error!r}")
        raise failure
    context.check()
    return results

def call(command, *, cwd, env=None, capture_output=False, text=False, stdout=None,
         stderr=None, check=False, timeout=3600, termination_grace=5,
         supervisor_deadline=None):
    """Bound ordinary verifier commands with the same owned-group cleanup."""
    if capture_output and (stdout is not None or stderr is not None):
        raise ValueError("capture_output cannot be combined with redirected channels")
    environment = os.environ.copy() if env is None else env
    with tempfile.TemporaryDirectory(prefix="gz-verify-command-") as directory:
        try:
            result = run(command, cwd=cwd, env=environment, directory=directory,
                         label="command", timeout=timeout, output_limit=256 * 1024**2,
                         termination_grace=termination_grace,
                         supervisor_deadline=supervisor_deadline)
        except BaseException:
            # The enclosing verifier retains these channels even when a timed-out
            # staged export is subsequently removed. Never report a partial pass.
            for name in ("stdout", "stderr"):
                path = Path(directory) / ("command." + name)
                if path.exists():
                    getattr(sys, name).write(path.read_text())
            raise
        values = []
        for name, destination in (("stdout", stdout), ("stderr", stderr)):
            body = (Path(directory) / ("command." + name)).read_bytes()
            if capture_output or destination == subprocess.PIPE:
                values.append(body.decode() if text else body)
            else:
                values.append(None)
                if destination == subprocess.DEVNULL:
                    continue
                if destination is None:
                    stream = getattr(sys, name)
                    if hasattr(stream, "buffer"):
                        stream.buffer.write(body)
                        stream.buffer.flush()
                    else:
                        stream.write(body.decode())
                else:
                    # Match subprocess' file-descriptor semantics for text files too.
                    destination.flush()
                    with os.fdopen(os.dup(destination.fileno()), "wb") as stream:
                        stream.write(body)
        result = subprocess.CompletedProcess(command, result.returncode, *values)
        if check:
            result.check_returncode()
        return result
